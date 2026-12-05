"""Human-clutched lamp motion through the current Rust lamp-control API.

Pinned upstream bf3c7a1db5a1717feecdfbd28e5cbde31f01b5af:
lampOS/docs/control.md and sdk/python/src/lampos/{client,keys}.py.
The developer bridge has no cancellable body lease. Never substitute gaze or
recorded moves for this path. Only fresh input renews our own short lease;
the SDK's automatically renewing Lease helper is deliberately not used.
"""
import asyncio
import concurrent.futures
import math
import secrets
import threading
import time
from pathlib import Path
from datetime import datetime, timezone

LEASE_MS = 500
FRESH_S = .5
REQUEST_S = .3
SAMPLE_S = .2
SPEED_DEG_S = 4.
SPAN = {'yaw': 10., 'pitch': 5.}  # station envelope, NOT a claim about a lamp's calibrated reach
PAIRING_HOME = Path.home() / '.config' / 'robomap' / 'lamp-imu'


async def connect(config):
    """Select exactly this host's owner pairing. Never silently use the only other lamp."""
    try:
        from lampos import Lamp
        from lampos.keys import Keyring
    except ImportError:
        raise RuntimeError("unpaired: install '.[lamp-imu]', then python3 -m robomap.station.lamp_pair") from None
    # Dedicated identity: unrelated SDK programs must not share this client's lease.
    keyring = Keyring(PAIRING_HOME)
    matches = [p for p in keyring.pairings().values()
               if (p.lamp == config.pairing if config.pairing else p.host == config.host)]
    if len(matches) != 1 or 'body' not in matches[0].grants:
        raise RuntimeError('unpaired: need one matching owner pairing with body grant; '
                           'run python3 -m robomap.station.lamp_pair --config station.toml')
    return await Lamp.connect(matches[0].lamp, host=config.host, keyring=keyring)


def finite(value):
    try:
        return type(value) in (int, float) and math.isfinite(value)
    except OverflowError:
        return False


class Controller:
    def __init__(self, config, *, clock=time.monotonic, connect=None):
        self.config = config
        self.clock = clock
        self.connect = connect or globals()['connect']
        self._lock = asyncio.Lock()
        self._client = None
        self._lease = None
        self._session = None
        self._token = None
        self._issued = -math.inf
        self._last_input = -math.inf
        self._last_motion = -math.inf
        self._body_at = -math.inf
        self._body = {}
        self._center = {}
        self._target = {}
        self._epoch = 0
        self._state_name = 'idle'
        self.problem = ''

    def describe(self):
        return {'state': self._state_name, 'problem': self.problem,
                'lease_ms': LEASE_MS, 'input_fresh_ms': int(FRESH_S * 1000),
                'stop_limitation': 'Releases only our lease; lamp returns to its own pose/life, not motor-off.'}

    def interrupt(self):
        # Called synchronously by Fleet STOP, even while an async SDK call is pending.
        self._epoch += 1

    def _state(self, event):
        if not isinstance(event, dict):
            self._body_at = -math.inf
            return
        try:
            stamp = datetime.fromisoformat(event['at'].replace('Z', '+00:00'))
            if stamp.tzinfo is None or abs((datetime.now(timezone.utc) - stamp).total_seconds()) >= FRESH_S:
                self._body_at = -math.inf
                return
        except (KeyError, ValueError, TypeError, AttributeError):
            self._body_at = -math.inf
            return
        joints = event.get('joints', {})
        if isinstance(joints, dict) and all(isinstance(joints.get(axis), dict) and finite(joints[axis].get('deg')) for axis in SPAN):
            self._body = {axis: float(joints[axis]['deg']) for axis in SPAN}
            self._body_at = self.clock()
        else:
            self._body_at = -math.inf

    def _lease_event(self, event):
        if event.get('lease') == self._lease and event.get('state') != 'held':
            self.interrupt()
            self.problem = 'body lease ' + str(event.get('state')) + ': ' + str(event.get('why', 'unknown'))
            # A later held event must never resume the old IMU target.
            asyncio.create_task(self.stop(self.problem))

    def _check(self, epoch, *, sample=False):
        if epoch != self._epoch:
            raise RuntimeError('STOP/lease change invalidated IMU input; release A and engage again')
        now = self.clock()
        if now - self._body_at >= FRESH_S:
            raise RuntimeError('body state stale or unknown; release A and engage again')
        if sample and now - self._issued >= FRESH_S:
            raise RuntimeError('IMU input token expired; release A and engage again')

    async def _request(self, op, **fields):
        return await asyncio.wait_for(self._client.request(op, **fields), REQUEST_S)

    def _receipt(self, **fields):
        self._token = secrets.token_hex(16)
        self._issued = self.clock()
        return {'state': 'held', 'session': self._session, 'token': self._token, **fields}

    async def process(self, message, *, expected_epoch=None):
        if not isinstance(message, dict) or message.get('robot') != self.config.name:
            raise ValueError('robot must name the configured lamp')
        action = message.get('action')
        keys = {'engage': {'robot', 'action'},
                'sample': {'robot', 'action', 'session', 'token', 'yaw_deg', 'pitch_deg', 'age_ms'},
                'release': {'robot', 'action', 'session'}}
        if not isinstance(action, str) or action not in keys or set(message) != keys[action]:
            raise ValueError('invalid IMU action or fields')
        async with self._lock:
            if expected_epoch is not None and expected_epoch != self._epoch:
                raise RuntimeError('STOP invalidated IMU admission')
            if action == 'release':
                if not self._session or message['session'] != self._session:
                    raise RuntimeError('not this IMU session; cannot release another operator')
                await self._release('released')
                return {'state': 'released'}
            if action == 'engage':
                if self._session:
                    raise RuntimeError('busy: another IMU clutch owns this session')
                epoch = self._epoch
                self._body_at = -math.inf
                try:
                    self._client = await asyncio.wait_for(self.connect(self.config), 5)
                    await asyncio.wait_for(self._client.on('body.state', self._state), REQUEST_S)
                    await asyncio.wait_for(self._client.on('lease', self._lease_event), REQUEST_S)
                    info = await asyncio.wait_for(self._client.body_info(), REQUEST_S)
                    if not info.get('known'):
                        raise RuntimeError('body limits/pose unknown; no IMU lease or motion')
                    # Wait briefly for the first *live* state after this subscription.
                    until = asyncio.get_running_loop().time() + REQUEST_S
                    while not self._body and asyncio.get_running_loop().time() < until:
                        await asyncio.sleep(.01)
                    self._check(epoch)
                    center = dict(self._body)
                    if any(not -180 <= value <= 180 for value in center.values()):
                        raise RuntimeError('body pose outside joints protocol range; no IMU motion')
                    reply = await self._request('lease.take', parts=['body'], for_ms=LEASE_MS, why='robomap StickS3 clutch')
                    self._lease = reply['lease']
                    self._check(epoch)
                    self._center = self._target = center
                    self._session = secrets.token_hex(16)
                    self._last_input = self._last_motion = self.clock()
                    self._state_name, self.problem = 'held', ''
                    return self._receipt(accepted=False)  # engagement NEVER sends a target
                except Exception as error:
                    await self._release(str(error))
                    self._state_name = 'unpaired' if 'unpaired' in str(error) else 'refused'
                    raise RuntimeError(str(error)) from None
            # An invalid session must not disturb the current operator.
            if not self._session or message['session'] != self._session:
                raise RuntimeError('not this IMU session; engage with a new clutch press')
            try:
                if not isinstance(message['token'], str) or not secrets.compare_digest(message['token'], self._token or ''):
                    raise RuntimeError('consumed or invalid IMU token; input is never replayed')
                if (not finite(message['age_ms']) or not 0 <= message['age_ms'] <= 100
                        or not finite(message['yaw_deg']) or not finite(message['pitch_deg'])):
                    raise ValueError('IMU samples need finite degrees and age_ms 0..100')
                epoch = self._epoch
                self._check(epoch, sample=True)
                self._token = None  # consume before any await
                now = self.clock()
                if now - self._last_motion + 1e-9 < SAMPLE_S:
                    return self._receipt(accepted=False)  # too fast: cannot renew the lamp lease
                elapsed = min(now - self._last_motion, SAMPLE_S)
                desired = {axis: self._center[axis] + max(-span, min(span, message[axis + '_deg']))
                           for axis, span in SPAN.items()}
                target = {axis: max(-180., min(180., old + max(-SPEED_DEG_S * elapsed,
                           min(SPEED_DEG_S * elapsed, desired[axis] - old)))) for axis, old in self._target.items()}
                # Renew ONLY for this fresh sample. No timer ever renews manual input.
                await self._request('lease.renew', lease=self._lease, for_ms=LEASE_MS)
                self._check(epoch, sample=True)
                moved = any(abs(target[axis] - self._target[axis]) >= .05 for axis in SPAN)
                if moved:
                    await self._request('joints', lease=self._lease, targets=target, within_ms=200)
                    self._check(epoch, sample=True)
                self._target = target
                self._last_input = self._last_motion = self.clock()
                return self._receipt(accepted=moved)
            except Exception as error:
                await self._release(str(error))
                self._state_name = 'refused'
                raise RuntimeError(str(error)) from None

    async def _release(self, reason):
        self.interrupt()
        client, lease = self._client, self._lease
        self._client, self._lease, self._session, self._token = None, None, None, None
        self._body, self._body_at = {}, -math.inf
        self._state_name, self.problem = 'idle', '' if reason == 'released' else reason
        if client:
            try:
                if lease:
                    await asyncio.wait_for(client.request('lease.release', lease=lease), REQUEST_S)
            except Exception:
                pass  # lease expires; never stop someone else's actions or try to take it back
            finally:
                try:
                    await asyncio.wait_for(client.close(), REQUEST_S)
                except Exception:
                    pass

    async def stop(self, reason='released'):
        self.interrupt()
        async with self._lock:
            await self._release(reason)

    async def tick(self):
        async with self._lock:
            if self._session and (self.clock() - self._last_input >= FRESH_S
                                  or self.clock() - self._body_at >= FRESH_S):
                await self._release('IMU/body input stale; release A and engage again')


class Service:
    """The async SDK lives on one thread; HTTP handlers never own a network lease."""
    def __init__(self, config, *, controller=None):
        self.controller = controller or Controller(config)
        self.loop = asyncio.new_event_loop()
        self._stopped = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _run(self):
        asyncio.set_event_loop(self.loop)
        async def watchdog():
            while not self._stopped.is_set():
                await asyncio.sleep(.05)
                await self.controller.tick()
        self.loop.create_task(watchdog())
        self.loop.run_forever()
        pending = asyncio.all_tasks(self.loop)
        for task in pending:
            task.cancel()
        self.loop.run_until_complete(asyncio.gather(*pending, return_exceptions=True))
        self.loop.close()

    def process(self, message, *, epoch):
        if epoch != self.controller._epoch:
            raise RuntimeError('STOP invalidated IMU admission')
        future = asyncio.run_coroutine_threadsafe(self.controller.process(message, expected_epoch=epoch), self.loop)
        try:
            return future.result(timeout=7)
        except concurrent.futures.TimeoutError:
            self.halt()
            future.cancel()
            raise RuntimeError('IMU request timed out; outcome unknown, release A') from None

    @property
    def epoch(self):
        return self.controller._epoch

    def describe(self):
        return self.controller.describe()

    def halt(self):
        if self._stopped.is_set():
            return
        self.controller.interrupt()
        asyncio.run_coroutine_threadsafe(self.controller.stop('station STOP'), self.loop)

    def close(self):
        if self._stopped.is_set():
            return
        self._stopped.set()
        future = asyncio.run_coroutine_threadsafe(self.controller.stop(), self.loop)
        try:
            future.result(timeout=1)
        except concurrent.futures.TimeoutError:
            future.cancel()
        self.loop.call_soon_threadsafe(self.loop.stop)
        self._thread.join(timeout=1)

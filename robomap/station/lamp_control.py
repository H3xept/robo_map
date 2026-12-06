"""The paired control link of the lamp: agent moves (lamp_move) and IMU mode, through the current Rust lamp-control API.

Pinned upstream bf3c7a1db5a1717feecdfbd28e5cbde31f01b5af:
lampOS/docs/control.md and sdk/python/src/lampos/{client,keys,moves}.py.
The developer bridge has no cancellable body lease. Never substitute gaze or recorded moves for this path.
Degrees follow control.md: yaw is positive to the right, pitch positive up.

lamp_move (agent_tools.py) plays poses as one `move`: the SDK turns poses, in degrees from the standing pose, into
frames that pass the body's own move check (1.5 to 10 s, each joint within its reach and speed). The controller
takes our own body lease for the length of the move, sends it, waits for its `done`, and releases the lease. STOP
sends the `stop` op, which ends this client's own move at once.

imu_mode on (agent_tools.py) starts the controller: it connects with the dedicated owner pairing and checks that
the body knows its limits. The fleet then gives it each fresh aim of the stick (stick_imu.py): pan and tilt from
-1000 to 1000, as for the Polybot gimbal. The first aim takes our own short body lease and captures the live head
pose as the centre; it sends no target. Each later aim renews the lease and sends a joints target: at most SPAN
degrees from the centre, at most SPEED_DEG_S fast. Only a fresh aim renews the lease; the SDK's automatically
renewing Lease helper is deliberately not used.

A silent stick or stale body state releases the lease, and the lamp returns to its own pose and life. IMU mode
stays on: the next fresh aim takes a new lease around the new live pose, and refuses while body state is stale.
A refusal, a transport failure or the loss of our lease ends the control link: every later aim raises, and the
fleet turns IMU mode off. Nothing is ever replayed, and the controller never stops or takes back someone else's
lease.
"""
import asyncio
import concurrent.futures
import math
import threading
import time
from datetime import datetime, timezone
from pathlib import Path

from robomap.station.simulated import lamp as simulated_lamp

LEASE_MS = 500
FRESH_S = .5
REQUEST_S = .3
SAMPLE_S = .2               # at most five renewals and targets per second
SPEED_DEG_S = 4.
SPAN = {'yaw': 10., 'pitch': 5.}  # station envelope, NOT a claim about a lamp's calibrated reach
MOVE_STEP_MS = 50                 # the SDK's step for a move from poses
MOVE_SPAN = {'yaw': 30., 'pitch': 15.}   # station envelope of a move, from the standing pose; the body may cut more
MOVE_POSES = 6
MOVE_HOLD_S = 2.
MOVE_BEGIN_S = 12.                # the body drops a move that has not begun within 10 s (control.md, a motion's done)
MOVE_LEASE_MARGIN_MS = 2000       # the lease outlasts the move a little; we release it as soon as the move ends
MOVE_CALL_S = 10 + MOVE_BEGIN_S + 3
PAIRING_HOME = Path.home() / '.config' / 'robomap' / 'lamp-control'


async def connect(config):
    """Select exactly this host's owner pairing. Never silently use the only other lamp."""
    try:
        from lampos import Lamp
        from lampos.keys import Keyring
    except ImportError:
        raise RuntimeError("unpaired: install '.[lamp-control]', then python3 -m robomap.station.lamp_pair") from None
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


def poses_to_frames(poses, hold_ms):
    """The frames of one move through `poses`, by the SDK's rules: the body's own move check (lampos/moves.py)."""
    from lampos.moves import poses_to_frames as frames
    return frames(poses, step_ms=MOVE_STEP_MS, hold_ms=hold_ms)


class Controller:
    def __init__(self, config, *, clock=time.monotonic, connect=None, frames=None):
        self.config = config
        self.clock = clock
        # A simulated lamp (simulated/lamp.py) answers in place of the paired lamp, and makes frames without the SDK.
        self.simulated = config.simulated
        self.connect = connect or (simulated_lamp.connect_control if self.simulated else globals()['connect'])
        self.frames = frames or (simulated_lamp.poses_to_frames if self.simulated else poses_to_frames)
        self._moving = None           # an asyncio.Event while a move plays; STOP sets it
        self._lock = asyncio.Lock()
        self._client = None
        self._lease = None
        self._last_aim = -math.inf
        self._last_motion = -math.inf
        self._body_at = -math.inf
        self._body = {}
        self._center = {}
        self._target = {}
        self._epoch = 0
        self._state_name = 'off'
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
        if self._lease and event.get('lease') == self._lease and event.get('state') != 'held':
            self.interrupt()
            # A later held event must never resume the old target.
            asyncio.create_task(self.stop('body lease ' + str(event.get('state')) + ': ' + str(event.get('why', 'unknown')),
                                          failed=True))

    def _check(self, epoch, began):
        if epoch != self._epoch:
            raise RuntimeError('STOP or a lease change invalidated this aim')
        now = self.clock()
        if now - self._body_at >= FRESH_S:
            raise RuntimeError('body state stale or unknown; no IMU motion')
        if now - began >= FRESH_S:
            raise RuntimeError('the lamp answered too late: this aim is stale; no IMU motion')

    async def _request(self, op, **fields):
        return await asyncio.wait_for(self._client.request(op, **fields), REQUEST_S)

    async def start(self):
        """Connect the paired control link. Takes no lease and sends no motion."""
        async with self._lock:
            await self._connect()

    async def _connect(self):
        """Connect when not connected. Call with self._lock held. RuntimeError names why the link cannot connect."""
        if self._client:
            return
        self._epoch += 1
        self._body, self._body_at = {}, -math.inf
        try:
            self._client = await asyncio.wait_for(self.connect(self.config), 5)
            await asyncio.wait_for(self._client.on('body.state', self._state), REQUEST_S)
            await asyncio.wait_for(self._client.on('lease', self._lease_event), REQUEST_S)
            info = await asyncio.wait_for(self._client.body_info(), REQUEST_S)
            if not info.get('known'):
                raise RuntimeError('body limits/pose unknown; no lease or motion')
        except Exception as error:
            await self._close(str(error), 'unpaired' if 'unpaired' in str(error) else 'refused')
            raise RuntimeError(str(error)) from None
        self._state_name, self.problem = 'ready', ''

    async def move(self, poses, hold_ms, *, expected_epoch=None):
        """Play `poses` (degrees from the standing pose) as one move under our own body lease, and wait for its end.
        Returns how it ended. ValueError: the body's move check refuses the poses; nothing was sent. RuntimeError:
        STOP, a refusal or a lost link; the link ends."""
        try:
            frames = self.frames(poses, hold_ms)
        except Exception as error:      # the SDK's bad_request: poses that the body would refuse
            raise ValueError(str(error)) from None
        seconds = (len(frames) - 1) * MOVE_STEP_MS / 1000
        async with self._lock:
            if expected_epoch is not None and expected_epoch != self._epoch:
                raise RuntimeError('STOP invalidated this move')
            if self._lease:
                raise RuntimeError('IMU mode holds the lamp body; no move')
            await self._connect()
            epoch, ended = self._epoch, asyncio.Event()
            self._moving = ended
            try:
                reply = await self._request('lease.take', parts=['body'], why='robomap agent lamp_move',
                                            for_ms=int(seconds * 1000) + MOVE_LEASE_MARGIN_MS)
                self._lease, self._state_name = reply['lease'], 'moving'
                if epoch != self._epoch:
                    raise RuntimeError('STOP ended the move before it was sent')
                done = await asyncio.wait_for(self._client.move(frames, MOVE_STEP_MS, wait=True),
                                              seconds + MOVE_BEGIN_S)
                if 'how' not in done:
                    # A lamp without motion_done answers when the body has the move: it plays for `seconds`.
                    try:
                        await asyncio.wait_for(ended.wait(), seconds)
                    except asyncio.TimeoutError:
                        pass
                    done = ({'how': 'finished', 'why': 'this lamp does not report the end; the station waited'}
                            if epoch == self._epoch else {'how': 'cut_short', 'why': 'STOP'})
            except Exception as error:
                await self._close(str(error), 'refused')
                raise RuntimeError(str(error)) from None
            finally:
                self._moving = None
            await self._release()
            self._state_name = 'ready'
            return {'how': done.get('how'), 'why': done.get('why'), 'seconds': seconds}

    async def aim(self, pan, tilt, *, expected_epoch=None):
        """One fresh aim of the stick. True when it sent a joints target."""
        async with self._lock:
            if expected_epoch is not None and expected_epoch != self._epoch:
                raise RuntimeError('STOP invalidated this aim')
            if not self._client:
                raise RuntimeError(self.problem or 'the lamp control link is off')
            epoch, began = self._epoch, self.clock()
            try:
                if not self._lease:
                    self._check(epoch, began)
                    center = dict(self._body)
                    if any(not -180 <= value <= 180 for value in center.values()):
                        raise RuntimeError('body pose outside joints protocol range; no IMU motion')
                    reply = await self._request('lease.take', parts=['body'], for_ms=LEASE_MS, why='robomap voice stick IMU mode')
                    self._lease = reply['lease']
                    self._check(epoch, began)
                    self._center = self._target = center
                    self._last_aim = self._last_motion = self.clock()
                    self._state_name = 'held'
                    return False          # taking the lease never sends a target
                now = began
                self._check(epoch, began)
                if now - self._last_motion + 1e-9 < SAMPLE_S:
                    return False          # too fast: cannot renew the lamp lease
                elapsed = min(now - self._last_motion, SAMPLE_S)
                # Pan + is right and tilt + is down (stick_imu.py); lamp yaw + is right and pitch + is up (control.md).
                desired = {'yaw': self._center['yaw'] + pan / 1000 * SPAN['yaw'],
                           'pitch': self._center['pitch'] - tilt / 1000 * SPAN['pitch']}
                target = {axis: max(-180., min(180., old + max(-SPEED_DEG_S * elapsed,
                           min(SPEED_DEG_S * elapsed, desired[axis] - old)))) for axis, old in self._target.items()}
                # Renew ONLY for this fresh aim. No timer ever renews the lease.
                await self._request('lease.renew', lease=self._lease, for_ms=LEASE_MS)
                self._check(epoch, began)
                moved = any(abs(target[axis] - self._target[axis]) >= .05 for axis in SPAN)
                if moved:
                    await self._request('joints', lease=self._lease, targets=target, within_ms=200)
                    self._check(epoch, began)
                self._target = target
                self._last_aim = self._last_motion = self.clock()
                return moved
            except Exception as error:
                await self._close(str(error), 'refused')
                raise RuntimeError(str(error)) from None

    async def _release(self):
        client, lease = self._client, self._lease
        self._lease = None
        if client and lease:
            try:
                await asyncio.wait_for(client.request('lease.release', lease=lease), REQUEST_S)
            except Exception:
                pass  # lease expires; never stop someone else's actions or try to take it back

    async def _close(self, reason, state):
        self.interrupt()
        await self._release()
        client, self._client = self._client, None
        self._body, self._body_at = {}, -math.inf
        self._state_name, self.problem = state, reason
        if client:
            try:
                await asyncio.wait_for(client.close(), REQUEST_S)
            except Exception:
                pass

    async def stop(self, reason='', *, failed=False):
        self.interrupt()
        moving = self._moving
        if moving is not None:
            moving.set()
            try:
                # The stop op ends this client's own move now; the move then releases our lease.
                await asyncio.wait_for(self._client.stop(), REQUEST_S)
            except Exception:
                pass
        async with self._lock:
            if self._client:              # an ended link keeps the reason it ended with
                await self._close(reason, 'refused' if failed else 'off')

    async def tick(self):
        async with self._lock:
            if self._lease and (self.clock() - self._last_aim >= FRESH_S or self.clock() - self._body_at >= FRESH_S):
                await self._release()
                self._state_name = 'ready'


class Service:
    """The async SDK lives on one thread; the fleet never holds a network lease on its own threads."""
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

    def _call(self, coroutine, timeout):
        future = asyncio.run_coroutine_threadsafe(coroutine, self.loop)
        try:
            return future.result(timeout=timeout)
        except concurrent.futures.TimeoutError:
            self.halt()
            future.cancel()
            raise RuntimeError('lamp control timed out; outcome unknown, the control link ends') from None

    def start(self):
        """Connect the paired control link. RuntimeError names why the lamp cannot take control."""
        self._call(self.controller.start(), 7)

    def aim(self, pan, tilt, *, epoch):
        if epoch != self.controller._epoch:
            raise RuntimeError('STOP invalidated this aim')
        return self._call(self.controller.aim(pan, tilt, expected_epoch=epoch), 2)

    def move(self, poses, hold_ms, *, epoch):
        """Play one move and wait for its end. ValueError: the poses fail the body's move check."""
        if epoch != self.controller._epoch:
            raise RuntimeError('STOP invalidated this move')
        return self._call(self.controller.move(poses, hold_ms, expected_epoch=epoch), MOVE_CALL_S)

    @property
    def epoch(self):
        return self.controller._epoch

    def describe(self):
        return self.controller.describe()

    def halt(self):
        """End the control link without waiting: release our lease, then disconnect."""
        if self._stopped.is_set():
            return
        self.controller.interrupt()
        asyncio.run_coroutine_threadsafe(self.controller.stop(), self.loop)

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

#!/usr/bin/env python3
"""Root-owned Polybot SSH helper: NDJSON to the tracker's authenticated UDP.

No PWM, camera, microphone, agent-text or eye interfaces are opened here. The
tracker remains the only actuator owner. IDLE/release returns to the selected
tracking mode, not torque-off. Install at /usr/local/libexec/robomap-polybot-control.py and
permit only `sudo -n /usr/bin/python3 -I` of that root-owned file.

Each input has the reported session/freshness token and a strictly increasing
integer id. Only fresh heartbeat packets renew an already accepted bounded aim;
status, reconnect and elapsed time can never arm it. Replies mean tracker
acceptance, not physical completion (prompt finish means accepted/submitting).
"""
import hmac
import json
import math
import os
import secrets
import select
import signal
import socket
import struct
import sys
import time
from pathlib import Path

KEY_PATH = Path('/etc/cerberus-stick.key')
HOLD_PATH = Path('/etc/cerberus-motors-disabled')
STATUS_PATH = Path('/run/cerberus-face-tracker.json')
PACKET = struct.Struct('!4s8s8sBhhB')
ZERO = b'\0' * 8
HELLO, IDLE, ARM, AIM, ACTION = range(5)
RESULTS = ('accepted', 'busy', 'release_required', 'rejected')
EMOTIONS = ('curious', 'delighted', 'surprised', 'love', 'sleepy', 'angry', 'sad', 'excited')
GIMBAL = ('aim', 'release', 'resume', 'nod', 'shake', 'scan')
PROMPTS = ('start', 'finish', 'cancel')
FRESH_S = .25
SILENCE_S = .30
REPORT_S = .10
EXCHANGE_S = .20
MAX_LINE = 2048
MAX_STATUS = 65536


def validate_command(kind, arguments):
    """Return a canonical command, rejecting extra fields and non-finite values."""
    if not isinstance(arguments, dict):
        raise ValueError('Command arguments must be an object.')
    if kind == 'face_tracking':
        if set(arguments) != {'enabled'} or type(arguments['enabled']) is not bool:
            raise ValueError('Face tracking requires exactly enabled: true or false.')
        return dict(arguments)
    if kind == 'emotion':
        if set(arguments) != {'mode'} or arguments['mode'] not in EMOTIONS:
            raise ValueError('Choose a supported Polybot emotion.')
        return dict(arguments)
    if kind == 'prompt':
        if set(arguments) != {'action'} or arguments['action'] not in PROMPTS:
            raise ValueError('Prompt action must be start, finish or cancel.')
        return dict(arguments)
    if kind != 'gimbal' or not set(arguments) <= {'action', 'pan', 'tilt', 'seconds'}:
        raise ValueError('Unknown Polybot command or arguments.')
    action = arguments.get('action')
    if action not in GIMBAL:
        raise ValueError('Choose a supported Polybot gimbal action.')
    pan, tilt, seconds = (arguments.get('pan', 0), arguments.get('tilt', 0), arguments.get('seconds', .25))
    if any(type(value) is not int or not -1000 <= value <= 1000 for value in (pan, tilt)):
        raise ValueError('Pan and tilt must be integers from -1000 to 1000.')
    if type(seconds) not in (int, float) or not .1 <= seconds <= 10 or not math.isfinite(seconds):
        raise ValueError('Aim duration must be finite and between 0.1 and 10 seconds.')
    return {'action': action, 'pan': pan, 'tilt': tilt, 'seconds': seconds}


def safe_status(path=STATUS_PATH, now=None):
    """Read only typed, explicitly public fields; never forward errors/transcripts."""
    now = time.time() if now is None else now
    try:
        with path.open('rb') as source:
            raw = source.read(MAX_STATUS + 1)
        if len(raw) > MAX_STATUS:
            raise ValueError
        data = json.loads(raw)
        updated = data.get('updated_at')
        if type(updated) not in (int, float) or not now - 2 <= updated <= now or not math.isfinite(updated):
            raise ValueError
        state = {'tracker_available': True,
                 'face_tracking_supported': type(data.get('face_tracking_enabled')) is bool}
        for key in ('running', 'dry_run', 'stick_control', 'stick_manual', 'stick_centering',
                    'eyes_connected', 'face_tracking_enabled'):
            if type(data.get(key)) is bool:
                state[key] = data[key]
        for key in ('pan_us', 'tilt_us', 'idle_pan_us', 'idle_tilt_us'):
            if type(data.get(key)) is int and 0 <= data[key] <= 10000:
                state[key] = data[key]
        phase = data.get('command_phase')
        if phase in ('idle', 'dictating', 'draining', 'submitting', 'ack', 'error'):
            state['command_phase'] = phase
        expression = data.get('expression')
        if expression in (*EMOTIONS, 'nod', 'shake', 'scan'):
            state['expression'] = expression
        return state
    except (OSError, ValueError, TypeError, AttributeError):
        return {'tracker_available': False}


class Tracker:
    """One nonblocking authenticated exchange; never retry a non-idempotent action."""
    def __init__(self, key, sock=None, clock=time.monotonic):
        if len(key) != 32:
            raise ValueError('Tracker key unavailable.')
        self.key, self.clock = key, clock
        self.sock = sock if sock is not None else socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setblocking(False)
        self.sock.connect(('127.0.0.1', 8791))
        self.challenge, self.until, self.pending = ZERO, 0., None
        self.readback = None
        self.readback_at = -math.inf

    def ready(self):
        return self.challenge != ZERO and self.clock() < self.until

    def send(self, op, callback, x=0, y=0, action=0):
        if self.pending is not None:
            raise ValueError('Tracker exchange busy.')
        if op != HELLO and not self.ready():
            callback(None, None)
            return
        request = secrets.token_bytes(8)
        while request == ZERO:
            request = secrets.token_bytes(8)
        body = PACKET.pack(b'POL1', request, ZERO if op == HELLO else self.challenge, op, x, y, action)
        self.pending = (request, self.clock() + EXCHANGE_S, callback)
        # The challenge is spent even when the outcome cannot be observed.
        self.challenge, self.until = ZERO, 0.
        try:
            self.sock.send(body + hmac.digest(self.key, body, 'sha256')[:16])
        except OSError:
            self.pending = None
            callback(None, None)

    def poll(self):
        for _ in range(16):
            try:
                packet = self.sock.recv(PACKET.size + 17)
            except BlockingIOError:
                break
            except OSError:
                break
            if len(packet) != PACKET.size + 16 or self.pending is None:
                continue
            body, tag = packet[:-16], packet[-16:]
            if not hmac.compare_digest(hmac.digest(self.key, body, 'sha256')[:16], tag):
                continue
            magic, request, challenge, result, pan, tilt, mode = PACKET.unpack(body)
            expected, deadline, callback = self.pending
            if (magic != b'POR1' or request != expected or result >= len(RESULTS)
                    or self.clock() >= deadline or (challenge == ZERO and result == 0)):
                continue
            self.pending = None
            self.challenge, self.until = challenge, self.clock() + .35
            self.readback = {'pan_us': pan, 'tilt_us': tilt, 'mode': mode}
            self.readback_at = self.clock()
            callback(RESULTS[result], dict(self.readback))
        if self.pending is not None and self.clock() >= self.pending[1]:
            _, _, callback = self.pending
            self.pending = None
            callback(None, None)

    def close(self):
        self.sock.close()


class Control:
    """Bounded command state machine, driven by stdin and the UDP socket."""
    def __init__(self, tracker, emit, clock=time.monotonic, inhibited=HOLD_PATH.exists, status=safe_status):
        self.tracker, self.emit, self.clock = tracker, emit, clock
        self.inhibited, self.status = inhibited, status
        self.session = secrets.token_hex(16)
        self.tokens = {}
        self.last_id, self.heartbeat = 0, -math.inf
        self.target, self.aim_until = None, 0.
        self.active = None
        self.generation = 0
        self.release_needed = False
        self.safe_pending = None
        self.cleanup_requested = False
        self.owned_prompt = self.owned_expression = False
        self.prompt_keepalive = False
        self.prompt_started = -math.inf
        self.problem = ''
        self.closed = False
        self.report_due = 0.

    def reply(self, ident, outcome, reason='', tracker=None):
        self.emit({'reply': ident, 'outcome': outcome, 'reason': reason, 'tracker': tracker})

    def report(self):
        now = self.clock()
        self.tokens = {token: deadline for token, deadline in self.tokens.items() if deadline > now}
        token = secrets.token_hex(8)
        self.tokens[token] = now + FRESH_S
        state = self.status()
        phase = state.get('command_phase')
        if self.prompt_keepalive and (phase in ('submitting', 'ack', 'error')
                or (phase == 'idle' and now - self.prompt_started > .75)):
            # The onboard worker may finish/cancel independently. Do not reserve
            # its UDP peer indefinitely after this helper's dictation has ended.
            self.owned_prompt = self.prompt_keepalive = False
        state.update(transport_hold=self.inhibited(), target=None if self.target is None else dict(self.target),
                     readback=None if self.tracker.readback is None else dict(self.tracker.readback),
                     readback_age_s=None if self.tracker.readback is None else round(now - self.tracker.readback_at, 3),
                     problem=self.problem or None)
        self.emit({'session': self.session, 'fresh': token, 'state': state})
        self.report_due = now + REPORT_S

    def _stop(self, reason):
        self.generation += 1
        self.target, self.aim_until = None, 0.
        self.prompt_keepalive = False
        self.release_needed = True
        self.cleanup_requested = self.owned_prompt or self.owned_expression
        if self.safe_pending is not None:
            self.reply(self.safe_pending['id'], 'refused', reason)
            self.safe_pending = None
        if self.active is not None:
            self.reply(self.active['id'], 'unknown', reason)
            self.active = None

    def shutdown(self):
        """No new arm after EOF; bounded drain can release/cancel with known auth."""
        self._stop('Station input ended; command outcome unknown.')
        self.cleanup_requested = True
        self.closed = True
        self._service_release()

    def drain(self):
        # Never depend on station input or an unbounded UDP wait at shutdown.
        deadline = time.monotonic() + .40
        while (self.tracker.pending is not None or self.release_needed or self.cleanup_requested):
            if time.monotonic() >= deadline:
                break
            self.tracker.poll()
            self._service_release()
            time.sleep(.005)

    def _service_release(self):
        if self.tracker.pending is not None:
            return
        if self.release_needed:
            self.release_needed = False
            if self.tracker.ready():
                self.tracker.send(IDLE, lambda *_: None)
            return
        if self.cleanup_requested:
            # Never cancel a pre-existing onboard prompt/expression merely
            # because a status-only SSH client connected and then closed.
            if self.inhibited() or not self.tracker.ready():
                self.cleanup_requested = False
                return
            if self.owned_prompt:
                self.owned_prompt = False
                self.tracker.send(ACTION, lambda *_: None, action=14)
            elif self.owned_expression:
                self.owned_expression = False
                self.tracker.send(ACTION, lambda *_: None, action=15)
            else:
                self.cleanup_requested = False

    def receive(self, message):
        if not isinstance(message, dict):
            raise ValueError('Input must be an object.')
        ident = message.get('id')
        if type(ident) is not int or not 0 < ident <= 2**53:
            raise ValueError('Input needs a positive integer id.')
        if (message.get('session') != self.session or not isinstance(message.get('fresh'), str)
                or self.tokens.get(message['fresh'], -math.inf) <= self.clock() or ident <= self.last_id):
            self.reply(ident, 'refused', 'Stale, replayed or foreign station request.')
            return
        self.last_id = ident
        do = message.get('do')
        allowed = {'id', 'session', 'fresh', 'do'} | ({'kind', 'arguments'} if do == 'command' else set())
        if set(message) != allowed or do not in ('heartbeat', 'stop', 'command'):
            self.reply(ident, 'refused', 'Unknown input fields or operation.')
            return
        if do == 'stop':
            self._stop('Station STOP interrupted the command; outcome unknown.')
            self.cleanup_requested = True
            self.reply(ident, 'unknown', 'Release/cancel requested; no completion or torque-off claim.')
            return
        if do == 'heartbeat':
            self.heartbeat = self.clock()
            if self.active is not None and self.tracker.pending is None:
                self._advance('accepted', None, self.active, from_input=True)
            elif self.target is not None and self.tracker.pending is None:
                self._renew()
            elif self.prompt_keepalive and self.tracker.pending is None:
                self._keep_prompt()
            return
        self._command(message)

    def _command(self, message):
        ident = message['id']
        try:
            arguments = validate_command(message['kind'], message['arguments'])
        except (ValueError, TypeError):
            self.reply(ident, 'refused', 'Invalid Polybot command arguments.')
            return
        kind = message['kind']
        if kind == 'face_tracking':
            state = self.status()
            if state.get('tracker_available') is not True:
                self.reply(ident, 'refused', 'Fresh tracker status required for face tracking.')
                return
            if type(state.get('face_tracking_enabled')) is not bool:
                self.reply(ident, 'refused', 'Face tracking unsupported; upgrade the onboard tracker.')
                return
        release = kind == 'gimbal' and arguments['action'] == 'release'
        safe = release or (kind == 'gimbal' and arguments['action'] == 'resume') or (
            kind == 'prompt' and arguments['action'] == 'cancel') or (
            kind == 'face_tracking' and arguments['enabled'] is False)
        if safe:
            self._stop('Safe exit interrupted the command; outcome unknown.')
        if self.inhibited() and not release:
            self._stop('Transport inhibit is present.')
            self.reply(ident, 'refused', 'Transport inhibit is present; no command sent.')
            return
        if safe and self.tracker.pending is not None:
            # Only a safe exit may await the spent challenge. Keep its ORIGINAL
            # freshness deadline, never renew it while waiting.
            self.safe_pending = message
            return
        if self.active is not None or self.tracker.pending is not None or (self.release_needed and not safe):
            self.reply(ident, 'refused', 'Polybot control is busy; command was not queued.')
            return
        if self.clock() - self.heartbeat >= SILENCE_S and not safe:
            self.reply(ident, 'refused', 'Fresh station heartbeat required.')
            return
        steps = []
        if not self.tracker.ready():
            steps.append((HELLO, 0, 0, 0))
        if safe:
            self.release_needed = False
        if kind == 'gimbal' and arguments['action'] in ('aim', 'release'):
            if release:
                steps.append((IDLE, 0, 0, 0))
                self.release_needed = False
            else:
                if self.target is None:
                    steps.extend(((IDLE, 0, 0, 0), (ARM, 0, 0, 0)))
                steps.append((AIM, arguments['pan'], arguments['tilt'], 0))
        else:
            if safe and kind != 'face_tracking':
                steps.append((IDLE, 0, 0, 0))
            if kind == 'emotion':
                action = EMOTIONS.index(arguments['mode']) + 1
            elif kind == 'prompt':
                action = PROMPTS.index(arguments['action']) + 12
            elif kind == 'face_tracking':
                action = 16 if arguments['enabled'] else 17
            else:
                action = {'nod': 9, 'shake': 10, 'scan': 11, 'resume': 15}[arguments['action']]
            steps.append((ACTION, 0, 0, action))
        self.active = {'id': ident, 'kind': kind, 'arguments': arguments, 'steps': steps,
                       'safe': safe, 'deadline': self.clock() + SILENCE_S}
        self._advance('accepted', None, from_input=True)

    def _ack(self, command, op, action, outcome, readback):
        # Observe even a late accepted reply to an interrupted request, so STOP
        # can cancel only actions started by this helper, never another client.
        if outcome == 'accepted' and op == ACTION:
            if 1 <= action <= 11:
                self.owned_expression = True
            elif action == 12:
                self.owned_prompt = True
                self.prompt_started = self.clock()
                self.prompt_keepalive = self.active is command and not self.closed
            elif action in (13, 14):
                self.owned_prompt = False
                self.prompt_keepalive = False
            elif action in (15, 17):
                self.owned_expression = False
        self._advance(outcome, readback, command)

    def _advance(self, outcome, readback, expected=None, from_input=False):
        command = self.active
        if command is None or (expected is not None and command is not expected):
            return
        if outcome != 'accepted':
            self.problem = 'Tracker outcome unknown; do not retry automatically.' if outcome is None else 'Tracker refused: ' + outcome
            self.reply(command['id'], 'unknown' if outcome is None else 'refused', self.problem, readback)
            self.active = None
            self._stop(self.problem)
            return
        aiming = command['kind'] == 'gimbal' and command['arguments']['action'] == 'aim'
        if (aiming and (self.clock() >= command['deadline'] or self.clock() - self.heartbeat >= SILENCE_S)):
            self._stop('Aim expired before acceptance; lease released.')
            return
        if command['steps']:
            op, x, y, action = command['steps'][0]
            # Never turn a delayed UDP reply into a new manual lease. Every ARM
            # and AIM must be driven by a newly received station input, not a
            # timer, a replay or an acknowledgment after station input stopped.
            if op in (ARM, AIM) and not from_input:
                return
            command['steps'].pop(0)
            # Recheck inhibition at every handshake step, not only before HELLO.
            if self.inhibited() and op != IDLE:
                self._stop('Transport inhibit is present.')
                return
            self.tracker.send(op, lambda result, state: self._ack(command, op, action, result, state), x, y, action)
            return
        if aiming:
            self.target = {'pan': command['arguments']['pan'], 'tilt': command['arguments']['tilt']}
            self.aim_until = self.clock() + command['arguments']['seconds']
        else:
            self.target, self.aim_until = None, 0.
        self.problem = ''
        self.reply(command['id'], 'accepted', 'Tracker accepted; not physical completion.', readback)
        self.active = None

    def _keep_prompt(self):
        # A prompt explicitly started here owns the UDP peer until finish/cancel.
        # IDLE keeps cancellation possible, but never arms or writes an actuator.
        generation = self.generation

        def kept(outcome, readback):
            if generation == self.generation and outcome != 'accepted':
                self.problem = 'Prompt ownership lost; cancellation is unconfirmed.'
                self._stop(self.problem)
                self.cleanup_requested = True
        if self.inhibited() or not self.tracker.ready():
            kept(None, None)
        else:
            self.tracker.send(IDLE, kept)

    def _renew(self):
        if self.clock() >= self.aim_until or self.clock() - self.heartbeat >= SILENCE_S or self.inhibited():
            self._stop('Manual lease ended.')
            return
        if not self.tracker.ready():
            self._stop('Tracker lease lost; a new explicit aim is required.')
            return
        generation = self.generation

        def renewed(outcome, readback):
            if generation != self.generation:
                return
            if outcome != 'accepted':
                self.problem = 'Aim renewal refused or unknown; a new explicit aim is required.'
                self._stop(self.problem)
        self.tracker.send(AIM, renewed, self.target['pan'], self.target['tilt'])

    def tick(self):
        now = self.clock()
        # Check station freshness before processing UDP replies, which may trigger ARM.
        if (self.target is not None or self.prompt_keepalive
                or (self.active is not None and not self.active['safe'])) and (
                now - self.heartbeat >= SILENCE_S or self.inhibited()
                or (self.target is not None and now >= self.aim_until)):
            self._stop('Station lease expired or transport inhibited.')
            self.cleanup_requested = True
        self.tracker.poll()
        if self.safe_pending is not None and self.tracker.pending is None:
            message, self.safe_pending = self.safe_pending, None
            if self.tokens.get(message['fresh'], -math.inf) <= now:
                self.reply(message['id'], 'refused', 'Safe exit expired before admission.')
            else:
                self._command(message)
        self._service_release()
        if now >= self.report_due:
            self.report()


def serve(control, input_fd=0):
    """Bounded nonblocking input; EOF/malformed/flooded streams end the lease."""
    os.set_blocking(input_fd, False)
    rest = b''
    try:
        while not control.closed:
            control.tick()
            if not select.select([input_fd], [], [], .02)[0]:
                continue
            chunk = os.read(input_fd, MAX_LINE + 1)
            if not chunk:
                break
            rest += chunk
            lines = rest.split(b'\n')
            rest = lines.pop()
            if len(rest) > MAX_LINE or len(lines) > 16:
                raise ValueError('Input exceeds bounds.')
            for line in lines:
                if not line or len(line) > MAX_LINE:
                    raise ValueError('Input exceeds bounds.')
                control.receive(json.loads(line))
    finally:
        control.shutdown()
        control.drain()


def main(tracker=None, inhibited=HOLD_PATH.exists, status=safe_status):
    """Serve the station on stdin/stdout. Without a tracker, open the onboard one with the key of KEY_PATH;
    the simulator of the station (robomap/station/simulated/polybot.py) gives its own tracker and status."""
    os.set_blocking(1, False)

    def emit(report):
        # Atomic small writes, never wait for a stopped SSH reader.
        data = (json.dumps(report, separators=(',', ':'), allow_nan=False) + '\n').encode()
        try:
            if os.write(1, data) != len(data):
                raise OSError('Short output write.')
        except OSError:
            raise EOFError from None

    try:
        if tracker is None:
            with KEY_PATH.open('rb') as source:
                raw = source.read(129)
            if len(raw) > 128:
                raise ValueError
            tracker = Tracker(bytes.fromhex(raw.decode('ascii').strip()))
        control = Control(tracker, emit, inhibited=inhibited, status=status)

        def interrupted(signum, frame):
            control.closed = True
        for sig in (signal.SIGHUP, signal.SIGTERM, signal.SIGINT):
            signal.signal(sig, interrupted)
        serve(control)
        return 0
    except (OSError, ValueError, UnicodeError, EOFError):
        try:
            emit({'problem': 'Polybot helper unavailable or invalid station input; lease ended.'})
        except (OSError, EOFError):
            pass
        return 1
    finally:
        if tracker is not None:
            tracker.close()


if __name__ == '__main__':
    sys.exit(main())

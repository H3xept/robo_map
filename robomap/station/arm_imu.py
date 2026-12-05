"""Station selection and single-owner, dead-man input for the arm transport.

The fleet condition protects admission, never acknowledged transport I/O. The
command lock orders late replies and safe exits without blocking STOP/reports.
"""
import math
import secrets
import threading

FRESH_S = .5
INPUT_S = .1
YAW_LIMIT = 30
PITCH_LIMIT = 15


class Controller:
    def __init__(self, fleet):
        self.fleet = fleet
        self._commands = threading.Lock()
        self.generation = secrets.token_hex(16)
        self.target = None
        self.enabled = False
        self.epoch = 0
        self.session = None
        self.token = None
        self.issued = -math.inf
        self.last_input = -math.inf
        self.engaging = False
        self.closing = 0
        self.cleanup = []

    def _invalidate(self):
        self.target, self.enabled = None, False
        self.session = self.token = None
        self.engaging = False
        self.epoch += 1
        self.generation = secrets.token_hex(16)
        self.fleet.changed.notify_all()

    def interrupt(self, name):
        """Called under the fleet condition before Arm.halt; never waits for I/O."""
        if self.target == name:
            self._invalidate()

    def observe(self):
        """Invalidate lost/faulted selections while the fleet condition is held."""
        self._refresh()

    def _refresh(self):
        if not self.target or not self.enabled:
            return
        arm = self.fleet.robots[self.target]
        state = arm.imu_state
        expired = self.session and self.fleet.monotonic() - self.last_input >= FRESH_S
        if (expired or self.fleet.stop_pressed or arm.link() != 'ok' or arm.problem
                or not state['enabled'] or state['state'] == 'fault'):
            self._invalidate()
            arm.halt()  # Invalidate transport admission before a queued input can write.
            self.closing += 1
            self.cleanup.append(arm)

    def status(self):
        with self.fleet.changed:
            return {'enabled': self.enabled, 'robot': self.target if self.enabled else None,
                    'generation': self.generation, 'yaw_limit_deg': YAW_LIMIT,
                    'pitch_limit_deg': PITCH_LIMIT}

    def blocks(self, arm):
        state = arm.imu_state
        return (self.target == arm.name or self.closing
                or state['enabled'] or state['state'] == 'returning')

    def _check(self, arm, epoch):
        if self.epoch != epoch or self.target != arm.name:
            raise RuntimeError('IMU admission invalidated; release A and enable again')
        if self.fleet.stop_pressed:
            raise RuntimeError('STOP invalidated IMU admission')
        if arm.link() != 'ok' or arm.problem:
            raise RuntimeError(arm.problem or 'arm link unavailable; enable again after reconnect')

    def _view(self, arm):
        return {'robot': arm.name, 'generation': self.generation, 'imu': arm.imu_state}

    def _safe_exit(self, arm, *, release=False):
        # An unknown outcome must not be replayed. Only safe return commands follow.
        try:
            if release:
                try:
                    arm.imu_command('release')
                except (OSError, ValueError):
                    pass
            return arm.imu_command('disable')
        finally:
            with self.fleet.changed:
                self.closing -= 1

    def _failed(self, arm, epoch):
        with self.fleet.changed:
            if self.epoch == epoch:
                self._invalidate()
                arm.halt()
            self.closing += 1
        try:
            self._safe_exit(arm, release=True)
        except (OSError, ValueError):
            pass  # Transport/readback retain the real fault, never claim restoration.

    def enable(self, arm):
        with self.fleet.changed:
            self._refresh()
            if self.closing:
                raise RuntimeError('IMU return/disable is still in progress')
            if self.target:
                if self.target != arm.name:
                    raise RuntimeError(f'IMU already selects {self.target}; disable it first')
                if not self.enabled:
                    raise RuntimeError('IMU enable is already in progress; origin will not be recaptured')
                return self._view(arm)  # Duplicate enable never captures a new origin.
            self.fleet.ready(arm.name, 'imu_control')
            if self.fleet.stop_pressed:
                raise RuntimeError('STOP prevents enabling IMU control')
            if arm.link() != 'ok':
                raise RuntimeError('the station has no link to the arm now')
            if arm.imu_state['state'] == 'returning':
                raise RuntimeError('the arm is still returning to its captured origin')
            if arm.imu_state['state'] == 'fault' or arm.imu_state['problem']:
                raise RuntimeError(arm.imu_state['problem'] or 'arm IMU fault; restore before enabling again')
            if arm.imu_state['enabled']:
                raise RuntimeError('arm IMU is already active without a selection; disable it first')
            self.target = arm.name
            self.epoch += 1
            epoch = self.epoch
            transport_epoch = arm.imu_epoch
        with self._commands:
            try:
                with self.fleet.changed:
                    self._check(arm, epoch)
                arm.imu_command('enable', expected_epoch=transport_epoch)
                with self.fleet.changed:
                    self._check(arm, epoch)
                    if not arm.imu_state['enabled'] or arm.imu_state['state'] == 'fault':
                        raise RuntimeError('arm did not enable IMU control')
                    self.enabled = True
                    self.generation = secrets.token_hex(16)
                    return self._view(arm)
            except (OSError, ValueError, RuntimeError):
                self._failed(arm, epoch)
                raise

    def disable(self, arm, *, selected=False):
        with self.fleet.changed:
            if selected and (self.target != arm.name or not self.enabled):
                raise RuntimeError('robot must match the selected arm')
            if self.target == arm.name:
                self._invalidate()  # Invalidate pending admissions before waiting for transport.
            arm.halt()  # Non-acknowledged STOP invalidates pending transport admissions immediately.
            self.closing += 1
        with self._commands:
            self._safe_exit(arm)
            with self.fleet.changed:
                return self._view(arm)

    def _receipt(self, *, accepted=False):
        self.token = secrets.token_hex(16)
        self.issued = self.fleet.monotonic()
        return {'state': 'held', 'session': self.session, 'token': self.token, 'accepted': accepted}

    def process(self, arm, message):
        action = message.get('action')
        fields = {'engage': {'robot', 'action'},
                  'sample': {'robot', 'action', 'session', 'token', 'yaw_deg', 'pitch_deg', 'age_ms'},
                  'release': {'robot', 'action', 'session'},
                  'disable': {'robot', 'action'}}
        if not isinstance(action, str) or action not in fields or set(message) != fields[action]:
            raise ValueError('invalid IMU action or fields')
        if action == 'disable':
            answer = self.disable(arm, selected=True)
            return {'state': 'disabled', **answer}
        started = self.fleet.monotonic()
        with self.fleet.changed:
            self._refresh()
            if self.target != arm.name or not self.enabled:
                raise RuntimeError('robot must match the selected arm; enable IMU control first')
            epoch = self.epoch
            transport_epoch = arm.imu_epoch
            self._check(arm, epoch)
            if action == 'engage':
                if self.session or self.engaging:
                    raise RuntimeError('busy: another IMU clutch owns this session')
                if arm.imu_state['state'] != 'ready':
                    raise RuntimeError('arm is not ready; wait for return to the captured origin')
                self.engaging = True
            elif not self.session or message['session'] != self.session:
                raise RuntimeError('not this IMU session; cannot affect another operator')
            elif action == 'release':
                self.session = self.token = None
                self.fleet.changed.notify_all()
            else:
                problem = None
                token = message['token']
                if (not isinstance(token, str) or not token.isascii()
                        or not secrets.compare_digest(token, self.token or '')):
                    problem = 'consumed or invalid IMU token; input is never replayed'
                elif not all(type(message[key]) in (int, float) and finite(message[key])
                             for key in ('yaw_deg', 'pitch_deg', 'age_ms')):
                    problem = 'IMU samples need finite degrees and age_ms 0..100'
                elif not 0 <= message['age_ms'] <= 100:
                    problem = 'IMU samples need age_ms 0..100'
                elif started - self.issued >= FRESH_S:
                    problem = 'IMU input token expired; release A and enable again'
                self.token = None  # Single use, before waiting on the command lock.
                if problem:
                    self._invalidate()
                    arm.halt()
                    self.closing += 1
                else:
                    issued = self.issued
        with self._commands:
            if action == 'sample' and problem:
                try:
                    self._safe_exit(arm, release=True)
                except (OSError, ValueError):
                    pass
                raise RuntimeError(problem)
            try:
                with self.fleet.changed:
                    self._check(arm, epoch)
                    if action == 'sample':
                        if self.session != message['session']:
                            raise RuntimeError('release invalidated this IMU sample')
                        now = self.fleet.monotonic()
                        if now - started + message['age_ms'] / 1000 > INPUT_S:
                            raise RuntimeError('IMU sample became stale before transport admission')
                        if now - issued >= FRESH_S:
                            raise RuntimeError('IMU input token expired')
                arguments = ({'yaw_deg': max(-YAW_LIMIT, min(YAW_LIMIT, message['yaw_deg'])),
                              'pitch_deg': max(-PITCH_LIMIT, min(PITCH_LIMIT, message['pitch_deg']))}
                             if action == 'sample' else {})
                if action in ('engage', 'sample'):
                    arguments['expected_epoch'] = transport_epoch
                answer = arm.imu_command(action, **arguments)
                with self.fleet.changed:
                    self._check(arm, epoch)
                    if action == 'sample' and self.session != message['session']:
                        raise RuntimeError('release invalidated this IMU sample')
                    now = self.fleet.monotonic()
                    if now - started >= FRESH_S or (action == 'sample' and now - issued >= FRESH_S):
                        raise RuntimeError('late IMU reply; release A and enable again')
                    if arm.imu_state['state'] == 'fault':
                        raise RuntimeError(arm.imu_state['problem'] or 'arm IMU fault')
                    if action == 'release':
                        return {'state': 'released', 'imu': arm.imu_state}
                    if action == 'engage':
                        self.engaging = False
                        self.session = secrets.token_hex(16)
                    self.last_input = now
                    return self._receipt(accepted=action == 'sample' and answer.get('accepted', True))
            except (OSError, ValueError, RuntimeError):
                self._failed(arm, epoch)
                raise

    def tick(self):
        with self.fleet.changed:
            self._refresh()
            pending, self.cleanup = self.cleanup, []
        for arm in pending:
            with self._commands:
                try:
                    self._safe_exit(arm, release=True)
                except (OSError, ValueError):
                    pass


def finite(value):
    try:
        return math.isfinite(value)
    except (TypeError, ValueError, OverflowError):
        return False

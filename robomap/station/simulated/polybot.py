"""The simulated Polybot: the sidecar program of the robot, with the onboard tracker simulated on this computer.

The adapter (robomap/station/polybot.py) starts this program instead of ssh to the robot:
`python3 -u -m robomap.station.simulated.polybot`, in the folder of the repository. The program runs the real
sidecar (robomap/devices/polybot_sidecar.py: Control, serve, and NDJSON on stdin and stdout) against the real UDP
control of the onboard tracker (robomap/devices/polybot_tracker/stick_control.py and stick_motion.py) on a loopback
port. Only the face tracker around them is simulated: no camera, eyes, microphone or motors. Its expressions take
their time and name themselves in the status, a prompt goes through the phases of the voice worker, and it gives
the same busy answers as the robot: an expression while the station aims the gimbal, an expression or a second
prompt start while a prompt runs, and an aim while a prompt runs.
"""
import argparse
import json
import math
import secrets
import signal
import socket
import sys
import tempfile
import threading
import time
from pathlib import Path

from robomap.devices import polybot_sidecar as sidecar
from robomap.devices.polybot_tracker.stick_control import StickControl
from robomap.devices.polybot_tracker.stick_motion import StickMotion

HOME = (1500, 900)            # the static forward pose: idle_pan_us and idle_tilt_us
PAN_RANGE = (900, 2100)       # as face_tracker.py
TILT_RANGE = (400, 1800)
LOOP_S = .035                 # face_tracker.py claims an action twice in each loop of 0.07 s
STEP_US = 33                  # the tracker moves the gimbal at most this far in one loop
# An expression: its seconds, the swing of pan and tilt in µs, and the period of the swing in seconds. On the
# tracker an emotion takes 6.8 to 7.8 s, and a nod, shake or scan 2.5 to 5.2 s (agent_tools.py). The order is the
# order of the tracker actions 1 to 11 (STICK_PRESETS of face_tracker.py).
EXPRESSIONS = {'curious': (7.0, 60, 40, 1.8), 'delighted': (7.2, 50, 60, 1.2), 'surprised': (6.8, 30, 90, 2.4),
               'love': (7.8, 40, 30, 2.6), 'sleepy': (7.6, 20, 80, 3.8), 'angry': (7.0, 90, 30, .9),
               'sad': (7.4, 30, 70, 3.7), 'excited': (7.2, 80, 60, .7),
               'nod': (2.5, 0, 120, .8), 'shake': (3.0, 150, 0, .75), 'scan': (5.2, 350, 0, 5.2)}
NAMES = tuple(EXPRESSIONS)
PROMPTS = {12: 'start', 13: 'finish', 14: 'cancel'}
COMMAND_MODES = {'dictating': 3, 'draining': 4, 'submitting': 5, 'ack': 6, 'error': 7}   # as face_tracker.py
DICTATE_S = 30.               # dictation ends by itself after this time, as if the person stopped talking
AFTER_DICTATION = (('draining', .5), ('submitting', 1.5), ('ack', 1.), ('idle', math.inf))


class Onboard:
    """The face tracker of the robot with no camera, eyes or motors. It owns the real StickControl and StickMotion
    on a loopback port, plays expressions, runs the phases of a prompt and writes the status file of the tracker."""

    def __init__(self, key, status_path, scale=1.):
        self.control = StickControl(key, ('127.0.0.1', 0))
        self.port = self.control._socket.getsockname()[1]     # the sidecar sends here, not to port 8791
        self.status_path, self.scale = status_path, scale
        self.tracking = False                 # face tracking; off is the static forward pose
        self.expression = None                # (name, start, end) of the playing expression
        self.phase, self.phase_end, self.after = 'idle', math.inf, ()
        self.stick = StickMotion(self.control, HOME, PAN_RANGE, TILT_RANGE, HOME, lambda axis, pulse: None,
                                 lambda: False, lambda: COMMAND_MODES.get(self.phase, 0))
        self._stopped = threading.Event()
        self._thread = threading.Thread(target=self._run, name='simulated-polybot', daemon=True)

    def start(self):
        self._publish()
        self.stick.start()
        self._thread.start()

    def close(self):
        self._stopped.set()
        if self._thread.ident is not None:
            self._thread.join()
        self.stick.close()

    def _run(self):
        while not self._stopped.wait(LOOP_S):
            now = time.monotonic()
            if now >= self.phase_end:
                self._next_phase(now)
            self.stick.set_tracker_policy(0 if self.expression is None else 2, False)
            self.stick.handle_action(self._action)
            if self.expression is not None and now >= self.expression[2]:
                self.expression = None
            self._move(time.monotonic())
            self._publish()

    def _action(self, action):
        """The answer of face_tracker.py to a tracker action: 0 accepted, 1 busy, 3 rejected."""
        now = time.monotonic()
        if action in (16, 17):
            self.tracking = action == 16
            self.expression = None
            if not self.tracking:
                self.phase, self.phase_end, self.after = 'idle', math.inf, ()
            return 0
        if action in PROMPTS:
            return 0 if self._prompt(PROMPTS[action], now) else 1
        if action == 15:
            self.expression = None
            return 0
        if self.phase != 'idle':
            return 1
        if not 1 <= action <= len(NAMES):
            return 3
        name = NAMES[action - 1]
        self.expression = (name, now, now + EXPRESSIONS[name][0] * self.scale)
        return 0

    def _prompt(self, action, now):
        if action == 'start':
            if self.phase != 'idle':
                return False
            self.phase, self.phase_end, self.after = 'dictating', now + DICTATE_S * self.scale, AFTER_DICTATION
            self.expression = None
        elif action == 'finish':
            if self.phase != 'dictating':
                return False
            self._next_phase(now)
        else:
            self.phase, self.phase_end, self.after = 'idle', math.inf, ()
        return True

    def _next_phase(self, now):
        (self.phase, seconds), self.after = self.after[0], self.after[1:]
        self.phase_end = now + seconds * self.scale

    def _move(self, now):
        # The tracker writes only while the station holds no aim; StickMotion checks that.
        state = self.stick.snapshot()
        pan, tilt = HOME
        if self.expression is not None:
            name, start, _ = self.expression
            _, pan_us, tilt_us, period = EXPRESSIONS[name]
            swing = math.sin(2 * math.pi * (now - start) / (period * self.scale))
            pan, tilt = pan + round(pan_us * swing), tilt + round(tilt_us * swing)
        self.stick.apply_tracker(state.epoch, max(state.pan - STEP_US, min(state.pan + STEP_US, pan)),
                                 max(state.tilt - STEP_US, min(state.tilt + STEP_US, tilt)))

    def _publish(self):
        # The fields of update_status in face_tracker.py that the sidecar forwards.
        state = self.stick.snapshot()
        status = {'updated_at': time.time(), 'running': True, 'dry_run': False, 'stick_control': True,
                  'stick_manual': state.manual, 'stick_centering': state.centering, 'eyes_connected': True,
                  'face_tracking_enabled': self.tracking, 'pan_us': state.pan, 'tilt_us': state.tilt,
                  'idle_pan_us': HOME[0], 'idle_tilt_us': HOME[1], 'command_phase': self.phase,
                  'expression': None if self.expression is None else self.expression[0]}
        temporary = self.status_path.with_suffix('.tmp')
        temporary.write_text(json.dumps(status, separators=(',', ':')) + '\n')
        temporary.replace(self.status_path)


class Loopback(socket.socket):
    """The UDP socket of the sidecar. Its Tracker connects to the fixed port 8791; this socket goes to the simulator."""

    def __init__(self, port):
        super().__init__(socket.AF_INET, socket.SOCK_DGRAM)
        self.port = port

    def connect(self, address):
        super().connect(('127.0.0.1', self.port))


def main(argv=None):
    parser = argparse.ArgumentParser(description='The simulated Polybot of the station: NDJSON on stdin and stdout.')
    parser.add_argument('--scale', type=float, default=1., help='multiply the time of expressions and prompts')
    args = parser.parse_args(argv)
    if not 0 < args.scale <= 100:
        parser.error('--scale must be above 0 and at most 100')

    def stop(signum, frame):
        # Until the sidecar takes the signals: clean up the simulator and its status folder, then end.
        raise SystemExit(0)
    for sig in (signal.SIGHUP, signal.SIGTERM, signal.SIGINT):
        signal.signal(sig, stop)
    key = secrets.token_bytes(32)
    with tempfile.TemporaryDirectory(prefix='robomap-polybot-') as folder:
        path = Path(folder) / 'face-tracker.json'
        onboard = Onboard(key, path, args.scale)
        try:
            onboard.start()
            return sidecar.main(sidecar.Tracker(key, Loopback(onboard.port)), lambda: False,
                                lambda: sidecar.safe_status(path))
        finally:
            onboard.close()


if __name__ == '__main__':
    sys.exit(main())

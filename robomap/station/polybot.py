"""Polybot control over a fixed root-owned SSH/NDJSON helper.

The helper talks only to authenticated tracker UDP; no signing key leaves the
Pi. Commands return tracker acceptance, never motion/task completion. Release
and STOP return control to the selected tracking mode, not emergency motor torque-off.

A simulated Polybot runs the same helper with a simulated onboard tracker on this computer
(robomap/station/simulated/polybot.py) instead of SSH; everything else stays the same.
"""
import json
import math
import os
import select
import subprocess
import sys
import threading
import time

from robomap.devices.polybot_sidecar import validate_command
from robomap.station.settings import ROOT

PING_S = .10
SILENT_S = .40
RETRY_S = 2.
COMMAND_S = 1.2
MAX_LINE = 4096
HELPER = '/usr/local/libexec/robomap-polybot-control.py'
SIMULATOR = (sys.executable, '-u', '-m', 'robomap.station.simulated.polybot')


class Polybot:
    kind = 'polybot'
    can = ['emotion', 'gimbal', 'prompt', 'face_tracking', 'imu_mode']

    def __init__(self, config):
        self.name, self.host = config.name, config.host
        self.camera = config.camera
        self.host_key_alias = config.host_key_alias
        self.simulated = config.simulated
        self.problem = 'The station has not reached Polybot yet.'
        self.heard = -math.inf
        self._lock = threading.RLock()
        self._closed = threading.Event()
        self._process = None
        self._pipe = None
        self._session = self._fresh = None
        self._state = {}
        self._sequence = 0
        self._epoch = 0
        self._pending = None
        self._heartbeats = True
        self._pinged = -math.inf

    @property
    def command_epoch(self):
        with self._lock:
            return self._epoch

    def link(self):
        with self._lock:
            return 'ok' if (not self._closed.is_set() and self._pipe is not None
                            and time.monotonic() - self.heard < SILENT_S) else 'lost'

    def describe(self):
        with self._lock:
            linked = self.link() == 'ok'
            return {**self._state, 'link': 'ok' if linked else 'lost',
                    'state_live': linked and self._state.get('tracker_available') is True,
                    'problem': self.problem or (None if linked else 'Polybot SSH link is unavailable.'),
                    'command_phase': self._state.get('command_phase', 'unknown'),
                    'transport_hold': self._state.get('transport_hold'),
                    'target': self._state.get('target') if linked else None,
                    'control_pending': self._pending is not None,
                    'stop_limitation': 'Release/STOP returns to the selected tracking mode (face tracking by default); not motor torque-off.'}

    def _send(self, do, **fields):
        # All writes fit PIPE_BUF and are nonblocking. A full pipe is a failure,
        # never a queue of actions to replay when SSH eventually recovers.
        if (self._closed.is_set() or self._pipe is None or self._session is None
                or self._fresh is None or time.monotonic() - self.heard >= SILENT_S):
            raise OSError('Polybot link is unavailable; no command sent.')
        self._sequence += 1
        ident = self._sequence
        data = (json.dumps({'id': ident, 'session': self._session, 'fresh': self._fresh,
                            'do': do, **fields}, separators=(',', ':'), allow_nan=False) + '\n').encode()
        try:
            if os.write(self._pipe, data) != len(data):
                raise OSError('Short Polybot write.')
        except OSError:
            self._heartbeats = False
            self.problem = 'Polybot SSH input is blocked or closed; command outcome unknown.'
            raise OSError(self.problem) from None
        return ident

    def _interrupt(self, reason):
        self._epoch += 1
        self._heartbeats = False
        if self._pending is not None:
            self._pending['result'] = {'outcome': 'unknown', 'reason': reason}
            self._pending['event'].set()
            self._pending = None

    def command(self, kind, *, expected_epoch=None, **arguments):
        arguments = validate_command(kind, arguments)
        safe = ((kind == 'gimbal' and arguments['action'] in ('release', 'resume'))
                or (kind == 'prompt' and arguments['action'] == 'cancel')
                or (kind == 'face_tracking' and arguments['enabled'] is False))
        with self._lock:
            if expected_epoch is not None and expected_epoch != self._epoch:
                raise ValueError('Polybot command was invalidated by STOP or release.')
            if kind == 'face_tracking':
                if self.link() != 'ok' or self._state.get('tracker_available') is not True:
                    raise OSError('Fresh tracker status required for face tracking.')
                if type(self._state.get('face_tracking_enabled')) is not bool:
                    raise ValueError('Face tracking unsupported; upgrade the onboard tracker.')
                if self._state.get('transport_hold') is not False:
                    raise ValueError('Transport inhibit is present or unknown; no command sent.')
            if safe:
                self._interrupt('Interrupted by safe exit; tracker outcome unknown.')
            elif self._pending is not None:
                raise ValueError('Polybot command is busy; no command queued.')
            if self.link() != 'ok':
                self.problem = 'Polybot SSH link is unavailable; no command sent.'
                raise OSError(self.problem)
            if not safe and not self._heartbeats:
                # Only a newly admitted explicit command can lift this hold.
                # STOP/release must not renew an old aim if their write was lost.
                self._send('heartbeat')
                self._heartbeats = True
            event = threading.Event()
            ident = self._send('command', kind=kind, arguments=arguments)
            pending = {'id': ident, 'event': event, 'result': None}
            self._pending = pending
        # Reader never takes the fleet lock, and halt never waits for this event.
        event.wait(COMMAND_S)
        with self._lock:
            result = pending['result']
            if result is None:
                if self._pending is pending:
                    self._pending = None
                    self._interrupt('Command acknowledgment timed out.')
                    try:
                        self._send('stop')
                    except OSError:
                        pass
                self.problem = 'Polybot acknowledgment timed out; outcome unknown. Do not retry automatically.'
                raise OSError(self.problem)
            outcome = result.get('outcome')
            if outcome == 'accepted':
                return {'accepted': True, 'outcome': 'accepted', 'tracker': result.get('tracker'),
                        'meaning': ('Prompt finish accepted/submitting; not agent task completion.'
                                    if kind == 'prompt' and arguments['action'] == 'finish'
                                    else 'Tracker accepted; not physical completion.')}
            self.problem = result.get('reason') or 'Polybot command refused or unknown.'
            if outcome == 'refused':
                raise ValueError(self.problem)
            raise OSError(self.problem)

    def tick(self):
        with self._lock:
            now = time.monotonic()
            if self._heartbeats and now - self._pinged >= PING_S and self.link() == 'ok':
                self._pinged = now
                try:
                    self._send('heartbeat')
                except OSError:
                    self._interrupt('Heartbeat transport failed; command outcome unknown.')

    def halt(self):
        """Invalidate admissions immediately; never wait behind an acknowledgment."""
        with self._lock:
            self._interrupt('Station STOP interrupted command; tracker outcome unknown.')
            try:
                self._send('stop')
            except OSError:
                self.problem = 'STOP link unavailable; manual tracker lease expires within 450 ms of its last renewal. Selected tracking mode may continue.'

    def close(self):
        with self._lock:
            if self._closed.is_set():
                return
            self.halt()
            self._closed.set()
            process = self._process
            if process is not None and process.poll() is None:
                process.terminate()

    def _hear(self, report):
        """Deliver replies independently of fleet_lock; accept only helper state."""
        with self._lock:
            if not isinstance(report, dict):
                raise ValueError('Invalid Polybot helper report.')
            if 'reply' in report:
                if self._pending is not None and report['reply'] == self._pending['id']:
                    if report.get('outcome') not in ('accepted', 'refused', 'unknown'):
                        raise ValueError('Invalid Polybot command result.')
                    self._pending['result'] = report
                    self._pending['event'].set()
                    self._pending = None
                return
            session, fresh, state = report.get('session'), report.get('fresh'), report.get('state')
            if (not isinstance(session, str) or len(session) != 32
                    or not isinstance(fresh, str) or len(fresh) != 16 or not isinstance(state, dict)):
                raise ValueError('Polybot helper did not supply fresh state.')
            if self._session is not None and session != self._session:
                self._interrupt('Polybot helper restarted; command outcome unknown.')
            self._session, self._fresh = session, fresh
            self._state = state
            self.heard = time.monotonic()
            self.problem = state.get('problem') or ''

    def _disconnected(self):
        with self._lock:
            self._pipe = None
            self._session = self._fresh = None
            self._interrupt('Polybot SSH input ended; command outcome unknown.')
            self.problem = 'Polybot SSH link ended; reconnect never replays commands.'


def _ssh_arguments(robot):
    arguments = ['ssh', '-T', '-o', 'BatchMode=yes', '-o', 'StrictHostKeyChecking=yes',
                 '-o', 'ConnectTimeout=5', '-o', 'ServerAliveInterval=1', '-o', 'ServerAliveCountMax=2']
    if robot.host_key_alias:
        arguments += ['-o', 'HostKeyAlias=' + robot.host_key_alias]
    return arguments + ['--', robot.host, 'sudo', '-n', '/usr/bin/python3', '-I', HELPER]


def watch(robot, fleet_lock):
    """Maintain SSH, or the local simulator; fleet_lock is deliberately never needed by the reader.

    Station tick supplies heartbeats, so a stalled station cannot keep an aim
    alive merely because this reader thread is still running. No deployment,
    key copying, command replay or remote shell/program option is supported.
    """
    while not robot._closed.is_set():
        process = None
        try:
            # The simulator writes its faults to the station's stderr, so that a developer sees them.
            process = subprocess.Popen(list(SIMULATOR) if robot.simulated else _ssh_arguments(robot),
                                       stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                       stderr=None if robot.simulated else subprocess.DEVNULL, bufsize=0,
                                       cwd=ROOT if robot.simulated else None)
            with robot._lock:
                if robot._closed.is_set():
                    process.terminate()
                    break
                robot._process = process
                robot._pipe = process.stdin.fileno()
                os.set_blocking(robot._pipe, False)
            os.set_blocking(process.stdout.fileno(), False)
            rest = b''
            while not robot._closed.is_set():
                if not select.select([process.stdout], [], [], .10)[0]:
                    if process.poll() is not None:
                        break
                    with robot._lock:
                        if robot._session is not None and time.monotonic() - robot.heard >= SILENT_S:
                            raise OSError('Polybot helper reports stopped.')
                    continue
                chunk = os.read(process.stdout.fileno(), MAX_LINE + 1)
                if not chunk:
                    break
                rest += chunk
                lines = rest.split(b'\n')
                rest = lines.pop()
                if len(rest) > MAX_LINE:
                    raise ValueError('Oversized Polybot helper output.')
                for line in lines:
                    if not line or len(line) > MAX_LINE:
                        raise ValueError('Invalid Polybot helper output.')
                    robot._hear(json.loads(line))
        except (OSError, ValueError):
            pass
        finally:
            robot._disconnected()
            if process is not None:
                if process.poll() is None:
                    process.terminate()
                try:
                    process.wait(timeout=1)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()
                process.stdin.close()
                process.stdout.close()
            with robot._lock:
                robot._process = None
        robot._closed.wait(RETRY_S)

"""The robot arm (reBot Arm B601-DM). It stands in one place. It can wave, and it can draw the graph of a function
in the air.

The wave is a motion that a person recorded on the teleoperation rig of the Halo (robomap/station/motion.py).
A graph is a path of joint angles that graph.py computes from a formula such as x**2.
The station starts robomap/devices/arm_sidecar.py on the computer of the arm over ssh and sends it the wave once.
That program moves the motors and reports the joints; it ends a motion by itself when it does not hear the station
for 2 s.
"""
import json
import math
import os
import select
import secrets
import shlex
import subprocess
import threading
import time

from robomap.devices import arm_sidecar as sidecar
from robomap.station import graph, motion, settings

SIDECAR = settings.ROOT / "robomap" / "devices" / "arm_sidecar.py"
SILENT_S = 3.0        # the link to the arm is lost after this time without a report
RETRY_S = 5.0
PING_S = 0.5          # the arm program must hear the station 2 times per second
SEND_S = 1.0          # the longest wait for room in the link: a drawing is larger than the pipe buffer
MAX_WAVES = 3
JOINTS = {1: "base", 2: "shoulder", 3: "elbow", 4: "wrist 1", 5: "wrist 2", 6: "wrist 3", 7: "gripper"}


class Arm:
    kind = "arm"
    can = ["wave", "graph", "imu_control"]
    camera = ""                                   # the arm carries no camera: it has no position

    def __init__(self, config: settings.Arm):
        self.name, self.host = config.name, config.host
        try:
            recorded = motion.load(config.wave)
        except ValueError as error:
            raise settings.SettingsError(f"[arm] wave = {config.wave!r}: {error}") from None
        # J1 to J6: the gripper does not wave, and its zero is not the same on the rig
        self.learn = {"do": "learn", "hz": recorded["hz"], "frames": [row[:6] for row in recorded["frames"]]}
        self.wave_s = len(recorded["frames"]) / recorded["hz"]
        self.board = graph.Board.of(config)
        try:
            graph.check_board(self.board)
        except ValueError as error:
            raise settings.SettingsError(f"[arm] board: {error}") from None
        self.pipe = None                          # file number for commands to the arm program; None = no link
        self.joints = []                          # the newest report of the arm program
        self.problem = "The station did not reach the computer of the arm yet."
        self.heard = -math.inf                    # time of the newest report on the monotonic clock
        self.pinged = 0.0
        self.ssh: subprocess.Popen | None = None
        self._imu_condition = threading.Condition(threading.RLock())
        self._imu_epoch = 0
        self._imu_serial = 0
        self._imu_session = ""
        self._imu_pending = {}
        self._imu_state = {"enabled": False, "state": "disabled", "origin_deg": None,
                           "controlled_joints": [1, 3], "restored": False, "problem": None}

    @property
    def imu_epoch(self):
        with self._imu_condition:
            return self._imu_epoch

    @property
    def imu_state(self):
        with self._imu_condition:
            state = dict(self._imu_state)
            state["controlled_joints"] = list(state["controlled_joints"])
            if state["origin_deg"] is not None:
                state["origin_deg"] = list(state["origin_deg"])
            return state

    def _interrupt_imu(self, problem):
        self._imu_epoch += 1
        for pending in self._imu_pending.values():
            if pending["action"] not in ("release", "disable"):
                pending["error"] = problem
        self._imu_condition.notify_all()

    def _small_write(self, command):
        """Never queue/retry an IMU target behind a full SSH pipe."""
        if self.pipe is None:
            raise OSError("the arm SSH link is unavailable")
        data = (json.dumps(command, separators=(",", ":"), allow_nan=False) + "\n").encode()
        if len(data) > 4096:
            raise ValueError("arm IMU request is too large")
        try:
            if os.write(self.pipe, data) != len(data):
                raise OSError("partial arm command write")
        except OSError:
            self.close()
            raise OSError("arm SSH write failed; return to the original pose is unconfirmed") from None

    def imu_command(self, action, *, expected_epoch=None, **fields):
        if action not in ("enable", "engage", "sample", "release", "disable"):
            raise ValueError("unknown arm IMU action")
        with self._imu_condition:
            epoch = self._imu_epoch
            if expected_epoch is not None and expected_epoch != epoch:
                raise OSError("arm IMU admission expired; no command sent")
            if self.pipe is None or self.link() != "ok":
                raise OSError("the arm SSH link is unavailable")
            if action == "enable" and self._imu_state["enabled"]:
                return self.imu_state
            session = secrets.token_hex(16) if action == "enable" else self._imu_session
            if not session:
                if action in ("release", "disable") and self._imu_state["state"] == "disabled":
                    return self.imu_state
                raise ValueError("enable arm IMU control first")
            if set(fields) - {"yaw_deg", "pitch_deg"} or (fields and action != "sample"):
                raise ValueError("unexpected arm IMU fields")
            self._imu_serial += 1
            ident = self._imu_serial
            pending = {"action": action, "error": None, "answer": None}
            self._imu_pending[ident] = pending
            try:
                self._small_write({"do": "imu", "action": action, "session": session, "id": ident, **fields})
                if action == "enable":
                    self._imu_session = session
                deadline = time.monotonic() + 1.5
                while pending["answer"] is None and pending["error"] is None:
                    left = deadline - time.monotonic()
                    if left <= 0:
                        self.halt()
                        raise OSError("arm IMU reply timed out; original-pose return is unconfirmed")
                    self._imu_condition.wait(left)
                if pending["error"]:
                    raise OSError(pending["error"])
                return pending["answer"]
            finally:
                self._imu_pending.pop(ident, None)

    def _refuse_imu_motion(self):
        if self._imu_state["enabled"] or self._imu_state["state"] == "returning":
            raise ValueError("disable IMU control and wait for its original-pose return first")

    def send(self, **command) -> None:
        """Write one command line. A command that finds no room in the link for SEND_S is lost. When a part of it went
        out already, the station ends the link, so that the arm program never reads half a command."""
        with self._imu_condition:
            if self.pipe is None:
                return
            data = (json.dumps(command, separators=(",", ":")) + "\n").encode()
            size, deadline = len(data), time.monotonic() + SEND_S
            try:
                while data:
                    try:
                        data = data[os.write(self.pipe, data):]
                    except BlockingIOError:
                        left = deadline - time.monotonic()
                        if left <= 0:
                            raise
                        select.select([], [self.pipe], [], left)
            except OSError:
                if len(data) < size:
                    self.close()

    def wave(self, times: int) -> float:
        """Start a wave. Returns its time in seconds."""
        with self._imu_condition:
            self._refuse_imu_motion()
            self.send(do="wave", times=times)
        return round(times * (self.wave_s + 1), 1)

    def plan(self, function, x_min: float, x_max: float, y_min: float | None = None,
             y_max: float | None = None) -> graph.Drawing:
        """The drawing of y = function(x) on the board of this arm. Raises ValueError with the reason."""
        return graph.plan(self.board, function, x_min, x_max, y_min, y_max)

    def check(self, drawing: graph.Drawing) -> float:
        """The time of a drawing in seconds from the pose of the newest report: the way to the board, the curve and the
        way back. The checks are the ones of the arm program. Raises ValueError with the reason."""
        self._refuse_imu_motion()
        angles = {joint["joint"]: math.radians(joint["angle_deg"]) for joint in self.joints}
        if not set(sidecar.JOINTS) <= set(angles):
            raise ValueError("the arm program reported no joint angles yet")
        try:
            _, whole = sidecar.traced(angles, {"hz": graph.HZ, "frames": drawing.frames})
        except sidecar.Refusal as refusal:
            raise ValueError(str(refusal)) from None
        return round(len(whole) / graph.HZ + 1, 1)

    def draw(self, drawing: graph.Drawing) -> None:
        """Start a drawing that check() accepted."""
        with self._imu_condition:
            self._refuse_imu_motion()
            self.send(do="draw", hz=graph.HZ, frames=drawing.frames)

    def link(self) -> str:
        return "ok" if time.monotonic() - self.heard < SILENT_S else "lost"

    def halt(self) -> None:
        with self._imu_condition:
            self._interrupt_imu("arm IMU was interrupted by STOP")
            if self.pipe is not None:
                try:
                    self._small_write({"do": "stop"})
                except OSError:
                    pass

    def close(self) -> None:
        """End the ssh session. The arm program then switches the motors off and ends."""
        with self._imu_condition:
            self._interrupt_imu("the arm SSH link closed; original-pose return is unconfirmed")
            self.pipe = None
            self._imu_state.update(enabled=False, state="fault", restored=False,
                                   problem="arm link lost; original-pose return is unconfirmed")
            if self.ssh and self.ssh.poll() is None:
                self.ssh.terminate()

    def tick(self) -> None:
        now = time.monotonic()
        if now - self.pinged >= PING_S:
            self.pinged = now
            self.send(do="ping")

    def hear(self, report: dict) -> tuple[str, str] | None:
        """Take one report of the arm program. Returns (state, reason) when the report ends a motion."""
        self.heard = time.monotonic()
        if "joints" in report:
            self.joints, self.problem = report["joints"], ""
        if "problem" in report:
            self.problem = report["problem"]
        with self._imu_condition:
            if isinstance(report.get("imu"), dict):
                self._imu_state = dict(report["imu"])
            pending = self._imu_pending.get(report.get("imu_id"))
            if pending is not None:
                if report.get("imu_ok") is True:
                    pending["answer"] = self.imu_state
                else:
                    pending["error"] = report.get("imu_error") or "the arm refused IMU control"
                self._imu_condition.notify_all()
        ended = report.get("motion", "started")
        if ended == "started":
            return None
        return (ended if ended in ("done", "stopped") else "failed"), report.get("why", "")

    def describe(self) -> dict:
        lost = self.link() == "lost"
        return {"link": "lost" if lost else "ok",
                "problem": self.problem or ("The station has no link to the computer of the arm." if lost else None),
                "joints": [{**joint, "name": JOINTS[joint["joint"]]} for joint in self.joints],
                "imu": self.imu_state}


def watch(arm: Arm, lock, on_report) -> None:
    """Keep the arm program running on the computer of the arm, and give each of its reports to on_report(arm, report).
    `lock` guards the fields of the arm."""
    program = SIDECAR.read_text()
    while True:
        ssh = subprocess.Popen(
            ["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=5", "-o", "ServerAliveInterval=1",
             "-o", "ServerAliveCountMax=3", arm.host, "exec python3 -u -c " + shlex.quote(program)],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        try:                          # the wave first, with a blocking write: it is larger than the pipe buffer
            data = (json.dumps(arm.learn) + "\n").encode()
            while data:
                data = data[os.write(ssh.stdin.fileno(), data):]
        except OSError:
            pass                      # ssh ended: its error text follows on stdout
        os.set_blocking(ssh.stdin.fileno(), False)        # a full link must not block the station
        with lock:
            with arm._imu_condition:
                arm._interrupt_imu("the arm SSH session changed")
                arm._imu_session = ""
                arm._imu_state = {"enabled": False, "state": "disabled", "origin_deg": None,
                                  "controlled_joints": [1, 3], "restored": False, "problem": None}
                arm.pipe, arm.ssh = ssh.stdin.fileno(), ssh
        for line in ssh.stdout:
            try:
                report = json.loads(line)
            except ValueError:
                report = None
            if isinstance(report, dict):
                on_report(arm, report)
            else:                     # an error text of ssh or of Python
                with lock:
                    arm.problem = f"The computer of the arm says: {line.decode(errors='replace').strip()}"
        with lock:
            arm.close()
        ssh.stdin.close()
        ssh.wait()
        time.sleep(RETRY_S)

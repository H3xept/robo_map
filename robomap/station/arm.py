"""The robot arm (reBot Arm B601-DM). It stands in one place. It can wave, and it can draw the graph of a function
in the air.

The wave is a motion that a person recorded on the teleoperation rig of the Halo (robomap/station/motion.py).
A graph is a path of joint angles that graph.py computes from a formula such as x**2.
The station starts robomap/devices/arm_sidecar.py on the computer of the arm over ssh and sends it the wave once.
That program moves the motors and reports the joints; it ends a motion by itself when it does not hear the station
for 2 s. A simulated arm runs robomap/station/simulated/arm.py on this computer instead, with the same commands and
reports.

The link to the arm program (Linked and watch()) also serves the SO-101 arm (so101.py): its arm program speaks the same
protocol on this computer.
"""
import json
import math
import os
import select
import shlex
import subprocess
import sys
import threading
import time

from robomap.devices import arm_sidecar as sidecar
from robomap.station import graph, motion, settings

SIDECAR = settings.ROOT / "robomap" / "devices" / "arm_sidecar.py"
SIMULATOR = [sys.executable, "-u", "-m", "robomap.station.simulated.arm"]
SILENT_S = 3.0        # the link to the arm is lost after this time without a report
RETRY_S = 5.0
PING_S = 0.5          # the arm program must hear the station 2 times per second
SEND_S = 1.0          # the longest wait for room in the link: a drawing is larger than the pipe buffer
MAX_WAVES = 3
JOINTS = {1: "base", 2: "shoulder", 3: "elbow", 4: "wrist 1", 5: "wrist 2", 6: "wrist 3", 7: "gripper"}


class Linked:
    """The link of the station to an arm program that speaks the protocol of robomap/devices/arm_sidecar.py: one
    command per line on its standard input, one report per line on its standard output. watch() keeps the program
    running. A subclass says which program it is and what the arm can do."""
    kind = "arm"
    camera = ""                                   # an arm carries no camera: it has no position
    can: list[str] = []
    joint_names: dict[int, str] = {}
    far = ""                                      # where the arm program runs, for people

    def __init__(self, name: str, simulated: bool, wave: dict):
        """`wave` is the recorded wave as the arm program learns it: {"hz": 50, "frames": [[degrees, ...], ...]}."""
        self.name, self.simulated = name, simulated
        self.learn = {"do": "learn", **wave}
        self.wave_s = len(wave["frames"]) / wave["hz"]
        self.pipe = None                          # file number for commands to the arm program; None = no link
        self.joints = []                          # the newest report of the arm program
        self.problem = f"The station did not reach {self.far} yet."
        self.heard = -math.inf                    # time of the newest report on the monotonic clock
        self.pinged = 0.0
        self.process: subprocess.Popen | None = None  # the arm program (or the ssh session to it), or the simulator
        self.ended = threading.Event()            # close() was called: watch() starts no new link

    def program(self) -> tuple[list[str], str]:
        """The command that starts the arm program or its simulator, and who says its lines that are no report."""
        raise NotImplementedError

    def send(self, **command) -> None:
        """Write one command line. A command that finds no room in the link for SEND_S is lost. When a part of it went
        out already, the station ends the link, so that the arm program never reads half a command."""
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
        except OSError:       # a full or closed link: the arm program ends a motion by itself after 2 s of silence
            if len(data) < size:
                self.cut()

    def wave(self, times: int) -> float:
        """Start a wave. Returns its time in seconds."""
        self.send(do="wave", times=times)
        return round(times * (self.wave_s + 1), 1)

    def link(self) -> str:
        return "ok" if time.monotonic() - self.heard < SILENT_S else "lost"

    def halt(self) -> None:
        self.send(do="stop")

    @property
    def closed(self) -> bool:
        return self.ended.is_set()

    def cut(self) -> None:
        """End the link. The arm program then switches the motors off and ends; watch() starts a new link."""
        if self.process and self.process.poll() is None:
            self.process.terminate()

    def close(self) -> None:
        """End the link for good: watch() returns."""
        self.ended.set()
        self.cut()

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
        ended = report.get("motion", "started")
        if ended == "started":
            return None
        return (ended if ended in ("done", "stopped") else "failed"), report.get("why", "")

    def describe(self) -> dict:
        lost = self.link() == "lost"
        return {"link": "lost" if lost else "ok",
                "problem": self.problem or (f"The station has no link to {self.far}." if lost else None),
                "joints": [{**joint, "name": self.joint_names[joint["joint"]]} for joint in self.joints]}


class Arm(Linked):
    """The reBot Arm B601-DM. Its arm program runs on the computer of the arm, over ssh."""
    can = ["wave", "graph"]
    joint_names = JOINTS
    far = "the computer of the arm"

    def __init__(self, config: settings.Arm):
        try:
            recorded = motion.load(config.wave)
        except ValueError as error:
            raise settings.SettingsError(f"[arm] wave = {config.wave!r}: {error}") from None
        # J1 to J6: the gripper does not wave, and its zero is not the same on the rig
        super().__init__(config.name, config.simulated,
                         {"hz": recorded["hz"], "frames": [row[:6] for row in recorded["frames"]]})
        self.host = config.host
        self.board = graph.Board.of(config)
        try:
            graph.check_board(self.board)
        except ValueError as error:
            raise settings.SettingsError(f"[arm] board: {error}") from None

    def program(self) -> tuple[list[str], str]:
        if self.simulated:
            return SIMULATOR, "The simulated arm says"
        return (["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=5", "-o", "ServerAliveInterval=1",
                 "-o", "ServerAliveCountMax=3", self.host, "exec python3 -u -c " + shlex.quote(SIDECAR.read_text())],
                "The computer of the arm says")

    def plan(self, function, x_min: float, x_max: float, y_min: float | None = None,
             y_max: float | None = None) -> graph.Drawing:
        """The drawing of y = function(x) on the board of this arm. Raises ValueError with the reason."""
        return graph.plan(self.board, function, x_min, x_max, y_min, y_max)

    def check(self, drawing: graph.Drawing) -> float:
        """The time of a drawing in seconds from the pose of the newest report: the way to the board, the curve and the
        way back. The checks are the ones of the arm program. Raises ValueError with the reason."""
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
        self.send(do="draw", hz=graph.HZ, frames=drawing.frames)

def watch(arm: Linked, lock, on_report) -> None:
    """Keep the arm program running (or the simulator of a simulated arm), and give each of its reports to
    on_report(arm, report) until arm.close(). `lock` guards the fields of the arm."""
    command, where = arm.program()
    while not arm.closed:
        process = subprocess.Popen(command, cwd=settings.ROOT, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                   stderr=subprocess.STDOUT)
        try:                          # the wave first, with a blocking write: it is larger than the pipe buffer
            data = (json.dumps(arm.learn) + "\n").encode()
            while data:
                data = data[os.write(process.stdin.fileno(), data):]
        except OSError:
            pass                      # the program ended: its error text follows on stdout
        os.set_blocking(process.stdin.fileno(), False)        # a full link must not block the station
        with lock:
            arm.pipe, arm.process = process.stdin.fileno(), process
        if arm.closed:                # close() came before arm.process was set: it did not end this link
            process.terminate()
        for line in process.stdout:
            try:
                report = json.loads(line)
            except ValueError:
                report = None
            if isinstance(report, dict):
                on_report(arm, report)
            else:                     # an error text of ssh or of Python
                with lock:
                    arm.problem = f"{where}: {line.decode(errors='replace').strip()}"
        with lock:
            arm.pipe = None           # before the file closes: its number can go to another file
        process.stdin.close()
        process.stdout.close()
        process.wait()
        arm.ended.wait(RETRY_S)

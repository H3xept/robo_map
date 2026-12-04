"""The robot arm (reBot Arm B601-DM). It stands in one place and can wave.

The wave is a motion that a person recorded on the teleoperation rig of the Halo (robomap/station/motion.py).
The station starts robomap/devices/arm_sidecar.py on the computer of the arm over ssh and sends it the wave once.
That program moves the motors and reports the joints; it ends a wave by itself when it does not hear the station for 2 s.
"""
import json
import math
import os
import shlex
import subprocess
import time

from robomap.station import motion, settings

SIDECAR = settings.ROOT / "robomap" / "devices" / "arm_sidecar.py"
SILENT_S = 3.0        # the link to the arm is lost after this time without a report
RETRY_S = 5.0
PING_S = 0.5          # the arm program must hear the station 2 times per second
MAX_WAVES = 3
JOINTS = {1: "base", 2: "shoulder", 3: "elbow", 4: "wrist 1", 5: "wrist 2", 6: "wrist 3", 7: "gripper"}


class Arm:
    kind = "arm"
    can = ["wave"]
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
        self.pipe = None                          # file number for commands to the arm program; None = no link
        self.joints = []                          # the newest report of the arm program
        self.problem = "The station did not reach the computer of the arm yet."
        self.heard = -math.inf                    # time of the newest report on the monotonic clock
        self.pinged = 0.0
        self.ssh: subprocess.Popen | None = None

    def send(self, **command) -> None:
        if self.pipe is None:
            return
        try:
            os.write(self.pipe, (json.dumps(command) + "\n").encode())
        except OSError:
            pass      # a full or closed link: the arm program ends a wave by itself after 2 s of silence

    def wave(self, times: int) -> float:
        """Start a wave. Returns its time in seconds."""
        self.send(do="wave", times=times)
        return round(times * (self.wave_s + 1), 1)

    def link(self) -> str:
        return "ok" if time.monotonic() - self.heard < SILENT_S else "lost"

    def halt(self) -> None:
        self.send(do="stop")

    def close(self) -> None:
        """End the ssh session. The arm program then switches the motors off and ends."""
        if self.ssh and self.ssh.poll() is None:
            self.ssh.terminate()

    def tick(self) -> None:
        now = time.monotonic()
        if now - self.pinged >= PING_S:
            self.pinged = now
            self.send(do="ping")

    def hear(self, report: dict) -> tuple[str, str] | None:
        """Take one report of the arm program. Returns (state, reason) when the report ends a wave."""
        self.heard = time.monotonic()
        if "joints" in report:
            self.joints, self.problem = report["joints"], ""
        if "problem" in report:
            self.problem = report["problem"]
        ended = report.get("wave", "started")
        if ended == "started":
            return None
        return (ended if ended in ("done", "stopped") else "failed"), report.get("why", "")

    def describe(self) -> dict:
        lost = self.link() == "lost"
        return {"link": "lost" if lost else "ok",
                "problem": self.problem or ("The station has no link to the computer of the arm." if lost else None),
                "joints": [{**joint, "name": JOINTS[joint["joint"]]} for joint in self.joints]}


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
            arm.pipe = None           # before the file closes: its number can go to another file
        ssh.stdin.close()
        ssh.wait()
        time.sleep(RETRY_S)

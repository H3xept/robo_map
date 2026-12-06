"""The shoulder robot: an Orange Pi 5 Pro with a camera that can yaw and pitch. A person wears it.

The robot runs its own dashboard (robot-control-gui.service) on port 8765 of the Orange Pi loopback. The station
reaches that port through an ssh tunnel and reads GET /gimbal/tracking/state: a JSON object with `enabled` and,
when the tracking has a fault, `error`. That is the dashboard's tracking state. It is not the servo feedback and
not the state of the face tracker.

The same port has motion routes of the operator dashboard. The station sends nothing to them: this adapter reads
only. The station never starts or restarts a service on the Orange Pi.

The position of the robot comes from its camera: name that camera in [shoulder] camera of station.toml.
"""
import json
import math
import subprocess
import time
import urllib.request

from robomap.station import settings

TRACKING_STATE = "/gimbal/tracking/state"
SILENT_S = 5.0        # the link is lost after this time without an answer
POLL_S = 1.0
RETRY_S = 5.0


class Shoulder:
    kind = "shoulder"
    simulated = False                             # the shoulder has no simulator
    can: list[str] = []                           # the station reads only

    def __init__(self, config: settings.Shoulder):
        self.name, self.host, self.camera = config.name, config.host, config.camera
        self.dashboard_port, self.local_port = config.dashboard_port, config.local_port
        self.tracking: dict | None = None         # the newest answer of the dashboard
        self.problem = "The station did not reach the shoulder robot yet."
        self.heard = -math.inf                    # time of the newest answer on the monotonic clock
        self.tunnel: subprocess.Popen | None = None

    def link(self) -> str:
        return "ok" if time.monotonic() - self.heard < SILENT_S else "lost"

    def halt(self) -> None:
        pass                                      # the station starts no motion of this robot

    def close(self) -> None:
        if self.tunnel and self.tunnel.poll() is None:
            self.tunnel.terminate()

    def tick(self) -> None:
        pass

    def describe(self) -> dict:
        lost = self.link() == "lost"
        return {"link": "lost" if lost else "ok",
                "problem": self.problem or ("The station has no link to the shoulder robot." if lost else None),
                "tracking": None if lost else self.tracking}


def read_tracking(port: int) -> dict:
    with urllib.request.urlopen(f"http://127.0.0.1:{port}{TRACKING_STATE}", timeout=3) as response:
        state = json.load(response)
    if not isinstance(state, dict) or not isinstance(state.get("enabled"), bool):
        raise ValueError(f"{TRACKING_STATE} did not answer with a JSON object that has `enabled`")
    return {"enabled": state["enabled"], **({"error": str(state["error"])} if state.get("error") else {})}


def watch(robot: Shoulder, lock) -> None:
    """Keep the ssh tunnel to the dashboard of the robot open, and read the tracking state once per second.
    `lock` guards the fields of the robot."""
    forward = f"127.0.0.1:{robot.local_port}:127.0.0.1:{robot.dashboard_port}"
    while True:
        tunnel = subprocess.Popen(
            ["ssh", "-N", "-o", "BatchMode=yes", "-o", "ExitOnForwardFailure=yes", "-o", "ConnectTimeout=5",
             "-o", "ServerAliveInterval=2", "-o", "ServerAliveCountMax=3", "-L", forward, robot.host],
            stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
        robot.tunnel = tunnel
        while tunnel.poll() is None:
            try:
                tracking, problem = read_tracking(robot.local_port), ""
            except (OSError, ValueError) as error:
                tracking, problem = None, f"The dashboard of the shoulder robot does not answer: {error}"
            with lock:
                robot.problem = problem
                if tracking is not None:
                    robot.tracking, robot.heard = tracking, time.monotonic()
            time.sleep(POLL_S)
        with lock:
            robot.problem = ("The ssh tunnel to the shoulder robot ended: "
                             + (tunnel.stderr.read().decode(errors="replace").strip() or f"exit code {tunnel.returncode}"))
        time.sleep(RETRY_S)

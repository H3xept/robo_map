"""The link from the station to the locate services on the Halo. One service, one ssh session, one camera."""
import re
import subprocess
import threading
from collections import deque

from robomap import wire
from robomap.station.fusion import Fusion
from robomap.station.settings import ROOT, Halo
from robomap.station.ssh import Remote, finish, show_lines
from robomap.station.tracker import Tracker

GLOG_LINE = re.compile(r"^[IWEF]\d{8} ")     # COLMAP log lines, for example I20261205 07:13:32.123 ...
RETRY_S = 5.0                                # wait before a lost service is started again
NOTES = ["Near taped point 8 the map is wrong by about 1.9 m.",
         "Around taped points 9 to 12 the map sits a few metres off the floor plan drawing, "
         "so a position can appear outside the top wall."]


def say(text: str) -> None:
    print(f"[station] {text}", flush=True)


def deploy(halo: Halo) -> None:
    """Copy the code that runs on the Halo: the wire format, the locator and the map tools."""
    bundle = subprocess.run(["tar", "-C", str(ROOT), "--exclude", "__pycache__", "-cf", "-", "robomap/__init__.py",
                             "robomap/wire.py", "robomap/locator", "robomap/mapping"],
                            capture_output=True, check=True).stdout
    Remote(halo.host).run(f"mkdir -p {halo.app} && tar -C {halo.app} -xf -", stdin=bundle)


def venue_of(hello: dict) -> dict:
    """What the dashboard and the agent need of the map: walls, taped points, named places."""
    walls = sorted({tuple(round(value, 2) for value in wall) for wall in hello["walls"]})
    walls = [wall for wall in walls if wall[:2] != wall[2:]]
    xs = [x for wall in walls for x in wall[0::2]]
    ys = [y for wall in walls for y in wall[1::2]]
    return {"walls": walls, "stops": hello["stops"], "floor": hello["floor"], "notes": NOTES,
            "bounds": [min(xs), min(ys), max(xs), max(ys)] if walls else [0, 0, 50, 40],
            "places": [{"name": f"point {stop['point']}", "x": round(stop["xy"][0], 2), "y": round(stop["xy"][1], 2)}
                       for stop in hello["stops"]]}


class Locator:
    """One locate service on the Halo."""

    def __init__(self, halo: Halo, instance: str):
        self.halo, self.instance = halo, instance       # settings.NAME allows no shell characters in the instance
        self.remote = Remote(halo.host)
        self.process, self.recent = None, deque(maxlen=30)

    def start(self, forget_camera: str | None = None) -> None:
        forget = f" --forget-camera {forget_camera}" if forget_camera else ""
        self.process = self.remote.start(
            f"cd {self.halo.app} && exec {self.halo.python} -u -m robomap.locator.service --instance {self.instance} "
            f"--root {self.halo.root} --radius {self.halo.radius:g}{forget}")
        threading.Thread(target=show_lines, daemon=True, args=(
            self.process.stderr, f"halo {self.instance}", lambda line: not GLOG_LINE.match(line), self.recent)).start()

    def receive(self) -> dict:
        message = wire.read_message(self.process.stdout)
        if message is None:
            raise ConnectionError("the locate service on the Halo stopped. Its last lines:\n  " + "\n  ".join(self.recent))
        return message

    def ask(self, camera: str, jpeg: bytes, mount: dict | None = None, gravity: list[float] | None = None) -> dict:
        request = {"camera": camera, "jpeg": len(jpeg)}
        if mount:
            request["mount"] = mount
        if gravity:
            request["gravity"] = gravity
        try:
            wire.write_message(self.process.stdin, request, jpeg)
        except (BrokenPipeError, ValueError) as error:
            raise ConnectionError(f"cannot send to the locate service on the Halo: {error}") from error
        return self.receive()

    def stop_and_check(self) -> str:
        finish(self.process, 20)
        pattern = f'"[r]obomap.locator.service --instance {self.instance} "'
        memory = f"/dev/shm/venue-live-{self.instance}"
        left = self.remote.run(f'pgrep -u "$(id -un)" -f {pattern} || true; '
                               f'test -e {memory} && echo "memory-copy" || true').split()
        if left:
            self.remote.run(f'pkill -u "$(id -un)" -f {pattern} || true; sleep 1; rm -rf {memory}')
            return f"Halo, camera {self.instance}: found {' '.join(left)} after the stop, removed it"
        return f"Halo, camera {self.instance}: no service runs, no memory copy left"


class Link(threading.Thread):
    """Keeps the locate service of one camera running, and moves its pictures and answers. `mount` is the body mount
    of the camera (settings.Mount as a dict): the locate service turns the camera pose into the pose of the wearer.
    `fusion` fuses the steps and turns of the board with each answer (fusion.py); None leaves the answers as they are."""

    def __init__(self, tracker: Tracker, halo: Halo, camera: str, forget_focal: bool = False, recorder=None,
                 mount: dict | None = None, fusion: Fusion | None = None):
        super().__init__(daemon=True)
        self.tracker, self.camera, self.recorder, self.mount, self.fusion = tracker, camera, recorder, mount, fusion
        self.locator, self.forget_focal = Locator(halo, camera), forget_focal

    def run(self) -> None:
        while not self.tracker.stopping:
            reply = None
            try:
                self.locator.start(self.camera if self.forget_focal else None)
                hello = self.locator.receive()
                self.tracker.set_venue(venue_of(hello))
                self.tracker.set_camera(self.camera, "ready", f"Map loaded: {hello['map_frames']} map frames")
                say(f"camera {self.camera}: map loaded on the Halo in {hello['load_seconds']} s, "
                    f"{hello['map_frames']} map frames. Saved focal lengths: {hello['cameras'] or 'none yet'}")
                while (picture := self.tracker.take(self.camera)) is not None:
                    reply = picture.reply
                    answer = self.locator.ask(self.camera, picture.jpeg, self.mount, picture.gravity)
                    if self.fusion:
                        answer = self.fusion.fuse(answer, picture.taken, picture.odometry)
                    answer = self.tracker.record(answer, picture.taken)
                    if self.recorder:
                        self.recorder.add(answer, picture.jpeg)
                    if reply is not None:
                        reply.set(answer)
                        reply = None
            except (ConnectionError, OSError) as error:
                if self.tracker.stopping:
                    return
                reason = str(error)
                say(f"camera {self.camera}: {reason}")
                self.tracker.set_camera(self.camera, "lost", f"{reason.splitlines()[0]} The station tries again.")
                if reply is not None:
                    reply.set({"camera": self.camera, "error": reason.splitlines()[0]})
                finish(self.locator.process, 5)
                with self.tracker.lock:                 # wait, but not when the station stops
                    self.tracker.lock.wait_for(lambda: self.tracker.stopping, RETRY_S)

    def stop_and_check(self) -> str:
        self.join(20)                                   # let the picture at the Halo finish
        return self.locator.stop_and_check()

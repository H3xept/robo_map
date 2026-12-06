"""The link from the station to the locate services on this Mac. One service, one process, one camera."""
import subprocess
import threading
from collections import deque
from pathlib import Path

from robomap import wire
from robomap.station.settings import ROOT
from robomap.station.settings import Locator as LocatorSettings
from robomap.station.ssh import finish, show_lines
from robomap.station.tracker import Tracker

RETRY_S = 5.0                                # wait before a lost service is started again
NOTES = ["Near taped point 8 the map is wrong by about 1.9 m.",
         "Around taped points 9 to 12 the map sits a few metres off the floor plan drawing, "
         "so a position can appear outside the top wall."]


def say(text: str) -> None:
    print(f"[station] {text}", flush=True)


def in_repository(path: str) -> Path:
    """A settings path: absolute, from the home folder (~), or relative to the repository."""
    return ROOT / Path(path).expanduser()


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
    """One locate service, a child process of the station."""

    def __init__(self, settings: LocatorSettings, instance: str, focal: float, min_inliers: int):
        self.settings, self.instance = settings, instance
        self.focal, self.min_inliers = focal, min_inliers
        self.process, self.recent = None, deque(maxlen=30)

    def start(self) -> None:
        s = self.settings
        python = in_repository(s.python)
        if not python.exists():
            raise ConnectionError(f"{python} does not exist: make the locator venv (docs/runbook.md)")
        # own session: Ctrl-C reaches only the station, which then stops the services in order
        self.process = subprocess.Popen(
            [str(python), "-u", "-m", "robomap.locator.service", "--instance", self.instance,
             "--root", str(in_repository(s.root)), "--radius", f"{s.radius:g}", "--top-near", str(s.top_near),
             "--top-lost", str(s.top_lost), "--focal", f"{self.focal:g}", "--min-inliers", str(self.min_inliers)],
            cwd=ROOT, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE, start_new_session=True)
        threading.Thread(target=show_lines, daemon=True, args=(
            self.process.stderr, f"locator {self.instance}", lambda line: True, self.recent)).start()

    def receive(self) -> dict:
        message = wire.read_message(self.process.stdout)
        if message is None:
            raise ConnectionError("the locate service stopped. Its last lines:\n  " + "\n  ".join(self.recent))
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
            raise ConnectionError(f"cannot send to the locate service: {error}") from error
        return self.receive()

    def stop_and_check(self) -> str:
        finish(self.process, 20)
        if self.process is not None and self.process.poll() is None:
            self.process.kill()
            self.process.wait(5)
            return f"locator, camera {self.instance}: the service did not stop, killed it"
        return f"locator, camera {self.instance}: no service runs"


class Link(threading.Thread):
    """Keeps the locate service of one camera running, and moves its pictures and answers. `focal` is the calibrated
    focal length of the camera in pixels. `min_inliers` is the fewest inliers of a pose for a fix. `mount` is the body
    mount of the camera (settings.Mount as a dict): the locate service turns the camera pose into the pose of the
    wearer."""

    def __init__(self, tracker: Tracker, settings: LocatorSettings, camera: str, focal: float, min_inliers: int,
                 recorder=None, mount: dict | None = None):
        super().__init__(daemon=True)
        self.tracker, self.camera, self.recorder, self.mount = tracker, camera, recorder, mount
        self.locator = Locator(settings, camera, focal, min_inliers)

    def run(self) -> None:
        while not self.tracker.stopping:
            reply = None
            try:
                self.locator.start()
                hello = self.locator.receive()
                self.tracker.set_venue(venue_of(hello))
                self.tracker.set_camera(self.camera, "ready", f"Map loaded: {hello['map_frames']} map frames")
                say(f"camera {self.camera}: map loaded in {hello['load_seconds']} s on {hello['device']}, "
                    f"{hello['map_frames']} map frames. Focal length: {hello['focal']:g} px")
                while (picture := self.tracker.take(self.camera)) is not None:
                    reply = picture.reply
                    answer = self.tracker.record(self.locator.ask(self.camera, picture.jpeg, self.mount, picture.gravity),
                                                 picture.taken)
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
        self.join(20)                                   # let the picture in the locate service finish
        return self.locator.stop_and_check()

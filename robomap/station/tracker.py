"""The positions that the station knows: the newest picture of each camera, the answers of the last 60 s, the steady
position of each camera (steady.py), and the fused path of each camera that sends IMU samples (fusion.py).

The tracker does no input or output. A camera source gives it pictures (submit) and IMU samples (move), the link to
the locator of that camera takes the pictures (take) and gives the answers back (record), and the dashboard listens
(listen, snapshot). The tracker also keeps the newest picture of each camera for the Feeds tab of the dashboard
(frame), after the locator took it.
"""
import queue
import threading
import time
from collections import deque
from typing import NamedTuple

from robomap.station.fusion import Fusion
from robomap.station.steady import SteadyFilter

TRAIL_MS = 60_000     # the dashboard draws the answers of this time
OLD_MS = 5_000        # a position older than this is not current
FLOOR_MARGIN_M = 1.0  # a fix further than this outside the walls of the venue is off the floor
SIMULATED = {"state": "ready", "message": "Simulated: a simulator of the station gives the positions of this camera"}


def now_ms() -> int:
    return int(time.time() * 1000)


class UnknownCamera(Exception):
    """A picture came for a camera name that the station does not have."""


class Reply:
    """The place where the sender of one picture waits for its answer."""

    def __init__(self):
        self.done, self.answer = threading.Event(), None

    def set(self, answer: dict) -> None:
        self.answer = answer
        self.done.set()


class Picture(NamedTuple):
    """One picture that waits for the locator of its camera."""
    jpeg: bytes
    taken: int                      # when the camera took it, in station milliseconds
    reply: Reply | None             # the sender waits here for the answer
    gravity: list[float] | None     # the direction of gravity in camera axes, when the board measured it


class Frame(NamedTuple):
    """The newest picture of one camera, for the live feed of the dashboard."""
    jpeg: bytes
    taken: int                      # when the camera took it, in station milliseconds
    n: int                          # 1 for the first picture of this camera, then one more for each picture


class Tracker:
    def __init__(self, clock=now_ms):
        self.clock = clock
        self.lock = threading.Condition()                  # guards everything below
        self.cameras: dict[str, dict] = {}                 # name -> {"state": loading, ready or lost, "message"}
        self.simulated: set[str] = set()                   # the cameras that a simulator of the station stands in for
        self.waiting: dict[str, Picture] = {}               # name -> newest picture
        self.answers: deque[dict] = deque()                # answers of the last TRAIL_MS, oldest first
        self.last_fix: dict[str, dict] = {}                # newest answer with a fix that the steady filter took, per camera
        self.steady: dict[str, SteadyFilter] = {}          # the steady filter of each camera with a real locator
        self.frames: dict[str, Frame] = {}                 # name -> newest picture, also after the locator took it
        self.fusions: dict[str, Fusion] = {}               # the IMU fusion of each camera that sent IMU samples
        self.fused: dict[str, dict] = {}                   # name -> {"points": fused path of TRAIL_MS, "refused": seqs}
        self.listeners: set[queue.Queue] = set()
        self.venue: dict | None = None                     # walls and taped points, known once a locator said hello
        self.seq = 0
        self.stopping = False

    # ---- pictures in --------------------------------------------------------------------------------------------

    def add_camera(self, name: str, state: str = "loading", message: str = "") -> None:
        with self.lock:
            self.cameras[name] = {"state": state, "message": message}

    def submit(self, camera: str, jpeg: bytes, reply: Reply | None = None, age_ms: int = 0,
               gravity: list[float] | None = None) -> None:
        """Give the newest picture of a camera. A picture that still waits for the locator is dropped.
        age_ms: how long before now the camera took the picture (a board on WiFi says it with its snapshot)."""
        with self.lock:
            if camera not in self.cameras:
                raise UnknownCamera(camera)
            old = self.waiting.get(camera)
            if old and old.reply is not None:
                old.reply.set({"camera": camera, "dropped": True})
            self.waiting[camera] = Picture(jpeg, self.clock() - age_ms, reply, gravity)
            self.keep_frame(camera, jpeg, self.waiting[camera].taken)
            self.lock.notify_all()

    def show(self, camera: str, jpeg: bytes, taken: int) -> None:
        """Give a picture to the live feed only, not to the locator: a recorded picture in the playback."""
        with self.lock:
            self.keep_frame(camera, jpeg, taken)

    def frame(self, camera: str) -> Frame | None:
        """The newest picture of a camera. None before its first picture."""
        with self.lock:
            return self.frames.get(camera)

    def move(self, camera: str, samples: list[tuple[int, float, float]]) -> None:
        """Give IMU samples of the board of a camera: (station time, yaw_deg, shake), oldest first. They extend the
        fused path of the camera."""
        with self.lock:
            if camera not in self.cameras:
                raise UnknownCamera(camera)
            points = self.fusions.setdefault(camera, Fusion()).motion(samples)
            if points:
                self.fuse(camera, points[0]["t"], points, None)

    def take(self, camera: str) -> Picture | None:
        """Wait for the next picture of a camera. None when the station stops."""
        with self.lock:
            while camera not in self.waiting and not self.stopping:
                self.lock.wait()
            return None if self.stopping else self.waiting.pop(camera)

    # ---- answers out --------------------------------------------------------------------------------------------

    def record(self, answer: dict, taken: int) -> dict:
        """Keep one answer of a locator and send it to the listeners. `taken` is the time of its picture. While a
        simulator gives the positions of the camera (simulate), the answers of its locator are dropped.
        A fix gets "steady": {x, y, heading_deg}, the filtered position of the camera (steady.py), or "refused": True
        when the steady filter refused it or when it lies off the floor. A refused fix does not move the position of
        the camera, and a fix off the floor does not reach the IMU fusion either. The position of a simulated robot is
        exact: its steady position is its fix."""
        with self.lock:
            simulated = answer["camera"] in self.simulated
            if simulated and answer.get("source") != "sim":
                return answer
            self.seq += 1
            answer.update(type="answer", seq=self.seq, taken=taken, done=self.clock())
            if answer["fix"]:
                self.steady_fix(answer, taken)
            self.answers.append(answer)
            self.trim()
            if "steady" in answer:
                self.last_fix[answer["camera"]] = answer
            self.publish(answer)
            fusion = None if simulated else self.fusions.get(answer["camera"])
            if fusion and answer["fix"] and self.on_floor(answer["x"], answer["y"]):
                correction = fusion.fix(taken, answer["x"], answer["y"], answer.get("heading_deg"))
                if correction:
                    self.fuse(answer["camera"], correction.start, correction.points,
                              answer["seq"] if correction.refused else None)
            return answer

    def set_camera(self, name: str, state: str, message: str) -> None:
        with self.lock:
            self.cameras[name] = {"state": state, "message": message}
            self.publish_states()

    def simulate(self, camera: str, on: bool) -> None:
        """Let a simulator of the station give the positions of a camera (on), or the camera itself again (off).
        While on, the camera shows as ready and the answers of its locator are dropped. Off drops the simulated
        positions, so that the map shows no old simulated position as a real one."""
        with self.lock:
            if on:
                self.simulated.add(camera)
            else:
                self.simulated.discard(camera)
                self.answers = deque(a for a in self.answers if a["camera"] != camera or a.get("source") != "sim")
                if self.last_fix.get(camera, {}).get("source") == "sim":
                    del self.last_fix[camera]
                self.publish(self.snapshot())
            self.publish_states()

    def set_venue(self, venue: dict) -> None:
        with self.lock:
            if self.venue is None:
                self.venue = venue
                self.publish({"type": "venue"})

    def forget(self) -> None:
        """Drop every answer and fused path. The playback calls this before it starts a session again."""
        with self.lock:
            self.answers.clear()
            self.last_fix.clear()
            self.fusions.clear()
            self.steady.clear()
            self.fused.clear()
            self.publish(self.snapshot())

    def drop(self, camera: str) -> None:
        """Drop every answer of one camera, so that its marker leaves the map: a simulated robot that a person removed."""
        with self.lock:
            self.answers = deque(answer for answer in self.answers if answer["camera"] != camera)
            self.last_fix.pop(camera, None)
            self.fusions.pop(camera, None)
            self.steady.pop(camera, None)
            self.fused.pop(camera, None)
            self.publish(self.snapshot())

    def snapshot(self) -> dict:
        """All that a dashboard page needs when it opens: the trail of each camera, its newest fix and its fused path.
        `fused`: name -> {"points": [{t, x, y, heading_deg}], "refused": seqs of the fixes that the fusion refused}."""
        with self.lock:
            self.trim()
            recent = list(self.answers)
            older = [a for a in self.last_fix.values() if a not in recent]
            return {"type": "snapshot", "now": self.clock(), "venue": self.venue is not None,
                    "cameras": self.states(),
                    "frames": {k: {"n": f.n, "taken": f.taken} for k, f in self.frames.items()},
                    "answers": sorted(older, key=lambda a: a["seq"]) + recent,
                    "fused": {name: {"points": list(path["points"]), "refused": list(path["refused"])}
                              for name, path in self.fused.items()}}

    def positions(self) -> dict[str, dict]:
        """The steady position of each camera that has one, with its age. `source` is "sim" for a simulated robot."""
        with self.lock:
            now = self.clock()
            return {name: {**a["steady"], "source": a.get("source", "camera"),
                           "age_s": round((now - a["taken"]) / 1000, 1), "old": now - a["taken"] > OLD_MS}
                    for name, a in self.last_fix.items()}

    def camera_states(self) -> list[dict]:
        with self.lock:
            return [{"name": name, **state} for name, state in self.states().items()]

    def camera_state(self, name: str) -> dict | None:
        """The state of a camera. A camera that a simulator stands in for is ready, also when the station has no
        such camera (playback)."""
        with self.lock:
            state = SIMULATED if name in self.simulated else self.cameras.get(name)
            return dict(state) if state else None

    def answer_age_ms(self, camera: str) -> int | None:
        """Milliseconds since the newest answer for a picture of a camera. None without an answer in the last
        TRAIL_MS."""
        with self.lock:
            now = self.clock()
            done = next((a["done"] for a in reversed(self.answers) if a["camera"] == camera), None)
            return None if done is None or now - done > TRAIL_MS else now - done

    # ---- listeners ----------------------------------------------------------------------------------------------

    def listen(self) -> queue.Queue:
        """A queue that gets the snapshot first, then every later event. None means that the station stops."""
        inbox: queue.Queue = queue.Queue()
        with self.lock:
            inbox.put(self.snapshot())
            self.listeners.add(inbox)
        return inbox

    def unlisten(self, inbox: queue.Queue) -> None:
        with self.lock:
            self.listeners.discard(inbox)

    def stop(self) -> None:
        with self.lock:
            self.stopping = True
            self.lock.notify_all()
            for picture in self.waiting.values():
                if picture.reply is not None:
                    picture.reply.set({"error": "the station stops"})
            self.waiting.clear()
            self.publish(None)

    # ---- inside: call these with self.lock held -----------------------------------------------------------------

    def publish(self, event: dict | None) -> None:
        for inbox in self.listeners:
            inbox.put(event)

    def states(self) -> dict[str, dict]:
        """The state of each camera of the station, as the dashboard shows it: a simulated camera is ready."""
        return {name: dict(SIMULATED if name in self.simulated else state) for name, state in self.cameras.items()}

    def publish_states(self) -> None:
        self.publish({"type": "status", "cameras": self.states()})

    def keep_frame(self, camera: str, jpeg: bytes, taken: int) -> None:
        """Keep the newest picture of a camera and tell the listeners its number. The event has no JPEG: a page
        that shows the feed gets the picture from GET /api/frame."""
        old = self.frames.get(camera)
        frame = Frame(jpeg, taken, old.n + 1 if old else 1)
        self.frames[camera] = frame
        self.publish({"type": "frame", "camera": camera, "n": frame.n, "taken": taken})

    def on_floor(self, x: float, y: float) -> bool:
        """Whether a position lies within the walls of the venue, give or take FLOOR_MARGIN_M. Before the first
        locator sends the venue, every position does."""
        if self.venue is None:
            return True
        x0, y0, x1, y1 = self.venue["bounds"]
        m = FLOOR_MARGIN_M
        return x0 - m <= x <= x1 + m and y0 - m <= y <= y1 + m

    def steady_fix(self, answer: dict, taken: int) -> None:
        """Run a fix through the steady filter of its camera: answer gets "steady" or "refused". A fix off the floor
        is refused before the filter: the locator matched a few features by chance (a camera that sees mostly floor
        gives fixes 30 m outside the walls), and the filter, after 5 s without a taken fix, would start again there."""
        if answer.get("source") == "sim":
            answer["steady"] = {"x": answer["x"], "y": answer["y"], "heading_deg": answer["heading_deg"]}
            return
        if not self.on_floor(answer["x"], answer["y"]):
            answer["refused"] = True
            return
        steady = self.steady.setdefault(answer["camera"], SteadyFilter()).fix(
            taken, answer["x"], answer["y"], answer["heading_deg"], answer["inliers"])
        if steady.refused:
            answer["refused"] = True
        else:
            answer["steady"] = {"x": round(steady.x, 3), "y": round(steady.y, 3), "heading_deg": steady.heading_deg}

    def fuse(self, camera: str, start: int | None, points: list[dict], refused: int | None) -> None:
        """Change the fused path of a camera: from `start` on, it is `points`. `refused`: the seq of a fix that the
        fusion refused. The listeners get the change as a "fused" event."""
        path = self.fused.setdefault(camera, {"points": [], "refused": []})
        if start is not None:
            path["points"] = [p for p in path["points"] if p["t"] < start] + points
        if refused is not None:
            path["refused"].append(refused)
        self.publish({"type": "fused", "camera": camera, "from": start, "points": points, "refused": refused})

    def trim(self) -> None:
        limit = self.clock() - TRAIL_MS
        while self.answers and self.answers[0]["done"] < limit:
            self.answers.popleft()
        first = self.answers[0]["seq"] if self.answers else self.seq + 1
        for path in self.fused.values():
            path["points"] = [p for p in path["points"] if p["t"] >= limit]
            path["refused"] = [seq for seq in path["refused"] if seq >= first]

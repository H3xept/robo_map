"""The positions that the station knows: the newest picture of each camera, and the answers of the last 60 s.

The tracker does no input or output. A camera source gives it pictures (submit), the link to the locator of that
camera takes them (take) and gives the answers back (record), and the dashboard listens (listen, snapshot).
"""
import queue
import threading
import time
from collections import deque

TRAIL_MS = 60_000     # the dashboard draws the answers of this time
OLD_MS = 5_000        # a position older than this is not current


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


class Tracker:
    def __init__(self, clock=now_ms):
        self.clock = clock
        self.lock = threading.Condition()                  # guards everything below
        self.cameras: dict[str, dict] = {}                 # name -> {"state": loading, ready or lost, "message"}
        self.waiting: dict[str, tuple[bytes, int, Reply | None]] = {}   # name -> newest picture, its time, its sender
        self.answers: deque[dict] = deque()                # answers of the last TRAIL_MS, oldest first
        self.last_fix: dict[str, dict] = {}                # newest answer with a fix per camera
        self.listeners: set[queue.Queue] = set()
        self.venue: dict | None = None                     # walls and taped points, known once a locator said hello
        self.seq = 0
        self.stopping = False

    # ---- pictures in --------------------------------------------------------------------------------------------

    def add_camera(self, name: str, state: str = "loading", message: str = "") -> None:
        with self.lock:
            self.cameras[name] = {"state": state, "message": message}

    def submit(self, camera: str, jpeg: bytes, reply: Reply | None = None) -> None:
        """Give the newest picture of a camera. A picture that still waits for the locator is dropped."""
        with self.lock:
            if camera not in self.cameras:
                raise UnknownCamera(camera)
            old = self.waiting.get(camera)
            if old and old[2] is not None:
                old[2].set({"camera": camera, "dropped": True})
            self.waiting[camera] = (jpeg, self.clock(), reply)
            self.lock.notify_all()

    def take(self, camera: str) -> tuple[bytes, int, Reply | None] | None:
        """Wait for the next picture of a camera. None when the station stops."""
        with self.lock:
            while camera not in self.waiting and not self.stopping:
                self.lock.wait()
            return None if self.stopping else self.waiting.pop(camera)

    # ---- answers out --------------------------------------------------------------------------------------------

    def record(self, answer: dict, taken: int) -> dict:
        """Keep one answer of a locator and send it to the listeners. `taken` is the time of its picture."""
        with self.lock:
            self.seq += 1
            answer.update(type="answer", seq=self.seq, taken=taken, done=self.clock())
            self.answers.append(answer)
            self.trim()
            if answer["fix"]:
                self.last_fix[answer["camera"]] = answer
            self.publish(answer)
            return answer

    def set_camera(self, name: str, state: str, message: str) -> None:
        with self.lock:
            self.cameras[name] = {"state": state, "message": message}
            self.publish({"type": "status", "cameras": {k: dict(v) for k, v in self.cameras.items()}})

    def set_venue(self, venue: dict) -> None:
        with self.lock:
            if self.venue is None:
                self.venue = venue
                self.publish({"type": "venue"})

    def forget(self) -> None:
        """Drop every answer. The playback calls this before it starts a session again."""
        with self.lock:
            self.answers.clear()
            self.last_fix.clear()
            self.publish(self.snapshot())

    def snapshot(self) -> dict:
        """All that a dashboard page needs when it opens: the trail of each camera and its newest fix."""
        with self.lock:
            self.trim()
            recent = list(self.answers)
            older = [a for a in self.last_fix.values() if a not in recent]
            return {"type": "snapshot", "now": self.clock(), "venue": self.venue is not None,
                    "cameras": {k: dict(v) for k, v in self.cameras.items()},
                    "answers": sorted(older, key=lambda a: a["seq"]) + recent}

    def positions(self) -> dict[str, dict]:
        """The newest position of each camera that has one, with its age."""
        with self.lock:
            now = self.clock()
            return {name: {"x": a["x"], "y": a["y"], "heading_deg": a["heading_deg"],
                           "age_s": round((now - a["taken"]) / 1000, 1), "old": now - a["taken"] > OLD_MS}
                    for name, a in self.last_fix.items()}

    def camera_states(self) -> list[dict]:
        with self.lock:
            return [{"name": name, **state} for name, state in self.cameras.items()]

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
            for reply in (waiting[2] for waiting in self.waiting.values()):
                if reply is not None:
                    reply.set({"error": "the station stops"})
            self.waiting.clear()
            self.publish(None)

    # ---- inside: call these with self.lock held -----------------------------------------------------------------

    def publish(self, event: dict | None) -> None:
        for inbox in self.listeners:
            inbox.put(event)

    def trim(self) -> None:
        limit = self.clock() - TRAIL_MS
        while self.answers and self.answers[0]["done"] < limit:
            self.answers.popleft()

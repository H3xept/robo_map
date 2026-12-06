"""A session on disk: the venue, every answer of the locators, the IMU samples and, when wanted, every picture.

  <session>/venue.json       walls, taped points, places (what locator.venue_of returns)
  <session>/answers.jsonl    one answer per line, in the order of arrival
  <session>/motion.jsonl     the IMU samples of each snapshot, one line per snapshot in the order of arrival:
                             {"camera", "done": arrival time, "samples": [[time, yaw_deg, shake], ...]}. Only a board
                             with an IMU sends them (X-Motion); a session without them has no such file.
  <session>/<camera>/000001.jpg   the picture of the answer with that seq (only with pictures)

The station plays a session back without the Halo and without a camera: `python3 -m robomap.station --playback <session>`.
A session with pictures also gives each picture to the Feeds tab of the dashboard, at the time of its answer.
"""
import json
import threading
import time
from pathlib import Path

from robomap.station.settings import NAME
from robomap.station.tracker import Tracker


class Recorder:
    def __init__(self, folder: Path, pictures: bool = True):
        self.folder, self.pictures = folder, pictures
        self.lock = threading.Lock()            # the links of several cameras and the inbox add to it
        self.files: dict[str, object] = {}      # opened at the first line: a failed start leaves no folder
        self.count = self.fixes = self.longest = self.samples = 0
        self.since: dict[str, int] = {}         # per camera: time of the last fix, or of the first picture before any fix

    def add(self, answer: dict, jpeg: bytes | None = None) -> None:
        with self.lock:
            if self.pictures and jpeg is not None:
                self.folder.mkdir(parents=True, exist_ok=True)
                picture = self.folder / answer["camera"] / f"{answer['seq']:06d}.jpg"
                picture.parent.mkdir(exist_ok=True)
                picture.write_bytes(jpeg)
            self.write("answers.jsonl", answer)
            self.count += 1
            since = self.since.setdefault(answer["camera"], answer["taken"])
            self.longest = max(self.longest, answer["done"] - since)
            if answer["fix"]:
                self.fixes += 1
                self.since[answer["camera"]] = answer["done"]

    def add_motion(self, camera: str, done: int, samples: list[tuple[int, float, float]]) -> None:
        """Keep the IMU samples of one snapshot, which came at the station time `done`."""
        with self.lock:
            self.write("motion.jsonl", {"camera": camera, "done": done, "samples": samples})
            self.samples += len(samples)

    def close(self, venue: dict | None) -> str:
        for handle in self.files.values():
            handle.close()
        if not self.count:
            return "recorded no picture"
        if venue is not None:
            (self.folder / "venue.json").write_text(json.dumps(venue))
        return (f"recorded {self.count} pictures, {self.fixes} with a fix ({self.fixes / self.count:.0%}); longest "
                f"time without a fix {self.longest / 1000:.0f} s; {self.samples} IMU samples. Session: {self.folder}")

    def write(self, name: str, line: dict) -> None:
        """One JSON line in a file of the session. Call it with the lock held."""
        if name not in self.files:
            self.folder.mkdir(parents=True, exist_ok=True)
            self.files[name] = open(self.folder / name, "w")
        self.files[name].write(json.dumps(line) + "\n")
        self.files[name].flush()


def load(folder: Path) -> tuple[dict, list[dict], list[dict]]:
    """The venue, the answers and the IMU samples (motion.jsonl, empty without it) of a session."""
    def lines(name: str) -> list[dict]:
        return [json.loads(line) for line in (folder / name).read_text().splitlines() if line]

    try:
        venue = json.loads((folder / "venue.json").read_text())
        answers = lines("answers.jsonl")
        motion = lines("motion.jsonl") if (folder / "motion.jsonl").exists() else []
    except (OSError, ValueError) as error:
        raise ValueError(f"{folder} is not a session: {error}") from None
    if not answers:
        raise ValueError(f"{folder} has no answers")
    return venue, answers, motion


def play(tracker: Tracker, answers: list[dict], motion: list[dict], speed: float = 1.0, loop: bool = False,
         sleep=time.sleep, folder: Path | None = None) -> None:
    """Give the answers and the IMU samples of a session to the tracker, in the order and with the time between them
    as recorded, divided by speed. Every recorded time (arrival, picture, IMU sample) moves to the same playback time,
    so the fusion sees the samples and the pictures as they were. With the folder of the session, the picture of each
    answer goes to the live feed, when the session has it."""
    events = sorted([(m["done"], 0, m) for m in motion] + [(a["done"], 1, a) for a in answers],
                    key=lambda event: event[:2])            # at one time, the samples before the answer
    while True:
        first, start = events[0][0], tracker.clock()

        def at(recorded: int) -> int:
            return round(start + (recorded - first) / speed)

        for done, _, item in events:
            wait = at(done) - tracker.clock()
            if wait > 0:
                sleep(wait / 1000)
            if tracker.stopping:
                return
            if "samples" in item:
                tracker.move(item["camera"], [(at(t), yaw, shake) for t, yaw, shake in item["samples"]])
                continue
            fields = {k: v for k, v in item.items() if k not in ("type", "seq", "taken", "done", "steady", "refused")}
            taken = at(item["taken"])
            if folder is not None and (jpeg := picture_of(folder, item)) is not None:
                tracker.show(item["camera"], jpeg, taken)
            tracker.record(fields, taken)
        if not loop:
            return
        sleep(2)
        tracker.forget()


def picture_of(folder: Path, answer: dict) -> bytes | None:
    """The recorded picture of an answer, or None: a session in git keeps no pictures."""
    if not NAME.match(str(answer.get("camera", ""))) or not isinstance(answer.get("seq"), int):
        return None                 # the camera name becomes a folder name: no path from the file
    try:
        return (folder / answer["camera"] / f"{answer['seq']:06d}.jpg").read_bytes()
    except OSError:
        return None

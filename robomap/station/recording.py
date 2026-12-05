"""A session on disk: the venue, every answer of the locators and, when wanted, every picture.

  <session>/venue.json       walls, taped points, places (what locator.venue_of returns)
  <session>/answers.jsonl    one answer per line, in the order of arrival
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
        self.lock = threading.Lock()            # the links of several cameras add answers
        self.handle = None                      # opened at the first answer: a failed start leaves no folder
        self.count = self.fixes = self.longest = 0
        self.since: dict[str, int] = {}         # per camera: time of the last fix, or of the first picture before any fix

    def add(self, answer: dict, jpeg: bytes | None = None) -> None:
        with self.lock:
            if self.handle is None:
                self.folder.mkdir(parents=True)
                self.handle = open(self.folder / "answers.jsonl", "w")
            if self.pictures and jpeg is not None:
                picture = self.folder / answer["camera"] / f"{answer['seq']:06d}.jpg"
                picture.parent.mkdir(exist_ok=True)
                picture.write_bytes(jpeg)
            self.handle.write(json.dumps(answer) + "\n")
            self.handle.flush()
            self.count += 1
            since = self.since.setdefault(answer["camera"], answer["taken"])
            self.longest = max(self.longest, answer["done"] - since)
            if answer["fix"]:
                self.fixes += 1
                self.since[answer["camera"]] = answer["done"]

    def close(self, venue: dict | None) -> str:
        if self.handle is None:
            return "recorded no picture"
        self.handle.close()
        if venue is not None:
            (self.folder / "venue.json").write_text(json.dumps(venue))
        return (f"recorded {self.count} pictures, {self.fixes} with a fix ({self.fixes / self.count:.0%}); longest "
                f"time without a fix {self.longest / 1000:.0f} s. Session: {self.folder}")


def load(folder: Path) -> tuple[dict, list[dict]]:
    """The venue and the answers of a session."""
    try:
        venue = json.loads((folder / "venue.json").read_text())
        answers = [json.loads(line) for line in (folder / "answers.jsonl").read_text().splitlines() if line]
    except (OSError, ValueError) as error:
        raise ValueError(f"{folder} is not a session: {error}") from None
    if not answers:
        raise ValueError(f"{folder} has no answers")
    return venue, answers


def play(tracker: Tracker, answers: list[dict], speed: float = 1.0, loop: bool = False, sleep=time.sleep,
         folder: Path | None = None) -> None:
    """Give the answers of a session to the tracker, with the time between them as recorded (divided by speed).
    Each answer keeps its delay between picture and answer. With the folder of the session, the picture of each
    answer goes to the live feed, when the session has it."""
    while True:
        first, start = answers[0]["done"], tracker.clock()
        for answer in answers:
            wait = start + (answer["done"] - first) / speed - tracker.clock()
            if wait > 0:
                sleep(wait / 1000)
            if tracker.stopping:
                return
            fields = {k: v for k, v in answer.items() if k not in ("type", "seq", "taken", "done")}
            taken = tracker.clock() - (answer["done"] - answer["taken"])
            if folder is not None and (jpeg := picture_of(folder, answer)) is not None:
                tracker.show(answer["camera"], jpeg, taken)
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

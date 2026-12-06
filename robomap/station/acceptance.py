"""Replay of recorded pictures through the whole station, and the two acceptance tests on the result.

  python3 -m robomap.station --replay walk-b/frames/maixcam

Each picture goes to the station the way a push camera sends it (HTTP POST), to the locate service and back. Test 1
compares the live positions with the batch positions of the same pictures (`python -m robomap.mapping.pipeline
locate`). Test 2 measures the time per picture.
"""
import csv
import json
import statistics
import time
import urllib.request
from pathlib import Path

from robomap.station.locator import in_repository
from robomap.station.settings import DATA, Locator
from robomap.station.tracker import Tracker

FIX_RATE = 0.85         # test 1: share of pictures with a live fix
AGREE_RATE = 0.90       # test 1: share of common fixes that differ by less than AGREE_M
AGREE_M = 0.3
SERVICE_S = 2.0         # test 2: median time of the locate service per picture
DELAY_S = 3.0           # test 2: median time from picture to answer
BATCH_MIN_INLIERS = 30


def say(text: str) -> None:
    print(f"[replay] {text}", flush=True)


def pictures_of(folder: str, step: int) -> list[Path]:
    """Every step-th picture of a folder. The folder is a path, or relative to data/."""
    path = Path(folder) if Path(folder).is_dir() else DATA / folder
    pictures = sorted(path.glob("*.jpg"))[::step]
    if not pictures:
        raise FileNotFoundError(f"no .jpg pictures in {path}")
    return pictures


def wait_until_ready(tracker: Tracker, camera: str) -> None:
    while not tracker.stopping:
        state = tracker.cameras[camera]
        if state["state"] == "ready":
            return
        if state["state"] == "lost":
            raise ConnectionError(state["message"])
        time.sleep(0.2)


def replay(tracker: Tracker, camera: str, pictures: list[Path], port: int) -> list[tuple[Path, dict]]:
    """Send the pictures one by one and wait for each answer. Returns picture and answer of each."""
    wait_until_ready(tracker, camera)
    say(f"camera {camera}: {len(pictures)} pictures of {pictures[0].parent}")
    rows = []
    for k, path in enumerate(pictures, 1):
        if tracker.stopping:
            break
        request = urllib.request.Request(f"http://127.0.0.1:{port}/api/picture?camera={camera}&wait=1",
                                         data=path.read_bytes(), headers={"Content-Type": "image/jpeg"})
        try:
            with urllib.request.urlopen(request, timeout=130) as response:
                answer = json.loads(response.read())
        except OSError as error:
            raise ConnectionError(f"the station did not answer picture {path.name}: {error}") from error
        rows.append((path, answer))
        if k % 50 == 0:
            say(f"camera {camera}: {k} of {len(pictures)} pictures, {sum(a['fix'] for _, a in rows)} with a fix")
    return rows


def plan_xy(floor: dict, xyz: list[float]) -> tuple[float, float]:
    """Model coordinates to plan metres (localize.to_floor, first two values)."""
    r, s, o = floor["rotation"], floor["scale"], floor["offset"]
    return tuple(s * sum(r[i][j] * xyz[j] for j in range(3)) + o[i] for i in range(2))


def batch_fixes(locator: Locator, compare: str, floor: dict) -> dict[str, tuple[float, float]]:
    """Picture name -> batch position in plan metres, from the fixes file in the data root of the locator."""
    with open(in_repository(locator.root) / compare, newline="") as handle:
        rows = list(csv.DictReader(handle))
    return {Path(r["name"]).name: plan_xy(floor, [float(r["x"]), float(r["y"]), float(r["z"])])
            for r in rows if r["x"] and int(r["inliers"]) >= BATCH_MIN_INLIERS}


def p90(values: list[float]) -> float:
    return statistics.quantiles(values, n=10, method="inclusive")[-1] if len(values) > 1 else values[0]


def judge(rows: list[tuple[Path, dict]], batch: dict[str, tuple[float, float]]) -> tuple[list[str], list[list]]:
    """The lines of the report, and one table row per picture."""
    table, distances, live_fixes = [], [], 0
    for path, a in rows:
        live_fixes += a["fix"]
        b = batch.get(path.name)
        d = ((a["x"] - b[0]) ** 2 + (a["y"] - b[1]) ** 2) ** 0.5 if a["fix"] and b else None
        if d is not None:
            distances.append(d)
        table.append([path.name, a["fix"], a["inliers"], a["matches"], a["searched"], a["x"], a["y"],
                      a.get("heading_deg"), a["seconds"], (a["done"] - a["taken"]) / 1000, *(b or ("", "")),
                      "" if d is None else round(d, 3)])
    service = [a["seconds"] for _, a in rows]
    delay = [(a["done"] - a["taken"]) / 1000 for _, a in rows]
    gaps = [(b["done"] - a["done"]) / 1000 for (_, a), (_, b) in zip(rows, rows[1:])] or [0.0]
    close = sum(d < AGREE_M for d in distances)
    fix_rate = live_fixes / len(rows)
    agree = close / len(distances) if distances else 0.0
    test1 = fix_rate >= FIX_RATE and agree >= AGREE_RATE
    test2 = statistics.median(service) <= SERVICE_S and statistics.median(delay) <= DELAY_S
    lines = [
        f"Test 1 {'PASS' if test1 else 'FAIL'}: live fix for {live_fixes} of {len(rows)} pictures ({fix_rate:.1%}, "
        f"need {FIX_RATE:.0%}); batch fix for {len(batch)}. Of {len(distances)} pictures with a fix in both, {close} "
        f"({agree:.1%}, need {AGREE_RATE:.0%}) differ by less than {AGREE_M} m. Median difference "
        f"{statistics.median(distances):.3f} m, 90 % {p90(distances):.3f} m, largest {max(distances):.2f} m."
        if distances else "Test 1 FAIL: no picture has a fix both live and in the batch",
        f"Test 2 {'PASS' if test2 else 'FAIL'}: locate time per picture median {statistics.median(service):.2f} s, "
        f"90 % {p90(service):.2f} s (need median <= {SERVICE_S:g} s). Picture-to-answer median "
        f"{statistics.median(delay):.2f} s, 90 % {p90(delay):.2f} s (need median <= {DELAY_S:g} s).",
        f"Time between two answers: median {statistics.median(gaps):.2f} s, 90 % {p90(gaps):.2f} s.",
    ]
    return lines, table


def report(camera: str, rows: list[tuple[Path, dict]], batch: dict[str, tuple[float, float]]) -> None:
    lines, table = judge(rows, batch)
    out = DATA / "out"
    out.mkdir(parents=True, exist_ok=True)
    with open(out / f"replay-{camera}.csv", "w", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(["picture", "fix", "inliers", "matches", "searched", "x", "y", "heading_deg", "seconds", "delay",
                         "batch_x", "batch_y", "distance"])
        writer.writerows(table)
    lines.append(f"Every answer: data/out/replay-{camera}.csv")
    for line in lines:
        say(f"camera {camera}: {line}")
    (out / f"replay-{camera}.txt").write_text("\n".join(lines) + "\n")

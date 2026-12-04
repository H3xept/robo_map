"""How well does WiFi alone find a position? Runs on the Halo inside ~/venue-loc/.venv.

Each walk has a WiFi log (wifi_log.py) and camera positions on the floor plan. The camera position at the time
of a scan is the answer key of that scan. The scans of the reference walks are the WiFi map. A test scan gets
the mean position of the reference scans with the most similar signal strengths.

  python wifi.py --root ~/venue-loc/m1 \
      --ref  loop1,walk-a/wifi-174547.csv,2026-12-04T17:45:46+08:00,model:walk-a/frames/loop1 \
      --test maixcam,walk-b/wifi-222804.csv,2026-12-04T22:28:09+08:00,fixes:out/fixes-walk-b_frames_maixcam.csv

A walk is: name, WiFi log, time of picture 1, source of the camera positions (the map model or a fixes file).
Result: text, out/wifi.json and out/wifi.png.
"""
import argparse
import csv
import json
from datetime import datetime
from pathlib import Path

import numpy as np
import pycolmap

MISSING = -95.0     # signal strength (dBm) of an access point that a scan does not see


def load_walk(spec: str, root: Path, frame: dict, model, fps: float, min_inliers: int) -> dict:
    name, log, start, source = spec.split(",")
    start = datetime.fromisoformat(start).timestamp()
    rotation, scale, offset = np.array(frame["rotation"]), frame["scale"], np.array(frame["offset"])
    kind, _, path = source.partition(":")
    if kind == "model":
        placed = [i for i in model.images.values() if i.has_pose and str(Path(i.name).parent) == path]
        numbers = np.array([int(Path(i.name).stem) for i in placed])
        xyz = np.array([i.projection_center() for i in placed])
    else:
        rows = [r for r in csv.DictReader(open(root / path)) if r["x"] and int(r["inliers"]) >= min_inliers]
        numbers = np.array([int(r["frame"]) for r in rows])
        xyz = np.array([[float(r["x"]), float(r["y"]), float(r["z"])] for r in rows])
    order = np.argsort(numbers)
    times = start + (numbers[order] - 1) / fps
    xy = (scale * (rotation @ xyz[order].T).T + offset)[:, :2]

    scans = {}
    for row in csv.DictReader(open(root / log)):
        scan = scans.setdefault(int(row["scan"]), {"t": float(row["t_epoch"]), "rssi": {}})
        scan["rssi"][row["bssid"]] = float(row["rssi"])
    scans = [s for s in scans.values() if np.abs(times - s["t"]).min() <= 3.0]      # a camera position within 3 s
    t = np.array([s["t"] for s in scans])
    return {"name": name, "t": t, "rssi": [s["rssi"] for s in scans],
            "xy": np.stack([np.interp(t, times, xy[:, 0]), np.interp(t, times, xy[:, 1])], axis=1)}


def table(walk: dict, points: list[str]) -> np.ndarray:
    return np.array([[scan.get(p, MISSING) for p in points] for scan in walk["rssi"]])


def fixed_points(walks: list[dict], min_quality: float, radius: float = 3.0) -> tuple[list[str], dict]:
    """Access points whose signal strength depends on the place and not on the walk.

    A phone hotspot moves with its owner, so the strength at one place differs between two walks.
    For each access point: the strength in one walk, predicted from the scans of the other walks within `radius` m.
    """
    seen = {}
    for walk in walks:
        for scan in walk["rssi"]:
            for p in scan:
                seen[p] = seen.get(p, 0) + 1
    total = sum(len(w["rssi"]) for w in walks)
    candidates = sorted(p for p, n in seen.items() if n >= 0.05 * total)
    tables = [table(w, candidates) for w in walks]
    quality = {}
    for k, p in enumerate(candidates):
        actual, predicted = [], []
        for a, walk in enumerate(walks):
            other_xy = np.concatenate([w["xy"] for b, w in enumerate(walks) if b != a])
            other = np.concatenate([t[:, k] for b, t in enumerate(tables) if b != a])
            for xy, value in zip(walk["xy"], tables[a][:, k]):
                near = np.linalg.norm(other_xy - xy, axis=1) < radius
                if near.sum() >= 3:
                    actual.append(value)
                    predicted.append(other[near].mean())
        actual, predicted = np.array(actual), np.array(predicted)
        spread = actual.std()
        quality[p] = float(1 - np.mean((actual - predicted) ** 2) / spread ** 2) if len(actual) > 20 and spread > 0 else -1.0
    return [p for p in candidates if quality[p] >= min_quality], quality


def estimate(reference: np.ndarray, reference_xy: np.ndarray, query: np.ndarray, k: int) -> np.ndarray:
    result = []
    for row in query:
        distance = np.sqrt(((reference - row) ** 2).mean(axis=1))
        nearest = np.argsort(distance)[:k]
        weight = 1 / (distance[nearest] + 1.0)
        result.append((reference_xy[nearest] * weight[:, None]).sum(axis=0) / weight.sum())
    return np.array(result)


def smooth(xy: np.ndarray, window: int) -> np.ndarray:
    """Mean of this estimate and the `window - 1` estimates before it."""
    return np.array([xy[max(0, k - window + 1):k + 1].mean(axis=0) for k in range(len(xy))])


def score(found: np.ndarray, truth: np.ndarray, stops: np.ndarray) -> dict:
    error = np.linalg.norm(found - truth, axis=1)
    zone = lambda xy: np.linalg.norm(xy[:, None] - stops[None], axis=2).argmin(axis=1)
    return {"median": float(np.median(error)), "p90": float(np.percentile(error, 90)),
            "zone": float((zone(found) == zone(truth)).mean()), "scans": len(error)}


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--root", default="~/venue-loc/m1")
    parser.add_argument("--ref", action="append", required=True, help="reference walk: name,log,time of picture 1,positions")
    parser.add_argument("--test", action="append", default=[], help="test walk, same format")
    parser.add_argument("--fps", type=float, default=2.0)
    parser.add_argument("--min-inliers", type=int, default=30)
    parser.add_argument("-k", type=int, default=5, help="number of similar reference scans")
    parser.add_argument("--window", type=int, default=3, help="scans in the moving mean")
    parser.add_argument("--min-quality", type=float, default=0.0, help="lowest quality of an access point that is used")
    a = parser.parse_args()
    root = Path(a.root).expanduser()
    frame = json.loads((root / "out" / "floor.json").read_text())
    model = pycolmap.Reconstruction(root / "out" / "model")
    refs = [load_walk(s, root, frame, model, a.fps, a.min_inliers) for s in a.ref]
    tests = [load_walk(s, root, frame, model, a.fps, a.min_inliers) for s in a.test]
    stops = np.array([s["xy"] for s in frame["stops"]])

    points, quality = fixed_points(refs, a.min_quality)
    names = {}
    for spec in a.ref:
        for row in csv.DictReader(open(root / spec.split(",")[1])):
            names.setdefault(row["bssid"], row["ssid"])
    print(f"[wifi] {len(points)} of {len(quality)} access points depend on the place (quality 1 = perfect, 0 = useless):")
    for p in sorted(quality, key=lambda p: -quality[p]):
        print(f"   {'USE ' if p in points else 'drop'} {p} {quality[p]:5.2f}  {names.get(p, '')}")
    if len(points) < 2:
        raise SystemExit("[wifi] fewer than 2 usable access points")

    results = []

    def run(name: str, reference: list[dict], walk: dict) -> None:
        ref_table = np.concatenate([table(w, points) for w in reference])
        ref_xy = np.concatenate([w["xy"] for w in reference])
        found = estimate(ref_table, ref_xy, table(walk, points), a.k)
        centre = np.tile(ref_xy.mean(axis=0), (len(found), 1))
        row = {"walk": name, "wifi": score(found, walk["xy"], stops), "smooth": score(smooth(found, a.window), walk["xy"], stops),
               "no_wifi": score(centre, walk["xy"], stops)}
        results.append((row, walk, smooth(found, a.window)))
        print(f"[wifi] {name}: {row['wifi']['scans']} scans. Error of one scan: median {row['wifi']['median']:.1f} m, "
              f"90 % below {row['wifi']['p90']:.1f} m, nearest taped point correct {row['wifi']['zone'] * 100:.0f} %. "
              f"Mean of {a.window} scans: median {row['smooth']['median']:.1f} m, 90 % below {row['smooth']['p90']:.1f} m, "
              f"nearest taped point correct {row['smooth']['zone'] * 100:.0f} %. "
              f"Guess 'centre of the venue' every time: median {row['no_wifi']['median']:.1f} m.")

    for k, walk in enumerate(refs):     # each reference walk against the other reference walks
        if len(refs) > 1:
            run(f"{walk['name']} (against the other reference walks)", refs[:k] + refs[k + 1:], walk)
    for walk in tests:
        run(f"{walk['name']} (test walk)", refs, walk)

    (root / "out" / "wifi.json").write_text(json.dumps(
        {"access_points": {p: {"quality": quality[p], "ssid": names.get(p, ""), "used": p in points} for p in quality},
         "results": [r for r, _, _ in results]}, indent=1))
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    shown = results[-len(tests):] if tests else results[-1:]
    figure, axes = plt.subplots(1, len(shown), figsize=(8 * len(shown), 7), squeeze=False)
    plan = frame.get("plan")
    walls = np.array(json.loads((root / plan["file"]).read_text())["walls"]).reshape(-1, 4) if plan else np.zeros((0, 4))
    for axis, (row, walk, found) in zip(axes[0], shown):
        for x1, y1, x2, y2 in walls[::max(1, len(walls) // 4000)]:
            axis.plot([x1, x2], [y1, y2], color="#94a3b8", linewidth=0.4)
        axis.plot(walk["xy"][:, 0], walk["xy"][:, 1], color="#2563eb", linewidth=2, label="camera position (answer key)")
        for truth, guess in zip(walk["xy"], found):
            axis.plot([truth[0], guess[0]], [truth[1], guess[1]], color="#f97316", linewidth=0.5, alpha=0.6)
        axis.scatter(found[:, 0], found[:, 1], s=14, color="#ea580c", zorder=3, label=f"WiFi position (mean of {a.window} scans)")
        axis.set_title(f"{row['walk']}: median error {row['smooth']['median']:.1f} m")
        axis.set_aspect("equal")
        axis.set_xlabel("metres")
        axis.legend(loc="upper right", fontsize=8)
    figure.tight_layout()
    figure.savefig(root / "out" / "wifi.png", dpi=110)
    print("[wifi] out/wifi.json, out/wifi.png")


if __name__ == "__main__":
    main()

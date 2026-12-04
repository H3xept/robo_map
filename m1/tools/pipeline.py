"""Milestone 1 pipeline. Runs on the Halo inside ~/venue-loc/.venv.

All image names are relative to the data root (the m1 folder), for example
walk-a/frames/loop-120/00012.jpg. One folder of frames is one camera.

  python pipeline.py map    --root ~/venue-loc/m1 --frames walk-a/frames/loop-120
  python pipeline.py floor  --root ~/venue-loc/m1 --fps 2 [--label loop1=0,1,2,3 --stop loop1=303,306 --dist 1,2,8.92 --plan venue-model/plan.json]
  python pipeline.py locate --root ~/venue-loc/m1 --frames walk-b/frames/iphone
  python pipeline.py report --root ~/venue-loc/m1 --fps 2
"""
import argparse
import base64
import csv
import io
import json
import shutil
import time
from pathlib import Path

import numpy as np
import pycolmap

CPU = pycolmap.Device.cpu


# ---------------------------------------------------------------- features

def extract(db: Path, root: Path, names: list[str], max_features: int) -> None:
    reader = pycolmap.ImageReaderOptions()
    reader.camera_model = "SIMPLE_RADIAL"
    options = pycolmap.FeatureExtractionOptions()
    options.max_image_size = 1280
    options.sift.max_num_features = max_features
    pycolmap.extract_features(db, root, image_names=names, camera_mode=pycolmap.CameraMode.PER_FOLDER,
                              reader_options=reader, extraction_options=options, device=CPU)


def match_pairs(db: Path, pairs: list[tuple[str, str]], pair_file: Path) -> None:
    pair_file.write_text("".join(f"{a} {b}\n" for a, b in pairs))
    pairing = pycolmap.ImportedPairingOptions()
    pairing.match_list_path = str(pair_file)
    pycolmap.match_image_pairs(db, pairing_options=pairing, device=CPU)


def frame_names(root: Path, folder: str) -> list[str]:
    names = sorted(str(p.relative_to(root)) for p in (root / folder).glob("*.jpg"))
    if not names:
        raise SystemExit(f"no .jpg frames in {root / folder}")
    return names


# ---------------------------------------------------------------- map

def cmd_map(a) -> None:
    root, out = Path(a.root).expanduser(), Path(a.root).expanduser() / "out"
    out.mkdir(parents=True, exist_ok=True)
    db = out / "map.db"
    if db.exists() and not a.add:
        raise SystemExit(f"{db} exists. Delete {out} to rebuild, or pass --add to add frames.")
    names = frame_names(root, a.frames)
    old = sorted(i.name for i in pycolmap.Database.open(db).read_all_images()) if db.exists() else []

    t = time.time()
    extract(db, root, names, a.max_features)
    print(f"[map] features for {len(names)} frames: {time.time() - t:.0f} s", flush=True)

    t = time.time()
    # neighbours in time, then every `loop_step`-th frame against every other one to close the loop
    pairs = [(names[i], names[j]) for i in range(len(names)) for j in range(i + 1, min(i + 1 + a.overlap, len(names)))]
    sparse = names[::a.loop_step]
    pairs += [(x, y) for i, x in enumerate(sparse) for y in sparse[i + 1:]]
    pairs += [(x, y) for x in sparse for y in old[::a.loop_step]]   # --add: tie the new frames to the old map
    pairs = sorted(set(pairs))
    match_pairs(db, pairs, out / "pairs-map.txt")
    print(f"[map] matched {len(pairs)} pairs: {time.time() - t:.0f} s", flush=True)

    t = time.time()
    options = pycolmap.IncrementalPipelineOptions()
    options.num_threads = 32
    options.min_model_size = a.min_model
    sparse_dir = out / "sparse"
    shutil.rmtree(sparse_dir, ignore_errors=True)
    sparse_dir.mkdir()
    models = pycolmap.incremental_mapping(db, root, sparse_dir, options=options)
    if not models:
        raise SystemExit("[map] FAILED: COLMAP built no model")
    pieces = sorted(models.values(), key=lambda m: -m.num_reg_images())
    print(f"[map] mapping: {time.time() - t:.0f} s, pieces: {[m.num_reg_images() for m in pieces]} frames", flush=True)

    t = time.time()
    best = merge_pieces(pieces, db, root, out, options)
    model_dir = out / "model"
    shutil.rmtree(model_dir, ignore_errors=True)
    model_dir.mkdir()
    best.write(model_dir)
    print(f"[map] joined the pieces: {time.time() - t:.0f} s", flush=True)
    print(f"[map] {best.num_reg_images()} of {len(names) + len(old)} frames placed, "
          f"{best.num_points3D()} points, mean error {best.compute_mean_reprojection_error():.2f} px")


def merge_pieces(pieces: list, db: Path, root: Path, out: Path, options) -> pycolmap.Reconstruction:
    """One model from the pieces of an incremental map. pieces[0] is the largest piece.

    A camera that turns on the spot gives no depth, so the mapper cannot continue and starts a new piece.
    Neighbour pieces share some frames. Those frames give the scale, rotation and shift between two pieces.
    """
    placed = [{i.image_id for i in m.images.values() if i.has_pose} for m in pieces]
    merged, left = [0], list(range(1, len(pieces)))
    grew = True
    while grew:
        grew = False
        for k in left:
            for target in merged:
                if len(placed[k] & placed[target]) < 2:
                    continue
                sim = pycolmap.align_reconstructions_via_reprojections(pieces[k], pieces[target], 0.3, 8.0)
                if sim is not None:
                    pieces[k].transform(sim)       # pieces[target] is already in the frame of pieces[0]
                    grew = True
                    break
            if grew:
                merged.append(k)
                left.remove(k)
                break
    print(f"[map] pieces joined: {[len(placed[k]) for k in merged]} frames, not joined: {[len(placed[k]) for k in left]}", flush=True)
    if len(merged) == 1:
        return pieces[0]

    poses, cameras = {}, {}
    for k in merged:
        for i in placed[k]:
            poses.setdefault(i, pieces[k].image(i).cam_from_world())
            camera_id = pieces[k].image(i).camera_id
            cameras.setdefault(camera_id, pieces[k].camera(camera_id).params)
    # a new model with every frame of the database, and a pose for the frames of the joined pieces
    database = pycolmap.Database.open(db)
    model = pycolmap.Reconstruction()
    for camera in database.read_all_cameras():
        model.add_camera(camera)
    for rig in database.read_all_rigs():
        model.add_rig(rig)
    for frame in database.read_all_frames():
        model.add_frame(frame)
    images = database.read_all_images()
    for image in images:
        model.add_image(image)
    database.close()
    for camera_id, params in cameras.items():
        model.camera(camera_id).params = params
    for image in images:
        if image.image_id in poses:
            model.frame(image.frame_id).rig_from_world = poses[image.image_id]
            model.register_frame(image.frame_id)

    work = out / "merge"
    shutil.rmtree(work, ignore_errors=True)
    for name in ("points", "joined", "final"):
        (work / name).mkdir(parents=True)
    model = pycolmap.triangulate_points(model, db, root, work / "points", clear_points=True, options=options)
    pycolmap.bundle_adjustment(model, pycolmap.BundleAdjustmentOptions())
    pycolmap.ObservationManager(model).filter_all_points3D(4.0, 1.5)
    model.write(work / "joined")
    # the joined model has points on both sides of each break, so the mapper can now place frames inside a break
    options.multiple_models = False
    final = pycolmap.incremental_mapping(db, root, work / "final", options=options, input_path=work / "joined")
    return next(iter(final.values())) if final else model


# ---------------------------------------------------------------- floor frame

def load_model(root: Path) -> pycolmap.Reconstruction:
    return pycolmap.Reconstruction(root / "out" / "model")


def camera_track(model, folder: str | None = None):
    """Names, camera centres and 'down' directions of the placed frames, in time order."""
    images = sorted((i for i in model.images.values() if i.has_pose and (folder is None or i.name.startswith(folder))),
                    key=lambda i: i.name)
    centres = np.array([i.projection_center() for i in images])
    down = np.array([i.cam_from_world().rotation.matrix().T @ np.array([0.0, 1.0, 0.0]) for i in images])
    return [i.name for i in images], centres, down


def up_rotation(centres: np.ndarray, down: np.ndarray) -> np.ndarray:
    """Rotation that turns the model so that z points up and the floor is flat."""
    up = -down.mean(axis=0)
    up /= np.linalg.norm(up)
    # the camera stays at one height, so the camera centres lie in a plane parallel to the floor
    _, _, vt = np.linalg.svd(centres - centres.mean(axis=0))
    normal = vt[2] * np.sign(vt[2] @ up)
    if normal @ up > 0.9:
        up = normal
    x = np.cross([0.0, 0.0, 1.0], up)
    x = x / np.linalg.norm(x) if np.linalg.norm(x) > 1e-6 else np.array([1.0, 0.0, 0.0])
    y = np.cross(up, x)
    return np.stack([x, y, up])


def walking_step(xy: np.ndarray, frame_index: np.ndarray) -> float:
    """Typical distance between two neighbour frames while the camera walks."""
    step = np.linalg.norm(np.diff(xy, axis=0), axis=1) / np.maximum(np.diff(frame_index), 1)
    return float(np.median(step[step > np.percentile(step, 50)]))


def without_strays(xy: np.ndarray, frame_index: np.ndarray) -> np.ndarray:
    """Mask that drops each single frame that the map placed far from both of its neighbours."""
    keep = np.ones(len(xy), dtype=bool)
    if len(xy) >= 3:
        limit = 8 * walking_step(xy, frame_index)
        step = np.linalg.norm(np.diff(xy, axis=0), axis=1)
        across = np.linalg.norm(xy[2:] - xy[:-2], axis=1)
        keep[1:-1] = ~((step[:-1] > limit) & (step[1:] > limit) & (across < limit))
    return keep


def find_jumps(xy: np.ndarray, frame_index: np.ndarray, fps: float) -> list[dict]:
    """Places where the camera moves much faster than the walk: one section of the map is at a wrong place."""
    walking = walking_step(xy, frame_index)
    frames = np.diff(frame_index)
    step = np.linalg.norm(np.diff(xy, axis=0), axis=1)
    return [{"t0": frame_index[k] / fps, "t1": frame_index[k + 1] / fps, "moved": float(step[k]),
             "walk": float(walking * frames[k])} for k in np.where(step > walking * (3 * frames + 5))[0]]


def flat_track(model, rot: np.ndarray, folder: str):
    """Frame numbers and floor positions (map units) of one folder, without stray frames."""
    names, centres, _ = camera_track(model, folder + "/")
    numbers = np.array([frame_number(n) for n in names])
    xy = (rot @ centres.T).T[:, :2]
    keep = without_strays(xy, numbers)
    return numbers[keep], xy[keep]


def find_stops(xy: np.ndarray, frame_index: np.ndarray, fps: float, min_seconds: float, max_gap: float = 1.5) -> list[dict]:
    """Runs of frames where the camera stands still. xy can have any unit."""
    if len(xy) < 3:
        return []
    frames = np.diff(frame_index)
    step = np.linalg.norm(np.diff(xy, axis=0), axis=1) / np.maximum(frames, 1)
    walking = walking_step(xy, frame_index)
    # a stretch of missing frames ends a stop: the camera position there is unknown. One missing frame does not end it.
    max_gap = max(max_gap, 2.5 * np.median(frames) / fps)
    still = np.concatenate([[False], (step < 0.3 * walking) & (frames / fps <= max_gap)])
    stops, start = [], None
    for k in range(len(still) + 1):
        on = k < len(still) and still[k]
        if on and start is None:
            start = k - 1
        elif not on and start is not None:
            first, last = frame_index[start], frame_index[k - 1]
            if (last - first) / fps >= min_seconds:
                stops.append({"t0": first / fps, "t1": last / fps, "xy": np.median(xy[start:k], axis=0).tolist()})
            start = None
    return stops


def frame_number(name: str) -> int:
    return int(Path(name).stem)


def turn2(angle: float) -> np.ndarray:
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, -s], [s, c]])


def largest_piece(root: Path, model) -> set | None:
    """Image ids of the largest rigid piece of a stitched map (stitch.py). That piece has the most reliable shape."""
    path = root / "out" / "sections.json"
    if not path.exists():
        return None
    sections = json.loads(path.read_text())
    size = {}
    for s in sections:
        size[s["piece"]] = size.get(s["piece"], 0) + s["last"] - s["first"]
    best = max(size, key=size.get)
    spans = [(s["folder"], s["first"], s["last"]) for s in sections if s["piece"] == best]
    return {i.image_id for i in model.images.values()
            if any(str(Path(i.name).parent) == folder and first <= frame_number(i.name) <= last for folder, first, last in spans)}


def wall_cloud(model, rot: np.ndarray, centres: np.ndarray, images: set | None = None) -> np.ndarray:
    """Floor positions (map units) of the map points near camera height: mostly walls. `images` keeps the points of those frames."""
    xyz = []
    for p in model.points3D.values():
        if p.track.length() < 3:
            continue
        if images is not None:
            ids = [e.image_id for e in p.track.elements]
            if 2 * sum(i in images for i in ids) <= len(ids):
                continue
        xyz.append(p.xyz)
    cloud = (rot @ np.array(xyz).T).T
    height = np.median((rot @ centres.T).T[:, 2])
    band = 1.5 * np.percentile(np.abs(cloud[:, 2] - height), 60)
    return cloud[np.abs(cloud[:, 2] - height) < band][:, :2]


def wall_points(walls: np.ndarray, spacing: float = 0.05) -> np.ndarray:
    """Points along the wall lines of the plan (rows of x1, y1, x2, y2 in metres), one each `spacing`."""
    count = np.ceil(np.linalg.norm(walls[:, 2:] - walls[:, :2], axis=1) / spacing).astype(int) + 1
    index = np.repeat(np.arange(len(walls)), count)
    part = np.concatenate([np.linspace(0.0, 1.0, n) for n in count])[:, None]
    return walls[index, :2] + part * (walls[index, 2:] - walls[index, :2])


def fit_plan(cloud: np.ndarray, track: np.ndarray, walls: np.ndarray) -> dict:
    """Turn, size and shift that put the map on the floor plan: metres = scale * turn(units) + shift.

    Two facts decide the fit: the map points lie on walls of the plan, and the walk does not pass through a wall.
    Coarse search: every turn and every size; the best shift comes from a correlation of two pictures (0.5 m cells).
    Fine fit: the best candidates move until the score is highest."""
    from scipy.ndimage import distance_transform_edt, gaussian_filter, maximum_filter
    from scipy.optimize import minimize

    rng = np.random.default_rng(0)
    cloud = cloud[rng.choice(len(cloud), min(len(cloud), 20000), replace=False)]
    centre = np.median(cloud, axis=0)
    cloud, track = cloud - centre, track - centre
    radius = np.percentile(np.linalg.norm(cloud, axis=1), 99)
    xy = wall_points(walls)
    origin = xy.min(axis=0) - 5.0
    size = xy.max(axis=0) + 5.0 - origin
    longest = size.max() - 10.0

    def picture(points, cell, shape):
        grid = np.zeros(shape)
        ij = np.floor(points / cell).astype(int)
        ok = (ij >= 0).all(axis=1) & (ij[:, 0] < shape[1]) & (ij[:, 1] < shape[0])
        grid[ij[ok, 1], ij[ok, 0]] = 1.0
        return grid, ij, ok

    # coarse search
    cell = 0.5
    turns = np.radians(np.arange(0, 360, 2))
    scales = np.exp(np.arange(np.log(0.3 * longest / (2 * radius)), np.log(1.3 * longest / (2 * radius)), 0.03))
    reach = scales[-1] * radius
    n = int(2 ** np.ceil(np.log2((size.max() + 2 * reach) / cell)))
    near_wall = gaussian_filter(picture(xy - origin, cell, (n, n))[0], 1.5)
    near_wall -= near_wall[:int(size[1] / cell), :int(size[0] / cell)].mean()      # a random place scores 0
    plan_f = np.fft.rfft2(near_wall)
    score, shifts = np.zeros((len(turns), len(scales))), np.zeros((len(turns), len(scales), 2))
    for i, turn in enumerate(turns):
        turned = cloud @ turn2(turn).T
        for j, scale in enumerate(scales):
            grid = picture(scale * turned + reach, cell, (n, n))[0]
            match = np.fft.irfft2(plan_f * np.conj(np.fft.rfft2(grid)), s=(n, n))
            dy, dx = np.unravel_index(np.argmax(match), match.shape)
            score[i, j] = match[dy, dx]
            shifts[i, j] = origin + reach + np.array([dx - n if dx > n // 2 else dx, dy - n if dy > n // 2 else dy]) * cell
    # candidates: the 40 highest peaks of the score over turn and size
    peaks = np.argwhere(score == maximum_filter(score, size=5, mode=("wrap", "nearest")))
    peaks = sorted(peaks, key=lambda p: -score[p[0], p[1]])[:40]

    # fine fit
    fine = 0.05
    shape = (int(np.ceil(size[1] / fine)), int(np.ceil(size[0] / fine)))
    distance = fine * distance_transform_edt(1.0 - picture(xy - origin, fine, shape)[0])

    def to_wall(points, values):
        turn, log_scale, x, y = values
        _, ij, ok = picture(np.exp(log_scale) * (points @ turn2(turn).T) + (x, y) - origin, fine, shape)
        d = np.full(len(points), 9.0)
        d[ok] = distance[ij[ok, 1], ij[ok, 0]]
        return d

    def through_walls(values):
        return float((to_wall(track, values) < 0.15).mean())

    fits = []
    for i, j in peaks:
        values = np.array([turns[i], np.log(scales[j]), *shifts[i, j]])
        for sigma in (1.0, 0.5, 0.2):
            simplex = np.vstack([values, values + np.diag([0.02, 0.02, 0.5, 0.5]) * sigma / 0.5])
            values = minimize(lambda v: 2 * through_walls(v) - np.exp(-to_wall(cloud, v) ** 2 / (2 * sigma ** 2)).mean(), values,
                              method="Nelder-Mead", options={"initial_simplex": simplex, "xatol": 1e-4, "fatol": 1e-6}).x
        on_walls = float((to_wall(cloud, values) < 0.3).mean())
        fits.append((on_walls - 2 * through_walls(values), on_walls, values))
    fits.sort(key=lambda f: -f[0])
    best_score, on_walls, best = fits[0]
    # the best other answer: a score near the best score means that the plan fits at two places and the result is not sure
    other = [f[0] for f in fits[1:] if abs((f[2][0] - best[0] + np.pi) % (2 * np.pi) - np.pi) > 0.09 or abs(f[2][1] - best[1]) > 0.05
             or np.linalg.norm(f[2][2:] - best[2:]) > 1.5]
    scale = float(np.exp(best[1]))
    shift = best[2:] - scale * turn2(best[0]) @ centre
    return {"turn": float(best[0]), "scale": scale, "shift": shift.tolist(), "on_walls": on_walls,
            "through_walls": through_walls(best), "score": best_score, "next_best": max(other, default=0.0)}


def cmd_floor(a) -> None:
    root = Path(a.root).expanduser()
    model = load_model(root)
    names, centres, down = camera_track(model)
    rot = up_rotation(centres, down)
    plan = None
    if a.plan:
        walls = np.array(json.loads((root / a.plan).read_text())["walls"]).reshape(-1, 4)
        piece = largest_piece(root, model)
        track = np.array([i.projection_center() for i in model.images.values() if i.has_pose and (piece is None or i.image_id in piece)])
        plan = fit_plan(wall_cloud(model, rot, centres, piece), (rot @ track.T).T[:, :2], walls)
        plan["file"] = a.plan
        turn = np.eye(3)
        turn[:2, :2] = turn2(plan["turn"])
        rot = turn @ rot
    folders = sorted({str(Path(n).parent) for n in names})
    labels = dict(v.split("=") for v in a.label or [])
    walks, jumps, seen = {}, {}, {}
    for folder in folders:
        key = Path(folder).name
        numbers, xy = flat_track(model, rot, folder)
        stops = find_stops(xy, numbers, a.fps, a.min_stop)
        for spec in a.stop or []:      # a stop that is too short for the detector
            name, _, values = spec.partition("=")
            if name != key:
                continue
            t0, t1 = (float(v) for v in values.split(","))
            inside = (numbers / a.fps >= t0) & (numbers / a.fps <= t1)
            if not inside.any():
                raise SystemExit(f"--stop {spec}: the map has no frame of {key} in that time")
            stops.append({"t0": t0, "t1": t1, "xy": np.median(xy[inside], axis=0).tolist()})
        stops.sort(key=lambda s: s["t0"])
        if key in labels:
            points = [int(v) for v in labels[key].split(",")]
        else:       # no labels at all: the stops of the first folder are the points, in time order
            points = list(range(1, len(stops) + 1)) if not labels and folder == folders[0] else [0] * len(stops)
        if len(points) != len(stops):
            times = ", ".join(f"{s['t0']:.1f}-{s['t1']:.1f}" for s in stops)
            raise SystemExit(f"--label {key}: {len(points)} numbers for {len(stops)} stops (seconds: {times})")
        for s, point in zip(stops, points):
            s["point"] = point
            if point:
                seen.setdefault(point, []).append(s["xy"])
        walks[key], jumps[key] = stops, find_jumps(xy, numbers, a.fps)

    # one taped point = the mean of its stops in all loops
    mean = {p: np.mean(v, axis=0) for p, v in seen.items()}
    scale, offset, checks = 1.0, np.zeros(2), []
    for spec in a.dist or []:
        i, j, metres = spec.split(",")
        i, j, metres = int(i), int(j), float(metres)
        if i not in mean or j not in mean:
            raise SystemExit(f"--dist {spec}: no stop has that point number")
        checks.append({"from": i, "to": j, "metres": metres, "scale": metres / np.linalg.norm(mean[i] - mean[j])})
    if plan:        # the plan gives the metres; the measured distances stay as a check
        scale, offset = plan["scale"], np.array(plan["shift"])
    elif checks:
        scale = float(np.mean([c["scale"] for c in checks]))
    metric = bool(plan or checks)
    points = [{"point": p, "xy": (scale * mean[p] + offset).tolist(), "seen": len(seen[p]),
               "spread": float(scale * max(np.linalg.norm(np.subtract(v, mean[p])) for v in seen[p]))}
              for p in sorted(mean)]
    for stops in walks.values():
        for s in stops:
            s["xy"] = (scale * np.array(s["xy"]) + offset).tolist()
    frame = {"rotation": rot.tolist(), "scale": scale, "offset": [*offset.tolist(), 0.0], "metric": metric, "plan": plan,
             "scale_checks": checks, "folders": folders, "fps": a.fps, "stops": points, "walks": walks}
    (root / "out" / "floor.json").write_text(json.dumps(frame, indent=1))

    unit = "m" if metric else "units"
    for key, stops in walks.items():
        print(f"[floor] {len(stops)} stops in {key}:")
        for n, s in enumerate(stops, 1):
            what = f"point {s['point']}"
            if not s["point"] and points:
                near = min(points, key=lambda p: np.linalg.norm(np.subtract(p["xy"], s["xy"])))
                what = f"no point (nearest: point {near['point']} at {np.linalg.norm(np.subtract(near['xy'], s['xy'])):.2f} {unit})"
            print(f"   stop {n:2d}  {s['t0']:6.1f} s to {s['t1']:6.1f} s  at ({s['xy'][0]:7.2f}, {s['xy'][1]:7.2f})  {what}")
        for j in jumps[key]:
            print(f"   JUMP {j['t0']:6.1f} s to {j['t1']:6.1f} s: the camera moves {scale * j['moved']:.2f} {unit}, "
                  f"a walk covers {scale * j['walk']:.2f} {unit}")
    print(f"[floor] {len(points)} taped points:")
    for p in points:
        print(f"   point {p['point']:2d} at ({p['xy'][0]:7.2f}, {p['xy'][1]:7.2f})  seen {p['seen']} times, "
              f"largest distance from the mean {p['spread']:.2f} {unit}")
    if plan:
        print(f"[floor] plan fit: {plan['scale']:.3f} m per unit. {plan['on_walls'] * 100:.0f} % of the map points lie within 0.3 m of a "
              f"plan wall, {plan['through_walls'] * 100:.0f} % of the walk touches a wall. Score {plan['score']:.2f}, "
              f"best other answer {plan['next_best']:.2f}")
        for c in checks:
            on_map = c["metres"] * scale / c["scale"]
            print(f"   distance point {c['from']} to point {c['to']}: tape {c['metres']:.2f} m, map {on_map:.2f} m "
                  f"({(on_map / c['metres'] - 1) * 100:+.0f} %)")
    elif checks:
        spread = max(c["scale"] for c in checks) / min(c["scale"] for c in checks) - 1
        print(f"[floor] scale {scale:.4f} m per unit from {len(checks)} distances, disagreement {spread * 100:.1f} %")
    else:
        print("[floor] no --dist and no --plan given: the map has no metres yet")
    render(root, frame, model)


def to_floor(frame: dict, xyz: np.ndarray) -> np.ndarray:
    return frame["scale"] * (np.array(frame["rotation"]) @ np.atleast_2d(xyz).T).T + np.array(frame["offset"])


# ---------------------------------------------------------------- locate
# cmd_locate and the live service (live_service.py) share these helpers, so both find the same position.

FOCAL_MIN_MATCHES = 30      # a picture with fewer 2D-3D matches gives no focal length estimate
FOCAL_MIN_INLIERS = 50      # a focal length estimate counts from this many inliers
FOCAL_MIN_ESTIMATES = 5     # with fewer estimates the camera keeps its start value
POSE_MIN_MATCHES = 12       # fewer 2D-3D matches: no pose


def map_frames(model, map_step: int) -> list:
    """The map frames that a picture is matched against: every map_step-th placed frame, in name order."""
    return sorted((i for i in model.images.values() if i.has_pose), key=lambda i: i.name)[::map_step]


def map_point_ids(frames: list) -> dict:
    """Map point id of each keypoint of each map frame; -1 where the keypoint has no map point."""
    return {m.image_id: np.array([p.point3D_id if p.has_point3D() else -1 for p in m.points2D], dtype=np.int64)
            for m in frames}


def correspondences(database, model, query_id: int, frames: list, point_ids: dict):
    """2D-3D pairs of one picture: its verified matches to the map frames, where the map keypoint has a map point."""
    keypoints = database.read_keypoints(query_id)[:, :2]
    seen, p2d, p3d = set(), [], []
    for m in frames:
        if not database.exists_two_view_geometry(query_id, m.image_id):
            continue
        inliers = database.read_two_view_geometry(query_id, m.image_id).inlier_matches
        for qi, mi in inliers:
            pid = point_ids[m.image_id][mi]
            if pid >= 0 and (qi, pid) not in seen:
                seen.add((qi, pid))
                p2d.append(keypoints[qi])
                p3d.append(model.points3D[pid].xyz)
    return np.array(p2d, dtype=np.float64).reshape(-1, 2), np.array(p3d, dtype=np.float64).reshape(-1, 3)


def solve(p2d: np.ndarray, p3d: np.ndarray, camera, free_focal: bool):
    """Pose of one picture. With free_focal, the focal length of `camera` is estimated too (camera changes)."""
    estimate, refine = pycolmap.AbsolutePoseEstimationOptions(), pycolmap.AbsolutePoseRefinementOptions()
    estimate.estimate_focal_length = free_focal
    estimate.ransac.max_error = 8.0
    refine.refine_focal_length = free_focal
    refine.refine_extra_params = False
    return pycolmap.estimate_and_refine_absolute_pose(p2d, p3d, camera, estimate, refine)


def cmd_locate(a) -> None:
    root = Path(a.root).expanduser()
    out = root / "out"
    model = load_model(root)
    names = frame_names(root, a.frames)[::a.step]
    tag = a.frames.strip("/").replace("/", "_")
    db = out / f"locate-{tag}.db"
    shutil.copy(out / "map.db", db)

    t = time.time()
    extract(db, root, names, a.max_features)
    placed = map_frames(model, a.map_step)
    match_pairs(db, [(q, m.name) for q in names for m in placed], out / f"pairs-{tag}.txt")
    print(f"[locate] {len(names)} frames against {len(placed)} map frames: {time.time() - t:.0f} s", flush=True)

    database = pycolmap.Database.open(db)
    ids = {i.name: i for i in database.read_all_images()}
    point_ids = map_point_ids(placed)
    matches = {n: correspondences(database, model, ids[n].image_id, placed, point_ids) for n in names}
    camera = database.read_camera(ids[names[0]].camera_id)
    # pass 1: the lens is unknown. Each frame estimates its own focal length.
    focals = []
    for n in names:
        p2d, p3d = matches[n]
        if len(p2d) < FOCAL_MIN_MATCHES:
            continue
        trial = pycolmap.Camera(camera.todict())
        result = solve(p2d, p3d, trial, free_focal=True)
        if result and result["num_inliers"] >= FOCAL_MIN_INLIERS:
            focals.append(trial.focal_length)
    prior = camera.focal_length
    if len(focals) >= FOCAL_MIN_ESTIMATES:
        params = camera.params.copy()
        params[0] = float(np.median(focals))
        camera.params = params
    print(f"[locate] focal length: start value {prior:.0f} px, estimated {camera.focal_length:.0f} px "
          f"from {len(focals)} frames ({camera.width} x {camera.height})")

    # pass 2: one focal length for the camera, one independent fix per frame
    rows = []
    for n in names:
        p2d, p3d = matches[n]
        result = solve(p2d, p3d, pycolmap.Camera(camera.todict()), free_focal=False) if len(p2d) >= POSE_MIN_MATCHES else None
        if result:
            x, y, z = result["cam_from_world"].inverse().translation
            rows.append([n, frame_number(n), len(p2d), result["num_inliers"], f"{x:.5f}", f"{y:.5f}", f"{z:.5f}"])
        else:
            rows.append([n, frame_number(n), len(p2d), 0, "", "", ""])
    with open(out / f"fixes-{tag}.csv", "w", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(["name", "frame", "matches", "inliers", "x", "y", "z"])
        writer.writerows(rows)
    good = sum(1 for r in rows if r[3] >= a.min_inliers)
    print(f"[locate] {good} of {len(rows)} frames have a fix with at least {a.min_inliers} inliers -> out/fixes-{tag}.csv")


# ---------------------------------------------------------------- picture and report

def read_fixes(path: Path, frame: dict, min_inliers: int):
    rows = [r for r in csv.DictReader(open(path))]
    ok = [r for r in rows if r["x"] and int(r["inliers"]) >= min_inliers]
    xyz = np.array([[float(r["x"]), float(r["y"]), float(r["z"])] for r in ok]).reshape(-1, 3)
    return rows, np.array([int(r["frame"]) for r in ok]), to_floor(frame, xyz)[:, :2] if len(ok) else np.zeros((0, 2))


def render(root: Path, frame: dict, model, fixes: dict | None = None, results: list | None = None) -> bytes:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    points = np.array([p.xyz for p in model.points3D.values() if p.track.length() >= 3])
    cloud = to_floor(frame, points)
    tracks = []
    for folder in frame["folders"]:
        names, centres, _ = camera_track(model, folder + "/")
        numbers = np.array([frame_number(n) for n in names])
        track = to_floor(frame, centres)
        keep = without_strays(track[:, :2], numbers)
        tracks.append((Path(folder).name, numbers[keep], track[keep]))
    # keep points near camera height: the floor and the ceiling hide the walls in a picture from above
    height = np.median(np.concatenate([track[:, 2] for _, _, track in tracks]))
    band = 1.5 * np.percentile(np.abs(cloud[:, 2] - height), 60)
    cloud = cloud[np.abs(cloud[:, 2] - height) < band]
    lo, hi = np.percentile(cloud[:, :2], 1, axis=0), np.percentile(cloud[:, :2], 99, axis=0)

    fig, ax = plt.subplots(figsize=(11, 11), dpi=110)
    if frame["plan"]:
        from matplotlib.collections import LineCollection
        walls = np.array(json.loads((root / frame["plan"]["file"]).read_text())["walls"]).reshape(-1, 2, 2)
        ax.add_collection(LineCollection(walls, colors="#1f2937", linewidths=0.7, label="floor plan"))
        lo, hi = np.minimum(lo, walls.min(axis=(0, 1))), np.maximum(hi, walls.max(axis=(0, 1)))
    pad = 0.08 * (hi - lo).max()
    ax.scatter(cloud[:, 0], cloud[:, 1], s=0.6, c="#8a8f98", alpha=0.5, linewidths=0)
    for n, (name, numbers, path) in enumerate(tracks):
        colour = ["#3b82f6", "#10b981", "#8b5cf6", "#ec4899"][n % 4]
        for k, part in enumerate(np.split(np.arange(len(path)), np.where(np.diff(numbers) > 3)[0] + 1)):   # no line across missing frames
            ax.plot(path[part, 0], path[part, 1], c=colour, lw=1.4, label=None if k else f"walk A: {name}")
    for name, xy in (fixes or {}).items():
        ax.scatter(xy[:, 0], xy[:, 1], s=14, marker="x", linewidths=1.0, label=f"walk B fixes: {name}")
    for s in frame["stops"]:
        ax.scatter(*s["xy"], s=130, c="#f59e0b", edgecolors="black", zorder=5)
        ax.annotate(str(s["point"]), s["xy"], xytext=(7, 7), textcoords="offset points", fontsize=13, weight="bold")
    for r in results or []:
        if r["xy"] is not None:
            ax.plot([r["truth"][0], r["xy"][0]], [r["truth"][1], r["xy"][1]], c="#ef4444", lw=1.5, zorder=4)
    ax.set_xlim(lo[0] - pad, hi[0] + pad)
    ax.set_ylim(lo[1] - pad, hi[1] + pad)
    ax.set_aspect("equal")
    ax.set_xlabel("metres" if frame["metric"] else "map units (no metres yet)")
    ax.grid(alpha=0.25)
    ax.legend(loc="upper right", fontsize=9)
    ax.set_title("Venue from above")
    buffer = io.BytesIO()
    fig.savefig(buffer, format="png", bbox_inches="tight")
    plt.close(fig)
    (root / "out" / "map.png").write_bytes(buffer.getvalue())
    print(f"[picture] out/map.png ({len(cloud)} points)")
    return buffer.getvalue()


def cmd_report(a) -> None:
    root = Path(a.root).expanduser()
    out = root / "out"
    frame = json.loads((out / "floor.json").read_text())
    model = load_model(root)
    fixes, sections = {}, []
    for path in sorted(out.glob("fixes-*.csv")):
        name = path.stem.removeprefix("fixes-")
        rows, numbers, xy = read_fixes(path, frame, a.min_inliers)
        fixes[name] = xy
        stops = find_stops(xy, numbers, a.fps, a.min_stop)
        # a stop of walk B belongs to the taped point of the same order. In --order, 0 = a stop at no taped point
        # and a negative number = a taped point of the route where the walk has no stop (it counts as a miss).
        truths = {s["point"]: s["xy"] for s in frame["stops"]}
        order = [int(v) for v in a.order.split(",")] if a.order else sorted(truths)
        results, labels = [], []
        for point in order:
            if point < 0:
                results.append({"point": -point, "truth": truths[-point], "xy": None, "error": None})
                continue
            found = stops[len(labels)]["xy"] if len(labels) < len(stops) else None
            labels.append(point)
            if point:
                error = float(np.linalg.norm(np.subtract(found, truths[point]))) if found is not None else None
                results.append({"point": point, "truth": truths[point], "xy": found, "error": error})
        passed = sum(1 for r in results if r["error"] is not None and r["error"] <= 1.0)
        sections.append((name, rows, len(xy), stops, results, passed))
        print(f"[report] {name}: {len(xy)} of {len(rows)} frames fixed, {len(stops)} stops found, "
              f"{passed} of {len(results)} points within 1 m")
        for k, s in enumerate(stops):
            point = labels[k] if k < len(labels) else 0
            near = min(truths, key=lambda p: np.linalg.norm(np.subtract(truths[p], s["xy"])))
            print(f"   stop {k + 1:2d}  {s['t0']:6.1f} s to {s['t1']:6.1f} s  at ({s['xy'][0]:7.2f}, {s['xy'][1]:7.2f})  "
                  f"{f'point {point:2d}' if point else 'no point'}  (nearest: point {near} at "
                  f"{np.linalg.norm(np.subtract(truths[near], s['xy'])):.2f} {'m' if frame['metric'] else 'units'})")
    all_results = [r for s in sections for r in s[4]]
    png = render(root, frame, model, fixes, all_results)
    unit = "m" if frame["metric"] else "map units"
    key = {s["point"]: s for s in frame["stops"]}
    fit = frame["plan"]
    scale = (f"from the floor plan, {fit['scale']:.2f} m per map unit; {fit['on_walls'] * 100:.0f} % of the map points lie within 0.3 m "
             f"of a plan wall" if fit else "set from measured distances" if frame["metric"] else "NOT SET, errors are in map units")
    html = ["<!doctype html><meta charset=utf-8><title>Milestone 1 report</title>",
            "<style>body{font:16px system-ui;max-width:980px;margin:30px auto;padding:0 16px}"
            "table{border-collapse:collapse}td,th{border:1px solid #ccc;padding:4px 10px;text-align:right}"
            ".ok{color:#15803d}.bad{color:#b91c1c}img{max-width:100%}</style>",
            "<h1>Milestone 1 report</h1>",
            f"<p>Map: {model.num_reg_images()} frames placed, {model.num_points3D()} points. Scale: {scale}.</p>",
            "<p>The answer key of a taped point is the mean of its stops in walk A. "
            "The last column shows how far those stops are from that mean: a large value means an uncertain answer key.</p>",
            f"<img src='data:image/png;base64,{base64.b64encode(png).decode()}'>"]
    for name, rows, fixed, stops, results, passed in sections:
        verdict = "PASS" if frame["metric"] and passed >= 0.8 * len(results) else "FAIL" if frame["metric"] else "no metres yet"
        html.append(f"<h2>Walk B: {name} — {verdict}</h2><p>{fixed} of {len(rows)} frames have a fix. "
                    f"{len(stops)} stops found, {len(results)} expected. {passed} of {len(results)} points within 1 m.</p>")
        html.append(f"<table><tr><th>Point</th><th>Error ({unit})</th><th>Stops in walk A</th><th>Answer key spread ({unit})</th></tr>")
        for r in results:
            cell = "no stop found" if r["error"] is None else f"{r['error']:.2f}"
            cls = "ok" if r["error"] is not None and r["error"] <= 1.0 else "bad"
            html.append(f"<tr><td>{r['point']}</td><td class={cls}>{cell}</td><td>{key[r['point']]['seen']}</td>"
                        f"<td>{key[r['point']]['spread']:.2f}</td></tr>")
        html.append("</table>")
    (out / "report.html").write_text("\n".join(html))
    print("[report] out/report.html")


def main() -> None:
    parser = argparse.ArgumentParser()
    sub = parser.add_subparsers(dest="command", required=True)
    for name, fn in (("map", cmd_map), ("floor", cmd_floor), ("locate", cmd_locate), ("report", cmd_report)):
        p = sub.add_parser(name)
        p.set_defaults(fn=fn)
        p.add_argument("--root", default="~/venue-loc/m1")
        p.add_argument("--fps", type=float, default=2.0, help="frames per second of the extracted frames")
        p.add_argument("--min-stop", type=float, default=2.0, help="shortest stop in seconds")
        p.add_argument("--min-inliers", type=int, default=30, help="fewest inliers for a trusted fix")
        p.add_argument("--max-features", type=int, default=4096)
        if name in ("map", "locate"):
            p.add_argument("--frames", required=True, help="folder of frames, relative to the root")
        if name == "map":
            p.add_argument("--overlap", type=int, default=15, help="match each frame with this many next frames")
            p.add_argument("--loop-step", type=int, default=4, help="every n-th frame is matched with all others")
            p.add_argument("--add", action="store_true", help="add the frames to the existing map")
            p.add_argument("--min-model", type=int, default=10, help="smallest model that COLMAP keeps, in frames")
        if name == "floor":
            p.add_argument("--dist", action="append", help="measured distance: point,point,metres")
            p.add_argument("--label", action="append", help="point number of each stop of one folder, 0 = no taped point: loop1=0,1,2")
            p.add_argument("--stop", action="append", help="a stop that the detector misses: folder=start,end in seconds")
            p.add_argument("--plan", help="floor plan (json with wall lines in metres), relative to the root: the map gets metres from it")
        if name == "locate":
            p.add_argument("--step", type=int, default=2, help="use every n-th test frame")
            p.add_argument("--map-step", type=int, default=2, help="match against every n-th map frame")
        if name == "report":
            p.add_argument("--order", help="taped point of each stop of walk B: 0 = a stop at no taped point, "
                                           "-3 = point 3 is on the route but the walk has no stop there")
    args = parser.parse_args()
    args.fn(args)


if __name__ == "__main__":
    main()

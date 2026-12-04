"""Move the sections of the map to their correct places. Runs on the Halo inside ~/venue-loc/.venv.

COLMAP loses the track where the camera pans along a blank wall or turns on the spot: the frame before
and the frame after share no 3D point. Each run of frames between two such breaks (a section) is correct
inside, but the sections sit at wrong places relative to each other.

Three facts place the sections again:
  - the walk has no break: the last frame of a section and the first frame of the next section are
    at the same place, and the feature matches between them give the turn of the camera
  - sections that share many 3D points are already correct relative to each other
  - a taped point is one place: the camera stands at the same place each time the walk stops on it (--same)
  - a tape distance between two taped points is known in metres (--apart, with --unit from the floor plan fit)

  python -m robomap.mapping.stitch --root ~/venue-loc/m1      reads out/model-raw (a copy of out/model on the first run), writes out/model
"""
import argparse
import json
import shutil
from pathlib import Path

import numpy as np
import pycolmap
from scipy.optimize import least_squares


def rot2(angle: float) -> np.ndarray:
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, -s], [s, c]])


def wrap(angle):
    return (angle + np.pi) % (2 * np.pi) - np.pi


def level(up: np.ndarray) -> np.ndarray:
    """Rotation whose third row is `up`: it makes the floor flat."""
    up = up / np.linalg.norm(up)
    x = np.cross([0.0, 0.0, 1.0], up)
    x = x / np.linalg.norm(x) if np.linalg.norm(x) > 1e-6 else np.array([1.0, 0.0, 0.0])
    return np.stack([x, np.cross(up, x), up])


def rotation_between(b1: np.ndarray, b2: np.ndarray):
    """Rotation R with b2 = R b1 for two sets of viewing directions. Wrong matches and near objects are dropped."""
    keep = np.ones(len(b1), dtype=bool)
    for _ in range(3):
        u, _, vt = np.linalg.svd(b1[keep].T @ b2[keep])
        r = vt.T @ np.diag([1.0, 1.0, np.linalg.det(vt.T @ u.T)]) @ u.T
        error = np.degrees(np.arccos(np.clip(np.sum((b1 @ r.T) * b2, axis=1), -1.0, 1.0)))
        keep = error < max(1.5, 2.0 * np.median(error[keep]))
        if keep.sum() < 15:
            return None
    return r, int(keep.sum())


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--root", default="~/venue-loc/m1")
    parser.add_argument("--scale-sigma", type=float, default=0.3, help="how far the size of a piece can change (log scale)")
    parser.add_argument("--fps", type=float, default=2.0)
    parser.add_argument("--min-shared", type=int, default=200, help="3D points that two sections share to count as one rigid piece")
    parser.add_argument("--join", action="append", help="sections that already fit together: loop1:60+loop1:180+loop2:300 (seconds)")
    parser.add_argument("--same", action="append",
                        help="the camera stands at one place at these two times: loop1:58.5=loop2:388.5 (seconds)")
    parser.add_argument("--same-sigma", type=float, default=0.1, help="how exactly a person stands on a taped point (map units)")
    parser.add_argument("--apart", action="append", help="tape distance between two stops in metres: loop1:212=loop1:249=10.10")
    parser.add_argument("--unit", type=float, help="metres per map unit, from the plan fit of `pipeline floor --plan`")
    parser.add_argument("--apart-sigma", type=float, default=0.1, help="error of a tape distance (metres)")
    a = parser.parse_args()
    out = Path(a.root).expanduser() / "out"
    raw = out / "model-raw"
    if not raw.exists():
        shutil.copytree(out / "model", raw)
    model = pycolmap.Reconstruction(raw)
    database = pycolmap.Database.open(out / "map.db")

    frames = {}
    for image in model.images.values():
        if not image.has_pose:
            continue
        pose = image.cam_from_world()
        frames[(str(Path(image.name).parent), int(Path(image.name).stem))] = {
            "id": image.image_id, "frame": image.frame_id, "camera": image.camera_id,
            "R": pose.rotation.matrix(), "t": np.array(pose.translation), "c": np.array(image.projection_center()),
            "points": {p.point3D_id for p in image.points2D if p.has_point3D()}}

    # ---- sections: runs of frames that share 3D points and do not jump
    sections, walking = [], {}
    for folder in sorted({f for f, _ in frames}):
        numbers = sorted(n for f, n in frames if f == folder)
        centres = np.array([frames[(folder, n)]["c"] for n in numbers])
        gap = np.diff(numbers)
        step = np.linalg.norm(np.diff(centres, axis=0), axis=1)
        per_frame = step / gap
        walking[folder] = float(np.median(per_frame[per_frame > np.percentile(per_frame, 50)]))
        start = 0
        for k in range(len(numbers) - 1):
            shared = len(frames[(folder, numbers[k])]["points"] & frames[(folder, numbers[k + 1])]["points"])
            if shared < 5 or step[k] > walking[folder] * (3 * gap[k] + 5):
                sections.append({"folder": folder, "numbers": numbers[start:k + 1]})
                start = k + 1
        sections.append({"folder": folder, "numbers": numbers[start:]})
    strays = [s for s in sections if len(s["numbers"]) < 4]
    sections = [s for s in sections if len(s["numbers"]) >= 4]
    for s in sections:
        s["points"] = set().union(*(frames[(s["folder"], n)]["points"] for n in s["numbers"]))
    count = len(sections)

    # ---- pieces: sections that share many points. One piece gets one 'up' direction.
    covisible = [(i, j, sections[i]["points"] & sections[j]["points"]) for i in range(count) for j in range(i + 1, count)]
    covisible = [(i, j, shared) for i, j, shared in covisible if len(shared) >= a.min_shared]
    piece = list(range(count))
    for i, j, _ in covisible:
        old, new = piece[j], piece[i]
        piece = [new if p == old else p for p in piece]
    # --join: sections that are proven correct relative to each other (the same taped point lands at the same place)
    for spec in a.join or []:
        found = []
        for item in spec.split("+"):
            name, seconds = item.split(":")
            found += [k for k, s in enumerate(sections) if Path(s["folder"]).name == name
                      and s["numbers"][0] <= float(seconds) * a.fps <= s["numbers"][-1]]
        if len(found) != len(spec.split("+")):
            raise SystemExit(f"--join {spec}: found {len(found)} sections")
        for k in found[1:]:
            old, new = piece[k], piece[found[0]]
            piece = [new if p == old else p for p in piece]
    down = np.array([0.0, 1.0, 0.0])
    for p in set(piece):
        members = [s for k, s in enumerate(sections) if piece[k] == p]
        ups = np.array([-frames[(s["folder"], n)]["R"].T @ down for s in members for n in s["numbers"]])
        flat = level(ups.mean(axis=0))
        height = np.mean([(flat @ frames[(s["folder"], n)]["c"])[2] for s in members for n in s["numbers"]])
        for s in members:
            s["level"], s["height"] = flat, float(height)
    for k, s in enumerate(sections):
        s["piece"] = piece[k]
        s["xy"] = np.array([(s["level"] @ frames[(s["folder"], n)]["c"])[:2] for n in s["numbers"]])

    # ---- links in time: the next section starts where this section ends
    # Every frame of the videos, placed or not. The frames that COLMAP could not place still give the turn.
    every = {(str(Path(i.name).parent), int(Path(i.name).stem)): (i.image_id, i.camera_id) for i in model.images.values()}
    keypoints = {}

    def directions(key, index):
        image_id, camera_id = every[key]
        if image_id not in keypoints:
            keypoints[image_id] = database.read_keypoints(image_id)[:, :2]
        focal, cx, cy = model.cameras[camera_id].params[:3]
        xy = keypoints[image_id][index]
        rays = np.column_stack([(xy[:, 0] - cx) / focal, (xy[:, 1] - cy) / focal, np.ones(len(xy))])
        return rays / np.linalg.norm(rays, axis=1, keepdims=True)

    def turn_between(key1, key2):
        """Rotation of the camera from frame 1 to frame 2, from their feature matches."""
        if key1 not in every or key2 not in every or not database.exists_two_view_geometry(every[key1][0], every[key2][0]):
            return None
        matches = database.read_two_view_geometry(every[key1][0], every[key2][0]).inlier_matches
        if len(matches) < 30:
            return None
        found = rotation_between(directions(key1, matches[:, 0]), directions(key2, matches[:, 1]))
        return found[0] if found else None

    def turn_chain(folder, first, last):
        """Rotation from frame `first` to frame `last` through the frames between them."""
        total, at = np.eye(3), first
        while at < last:
            for step in (1, 2, 3):
                rotation = turn_between((folder, at), (folder, at + step)) if at + step <= last else None
                if rotation is not None:
                    total, at = rotation @ total, at + step
                    break
            else:
                return None
        return total

    def heading(flat, forward):
        v = flat @ forward
        return np.arctan2(v[1], v[0])

    ahead = np.array([0.0, 0.0, 1.0])
    time_links = []
    for i in range(count - 1):
        s, n = sections[i], sections[i + 1]
        if s["folder"] != n["folder"]:
            continue
        turns = []
        for x in s["numbers"][-3:]:
            for y in n["numbers"][:3]:
                y_from_x = turn_chain(s["folder"], x, y)
                if y_from_x is None:
                    continue
                fx, fy = frames[(s["folder"], x)], frames[(n["folder"], y)]
                predicted = heading(s["level"], fx["R"].T @ y_from_x.T @ ahead)     # frame y, seen from this section
                turns.append(wrap(predicted - heading(n["level"], fy["R"].T @ ahead)))
        frames_between = n["numbers"][0] - s["numbers"][-1]
        link = {"a": i, "b": i + 1, "frames": frames_between, "sigma": 0.05 + walking[s["folder"]] * frames_between}
        if turns:
            link["turn"] = float(np.arctan2(np.sin(turns).mean(), np.cos(turns).mean()))
            link["turn_sigma"] = 0.05 + 0.02 * frames_between       # each step through a frame adds a small error
        else:       # no matches: assume that the camera keeps its direction
            fx, fy = frames[(s["folder"], s["numbers"][-1])], frames[(n["folder"], n["numbers"][0])]
            link["turn"] = float(wrap(heading(s["level"], fx["R"].T @ ahead) - heading(n["level"], fy["R"].T @ ahead)))
            link["turn_sigma"] = 1.5
        time_links.append(link)

    # ---- links in place: two stops on the same taped point
    def stand(item):
        """Section and position (inside that section) of the camera at `folder:seconds`."""
        name, seconds = item.split(":")
        at = float(seconds) * a.fps
        near = [(min(abs(n - at) for n in s["numbers"]), k) for k, s in enumerate(sections) if Path(s["folder"]).name == name]
        if not near or min(near)[0] > 2 * a.fps:
            raise SystemExit(f"{item}: the map has no frame within 2 s of that time")
        k = min(near)[1]
        s = sections[k]
        inside = np.abs(np.array(s["numbers"]) - at) <= 1.5 * a.fps
        return k, np.median(s["xy"][inside], axis=0)

    place_links = []
    for spec in a.same or []:
        first, second = spec.split("=")
        (i, xy_i), (j, xy_j) = stand(first), stand(second)
        place_links.append({"a": i, "b": j, "xy_a": xy_i, "xy_b": xy_j, "name": spec})
    apart_links = []
    for spec in a.apart or []:
        if not a.unit:
            raise SystemExit("--apart needs --unit (metres per map unit)")
        first, second, metres = spec.split("=")
        (i, xy_i), (j, xy_j) = stand(first), stand(second)
        apart_links.append({"a": i, "b": j, "xy_a": xy_i, "xy_b": xy_j, "units": float(metres) / a.unit, "name": spec})

    # ---- one turn, shift and scale for each piece. The largest piece stays where it is.
    names = sorted(set(piece))
    for s in sections:
        s["piece"] = names.index(s["piece"])
    pieces = len(names)
    size = [sum(len(s["numbers"]) for s in sections if s["piece"] == p) for p in range(pieces)]
    fixed = int(np.argmax(size))
    free = [p for p in range(pieces) if p != fixed]

    def unpack(values):
        pose = np.zeros((pieces, 4))        # turn, x, y, log of the scale
        pose[free] = values.reshape(-1, 4)
        return pose

    def place(pose, k, xy):
        turn, x, y, log_scale = pose[sections[k]["piece"]]
        return np.exp(log_scale) * rot2(turn) @ xy + (x, y)

    def time_residual(pose, link):
        i, j = link["a"], link["b"]
        shift = place(pose, i, sections[i]["xy"][-1]) - place(pose, j, sections[j]["xy"][0])
        return shift, wrap(pose[sections[j]["piece"], 0] - pose[sections[i]["piece"], 0] - link["turn"])

    def place_residual(pose, link):
        return place(pose, link["a"], link["xy_a"]) - place(pose, link["b"], link["xy_b"])

    between = [link for link in time_links if sections[link["a"]]["piece"] != sections[link["b"]]["piece"]]

    def residuals(values):
        pose, parts = unpack(values), []
        for link in between:
            shift, turn = time_residual(pose, link)
            parts.append(np.append(shift / link["sigma"], turn / link["turn_sigma"]))
        for link in place_links:
            parts.append(place_residual(pose, link) / a.same_sigma)
        for link in apart_links:
            parts.append([(np.linalg.norm(place_residual(pose, link)) - link["units"]) * a.unit / a.apart_sigma])
        parts.append(pose[free, 3] / a.scale_sigma)     # without other facts a piece keeps its size
        return np.concatenate(parts)

    # the turn of a piece can be far from 0: try many start turns, keep the best fit
    rng = np.random.default_rng(0)
    start = np.zeros(4 * len(free))
    guesses = [start]
    for _ in range(80):
        guess = np.zeros((len(free), 4))
        guess[:, 0] = rng.uniform(-np.pi, np.pi, len(free))
        guesses.append(guess.ravel())
    before, pose = unpack(start), unpack(min((least_squares(residuals, g) for g in guesses), key=lambda r: r.cost).x)

    print(f"[stitch] {count} sections in {pieces} pieces, {len(strays)} stray frames removed, "
          f"{len(between)} links between pieces")
    print("[stitch] pieces:")
    for p in range(pieces):
        members = ", ".join(f"{Path(s['folder']).name} {s['numbers'][0] / a.fps:.0f}-{s['numbers'][-1] / a.fps:.0f}"
                            for s in sections if s["piece"] == p)
        print(f"   piece {p}: {size[p]:4d} frames, scale {np.exp(pose[p, 3]):5.2f}, turned {np.degrees(pose[p, 0]):7.1f} deg, "
              f"moved ({pose[p, 1]:6.2f}, {pose[p, 2]:6.2f})  [{members}]")
    print("[stitch] links in time (distance between the end of a section and the start of the next):")
    for link in time_links:
        s = sections[link["a"]]
        gap_before, gap_after = (np.linalg.norm(time_residual(p, link)[0]) for p in (before, pose))
        turn_left = np.degrees(time_residual(pose, link)[1])
        print(f"   {Path(s['folder']).name} {s['numbers'][-1] / a.fps:6.1f} s  pieces {s['piece']}->{sections[link['b']]['piece']}  "
              f"{link['frames'] / a.fps:4.1f} s apart  turn {'measured' if link['turn_sigma'] < 0.8 else 'unknown '}  "
              f"distance {gap_before:5.2f} -> {gap_after:5.2f}  turn error {turn_left:6.1f} deg")
    if place_links:
        print("[stitch] stops on the same taped point (distance between the two stops):")
    for link in place_links:
        gap_before, gap_after = (np.linalg.norm(place_residual(p, link)) for p in (before, pose))
        print(f"   {link['name']:28s} pieces {sections[link['a']]['piece']}->{sections[link['b']]['piece']}  "
              f"distance {gap_before:5.2f} -> {gap_after:5.2f}")
    for link in apart_links:
        was, now = (a.unit * np.linalg.norm(place_residual(p, link)) for p in (before, pose))
        print(f"[stitch] tape distance {link['name']}: map {was:.2f} m -> {now:.2f} m")

    # ---- write the model with every section at its new place
    owner = {}
    for k, s in enumerate(sections):
        turn, x, y, log_scale = pose[s["piece"]]
        turn3 = np.eye(3)
        turn3[:2, :2] = rot2(turn)
        s["scale"] = float(np.exp(log_scale))
        s["M"], s["T"] = turn3 @ s["level"], np.array([x, y, -s["scale"] * s["height"]])
        for n in s["numbers"]:
            owner[frames[(s["folder"], n)]["id"]] = k
    for point_id in list(model.points3D.keys()):
        point = model.points3D[point_id]
        votes = [owner[e.image_id] for e in point.track.elements if e.image_id in owner]
        if not votes:
            model.delete_point3D(point_id)
            continue
        s = sections[max(set(votes), key=votes.count)]
        point.xyz = s["scale"] * (s["M"] @ point.xyz) + s["T"]
    for s in sections:
        for n in s["numbers"]:
            f = frames[(s["folder"], n)]
            rotation = f["R"] @ s["M"].T
            model.frame(f["frame"]).rig_from_world = pycolmap.Rigid3d(pycolmap.Rotation3d(rotation),
                                                                      s["scale"] * f["t"] - rotation @ s["T"])
    for s in strays:
        for n in s["numbers"]:
            model.deregister_frame(frames[(s["folder"], n)]["frame"])
    target = out / "model"
    shutil.rmtree(target, ignore_errors=True)
    target.mkdir()
    model.write(target)
    (out / "sections.json").write_text(json.dumps(
        [{"folder": s["folder"], "first": s["numbers"][0], "last": s["numbers"][-1], "piece": s["piece"],
          "scale": s["scale"], "turn": float(pose[s["piece"], 0]), "shift": pose[s["piece"], 1:3].tolist()}
         for s in sections], indent=1))
    check = pycolmap.Reconstruction(target)
    print(f"[stitch] wrote out/model: {check.num_reg_images()} frames, {check.num_points3D()} points, "
          f"mean error {check.compute_mean_reprojection_error():.2f} px")


if __name__ == "__main__":
    main()

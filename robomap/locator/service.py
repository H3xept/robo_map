"""Live locate service. Runs on the Halo inside ~/venue-loc/.venv; the station on the Mac starts it over ssh.

  cd ~/venue-loc/app && python -u -m robomap.locator.service --instance maixcam --root ~/venue-loc/m1

The station starts one service per camera, so each camera gets a position at its own rate. `--instance` names the
copy: its memory folder, its process id file and its saved focal lengths carry that name.

The service answers one picture at a time over standard input and output, so it opens no network port and it ends
with the ssh session. The messages are those of robomap/wire.py:
  request  {"camera": "maixcam", "jpeg": <byte count>, "mount": {...}, "gravity": [x, y, z]}, then the JPEG bytes.
           mount and gravity are optional. mount: the body mount of the camera (locator/mount.py). gravity: the
           direction of gravity in camera axes (x right, y down, z forward), measured by the board for this picture.
  answer   {"camera", "fix", "x", "y", "heading_deg", "camera_x", "camera_y", "camera_heading_deg", "tilt_error_deg",
            "inliers", "matches", "searched", "seconds", "focal", "focal_state"}, and "rejected" for a refused pose.
           camera_x, camera_y in plan metres (null without a pose). fix = at least --min-inliers inliers, and a tilt
           error of at most --max-tilt-error degrees.
           camera_heading_deg: direction of the optical axis on the floor, in degrees from plan +x towards plan +y
           (0 = +x, 90 = +y, range -180 to 180; counter-clockwise on the page, which draws +y upwards).
           x, y, heading_deg: the pose of the wearer, from the camera pose and the mount. Without a mount, the same as
           the camera pose. Null when the picture gives no pose.
           tilt_error_deg: the angle between the measured gravity and the gravity of the pose. Null without gravity.
           rejected: why a pose with enough inliers is no fix.
The first message is {"type": "hello", ...} with the walls, the taped points and the floor transform.

The service runs the functions of localize.py on a copy of out/map.db in memory (/dev/shm), so a live position is
found the same way as by `python -m robomap.mapping.pipeline locate`.
"""
import os
import sys

PROTOCOL = os.fdopen(os.dup(1), "wb")   # answers go to the real standard output
os.dup2(2, 1)                            # COLMAP prints to standard output: send those lines to standard error

import argparse
import json
import re
import shutil
import signal
import sqlite3
import time
from contextlib import closing
from pathlib import Path

import numpy as np
import pycolmap

from robomap import wire
from robomap.locator.localize import (
    FOCAL_MIN_ESTIMATES,
    FOCAL_MIN_INLIERS,
    FOCAL_MIN_MATCHES,
    POSE_MIN_MATCHES,
    correspondences,
    extract,
    load_model,
    map_frames,
    map_point_ids,
    match_pairs,
    solve,
    to_floor,
)
from robomap.locator.mount import tilt_error_deg, wearer_pose

MODULE = b"robomap.locator.service"             # how a running copy shows in /proc/<id>/cmdline
STATE = Path("~/venue-loc/live").expanduser()   # focal lengths that the services keep, and their process ids
FOCAL_KNOWN = 100                               # from this many estimates the median moves by a few px only (measured)
FOCAL_HISTORY = 1000                            # newest focal estimates kept per camera
FOCAL_SAVE = 10                                 # new estimates between two saves of the focal file
FULL_SEARCH_AFTER = 3                           # pictures in a row without a fix before all map frames are searched
INSTANCE_NAME = re.compile(r"^[A-Za-z0-9_-]{1,40}$")


def log(text: str) -> None:
    print(f"[service] {text}", file=sys.stderr, flush=True)


# ---------------------------------------------------------------- one running copy per instance

def claim_process_id(instance: str) -> Path:
    """Stop a copy of this instance that an earlier, broken ssh session left behind, then record this process."""
    STATE.mkdir(parents=True, exist_ok=True)
    pid_file = STATE / f"{instance}.pid"
    if pid_file.exists():
        old = int(pid_file.read_text() or 0)
        command = Path(f"/proc/{old}/cmdline")
        if old != os.getpid() and command.exists() and MODULE in command.read_bytes():
            log(f"stopping the service that is still running from an earlier start (process {old})")
            os.kill(old, signal.SIGTERM)
            for _ in range(100):
                if not command.exists():
                    break
                time.sleep(0.1)
            else:
                os.kill(old, signal.SIGKILL)
    pid_file.write_text(str(os.getpid()))
    return pid_file


# ---------------------------------------------------------------- locate

class Locator:
    def __init__(self, root: Path, instance: str, map_step: int, radius: float, min_inliers: int, max_features: int,
                 max_tilt_error: float, forget_camera: str | None = None):
        self.work = Path(f"/dev/shm/venue-live-{instance}")    # memory copy of map.db and the picture being located
        self.radius, self.min_inliers, self.max_features = radius, min_inliers, max_features
        self.max_tilt_error = max_tilt_error
        self.model = load_model(root)
        self.floor = json.loads((root / "out" / "floor.json").read_text())
        self.plan_rotation = np.array(self.floor["rotation"])  # model axes to plan axes
        self.model_down = self.plan_rotation.T @ np.array([0.0, 0.0, -1.0])   # plan +z is up
        self.walls = np.array(json.loads((root / self.floor["plan"]["file"]).read_text())["walls"]).reshape(-1, 4)
        self.frames = map_frames(self.model, map_step)
        self.point_ids = map_point_ids(self.frames)
        self.frame_xy = to_floor(self.floor, np.array([m.projection_center() for m in self.frames]))[:, :2]

        shutil.rmtree(self.work, ignore_errors=True)
        (self.work / "pictures").mkdir(parents=True)
        self.db = self.work / "map.db"
        shutil.copy(root / "out" / "map.db", self.db)
        self.forget()                                          # keep only features: the match tables hold one picture

        self.focal_file = STATE / f"{instance}.json"            # per "<camera> <width>x<height>": newest estimates
        saved = json.loads(self.focal_file.read_text()) if self.focal_file.exists() else {}
        self.estimates: dict[str, list[float]] = {k: v for k, v in saved.items() if k.rsplit(" ", 1)[0] != forget_camera}
        self.unsaved = 0
        self.cameras: dict[str, dict] = {}                     # per camera name: last fix (plan metres), misses
        self.count = 0

    def hello(self) -> dict:
        return {"type": "hello", "map_frames": len(self.frames),
                "walls": np.round(self.walls, 3).tolist(),
                "stops": [{"point": s["point"], "xy": s["xy"]} for s in self.floor["stops"]],
                "floor": {k: self.floor[k] for k in ("rotation", "scale", "offset")},
                "cameras": {k: round(float(np.median(v))) for k, v in self.estimates.items()
                            if len(v) >= FOCAL_MIN_ESTIMATES}}

    def candidates(self, state: dict) -> list:
        """All map frames, or only those near the last fix while the camera keeps getting fixes."""
        if state["last"] is None or state["misses"] >= FULL_SEARCH_AFTER:
            return self.frames
        near = np.linalg.norm(self.frame_xy - state["last"], axis=1) <= self.radius
        return [m for m, keep in zip(self.frames, near) if keep] or self.frames

    def locate(self, name: str, jpeg: bytes, mount: dict | None = None, gravity: list[float] | None = None) -> dict:
        start = time.time()
        self.count += 1
        picture = f"live/{re.sub(r'[^A-Za-z0-9_-]', '_', name)}/{self.count:07d}.jpg"
        path = self.work / "pictures" / picture
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(jpeg)
        extract(self.db, self.work / "pictures", [picture], self.max_features)
        path.unlink()

        state = self.cameras.setdefault(name, {"last": None, "misses": 0})
        frames = self.candidates(state)
        with pycolmap.Database.open(self.db) as database:
            query = database.read_image_with_name(picture)
        if query is None:                                      # extract skips a JPEG that it cannot read
            state["misses"] += 1
            return {"camera": name, "fix": False, "x": None, "y": None, "heading_deg": None, "camera_x": None,
                    "camera_y": None, "camera_heading_deg": None, "tilt_error_deg": None, "inliers": 0, "matches": 0,
                    "searched": 0, "seconds": round(time.time() - start, 3), "focal": None, "focal_state": None,
                    "error": "the picture could not be read"}
        match_pairs(self.db, [(picture, m.name) for m in frames], self.work / "pairs.txt")
        with pycolmap.Database.open(self.db) as database:
            p2d, p3d = correspondences(database, self.model, query.image_id, frames, self.point_ids)
            camera = database.read_camera(query.camera_id)
        self.forget(query.image_id)

        result, focal_state = self.pose(name, camera, p2d, p3d)
        inliers = int(result["num_inliers"]) if result else 0
        cx = cy = heading = tilt = None
        if result:
            pose = result["cam_from_world"]
            cx, cy = (round(float(v), 3) for v in to_floor(self.floor, pose.inverse().translation)[0, :2])
            # the optical axis is camera +z; in model axes it is row 2 of the cam_from_world rotation
            axis = self.plan_rotation @ pose.rotation.matrix()[2]
            heading = round(float(np.degrees(np.arctan2(axis[1], axis[0]))), 1)
            if gravity is not None:
                tilt = round(tilt_error_deg(gravity, (pose.rotation.matrix() @ self.model_down).tolist()), 1)
        fix = inliers >= self.min_inliers
        rejected = None
        if fix and tilt is not None and tilt > self.max_tilt_error:
            fix, rejected = False, f"the pose tilts {tilt:.0f}° away from the gravity that the board measured"
        x, y, wearer_heading = cx, cy, heading
        if mount and cx is not None:
            x, y, wearer_heading = wearer_pose(cx, cy, heading, mount)
        state["last"], state["misses"] = (np.array([cx, cy]), 0) if fix else (state["last"], state["misses"] + 1)
        answer = {"camera": name, "fix": fix, "x": x, "y": y, "heading_deg": wearer_heading, "camera_x": cx,
                  "camera_y": cy, "camera_heading_deg": heading, "tilt_error_deg": tilt, "inliers": inliers,
                  "matches": len(p2d), "searched": len(frames), "seconds": round(time.time() - start, 3),
                  "focal": round(camera.focal_length, 1), "focal_state": focal_state}
        if rejected:
            answer["rejected"] = rejected
        return answer

    def pose(self, name: str, camera, p2d: np.ndarray, p3d: np.ndarray):
        """Pose with the focal-length rules of the batch locate. Changes `camera` to the focal length that was used.
        Each picture with enough inliers adds a free-focal estimate, and the median of all estimates so far is the
        focal length. The median never freezes: estimates from more places make it better. The newest estimates are
        saved, so a restart continues from them."""
        key = f"{name} {camera.width}x{camera.height}"
        estimates = self.estimates.setdefault(key, [])
        free = None
        if len(p2d) >= FOCAL_MIN_MATCHES:
            trial = pycolmap.Camera(camera.todict())
            free = solve(p2d, p3d, trial, free_focal=True)
            if free and free["num_inliers"] >= FOCAL_MIN_INLIERS:
                estimates.append(round(trial.focal_length, 1))
                del estimates[:-FOCAL_HISTORY]
                if len(estimates) == FOCAL_KNOWN:
                    log(f"camera {key}: focal length {np.median(estimates):.0f} px from {FOCAL_KNOWN} pictures")
                self.unsaved += 1
                if self.unsaved >= FOCAL_SAVE:
                    self.save_focals()
        if len(estimates) < FOCAL_MIN_ESTIMATES:                # too few estimates: this picture's own focal length
            if free:
                self.set_focal(camera, trial.focal_length)
            return free, "learning"

        self.set_focal(camera, float(np.median(estimates)))
        return (solve(p2d, p3d, camera, free_focal=False) if len(p2d) >= POSE_MIN_MATCHES else None), \
            "known" if len(estimates) >= FOCAL_KNOWN else "learning"

    def save_focals(self) -> None:
        self.focal_file.write_text(json.dumps({k: v for k, v in self.estimates.items() if v}))
        self.unsaved = 0

    @staticmethod
    def set_focal(camera, focal: float) -> None:
        params = camera.params.copy()
        params[0] = focal
        camera.params = params

    def forget(self, image_id: int | None = None) -> None:
        """Empty the match tables and drop the features of the located picture, so the copy does not grow.
        Plain SQL: closing a pycolmap Database after a write costs about 1 s (measured)."""
        with closing(sqlite3.connect(self.db)) as sql, sql:
            sql.execute("DELETE FROM matches")
            sql.execute("DELETE FROM two_view_geometries")
            if image_id is not None:
                sql.execute("DELETE FROM keypoints WHERE image_id = ?", (image_id,))
                sql.execute("DELETE FROM descriptors WHERE image_id = ?", (image_id,))


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--instance", required=True, help="name of this copy: letters, digits, - or _")
    parser.add_argument("--root", default="~/venue-loc/m1")
    parser.add_argument("--map-step", type=int, default=4, help="match against every n-th map frame (4 = 388 frames)")
    parser.add_argument("--radius", type=float, default=8.0, help="metres around the last fix to search")
    parser.add_argument("--min-inliers", type=int, default=30, help="fewest inliers for a fix")
    parser.add_argument("--max-features", type=int, default=4096)
    parser.add_argument("--max-tilt-error", type=float, default=25.0,
                        help="degrees between the gravity of the pose and the gravity that the board measured, above "
                             "which a pose is no fix. Walking moves the measured gravity by some degrees.")
    parser.add_argument("--forget-camera", help="start this camera without its saved focal estimates (the replay "
                                                "measures a camera that the service has never seen)")
    a = parser.parse_args()
    if not INSTANCE_NAME.match(a.instance):
        parser.error("--instance: use letters, digits, - or _")
    for sig in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, lambda *_: sys.exit(0))
    pycolmap.logging.minloglevel = 2

    pid_file = claim_process_id(a.instance)
    locator = None
    try:
        start = time.time()
        locator = Locator(Path(a.root).expanduser(), a.instance, a.map_step, a.radius, a.min_inliers, a.max_features,
                          a.max_tilt_error, a.forget_camera)
        wire.write_message(PROTOCOL, {**locator.hello(), "load_seconds": round(time.time() - start, 1)})
        log(f"ready: {len(locator.frames)} map frames, loaded in {time.time() - start:.1f} s")
        while (request := wire.read_request(sys.stdin.buffer)) is not None:
            header, jpeg = request
            wire.write_message(PROTOCOL, locator.locate(header["camera"], jpeg, header.get("mount"), header.get("gravity")))
        log("the station closed the connection")
    except BrokenPipeError:
        log("the station is gone")
    finally:
        if locator and locator.unsaved:
            locator.save_focals()
        if locator:
            shutil.rmtree(locator.work, ignore_errors=True)
        if pid_file.exists() and pid_file.read_text() == str(os.getpid()):
            pid_file.unlink()


if __name__ == "__main__":
    main()

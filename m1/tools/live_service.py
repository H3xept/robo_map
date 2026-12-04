"""Live locate service. Runs on the Halo inside ~/venue-loc/.venv; m1/tools/live.py on the Mac starts it over ssh.

  python live_service.py --root ~/venue-loc/m1

It answers one picture at a time over standard input and output, so it opens no network port and it ends with
the ssh session. Each message is a 4-byte big-endian length, then JSON:
  request  {"camera": "maixcam", "jpeg": <byte count>}, followed by the JPEG bytes
  answer   {"camera", "fix", "x", "y", "heading_deg", "inliers", "matches", "searched", "seconds", "focal", "focal_state"}
           x, y in plan metres (null without a pose). fix = at least --min-inliers inliers.
           heading_deg: direction of the optical axis on the floor, in degrees from plan +x towards plan +y
           (0 = +x, 90 = +y, range -180 to 180; counter-clockwise on the page, which draws +y upwards). Null when x is null.
The first message is {"type": "hello", ...} with the walls, the taped points and the floor transform.

The service runs the batch functions of pipeline.py (extract, match_pairs, correspondences, solve) on a copy of
out/map.db in memory (/dev/shm), so a live position is found the same way as by `pipeline.py locate`.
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
import struct
import time
from contextlib import closing
from pathlib import Path

import numpy as np
import pycolmap

from pipeline import (FOCAL_MIN_ESTIMATES, FOCAL_MIN_INLIERS, FOCAL_MIN_MATCHES, POSE_MIN_MATCHES, correspondences,
                      extract, load_model, map_frames, map_point_ids, match_pairs, solve, to_floor)

WORK = Path("/dev/shm/venue-live")              # memory copy of map.db and the picture being located
STATE = Path("~/venue-loc/live").expanduser()   # focal lengths that the service keeps, and its process id
FOCAL_KNOWN = 100                               # from this many estimates the median moves by a few px only (measured)
FOCAL_HISTORY = 1000                            # newest focal estimates kept per camera
FOCAL_SAVE = 10                                 # new estimates between two saves of cameras.json
FULL_SEARCH_AFTER = 3                           # pictures in a row without a fix before all map frames are searched


def log(text: str) -> None:
    print(f"[service] {text}", file=sys.stderr, flush=True)


# ---------------------------------------------------------------- messages

def read_exact(count: int) -> bytes | None:
    data = sys.stdin.buffer.read(count)
    return data if len(data) == count else None


def receive() -> tuple[dict, bytes] | None:
    """The next request, or None when the relay has closed standard input."""
    head = read_exact(4)
    if head is None:
        return None
    header = json.loads(read_exact(struct.unpack(">I", head)[0]))
    jpeg = read_exact(header["jpeg"])
    return None if jpeg is None else (header, jpeg)


def send(message: dict) -> None:
    data = json.dumps(message).encode()
    PROTOCOL.write(struct.pack(">I", len(data)) + data)
    PROTOCOL.flush()


# ---------------------------------------------------------------- one running copy

def claim_process_id() -> Path:
    """Stop a service that an earlier, broken ssh session left behind, then record this process."""
    STATE.mkdir(parents=True, exist_ok=True)
    pid_file = STATE / "service.pid"
    if pid_file.exists():
        old = int(pid_file.read_text() or 0)
        command = Path(f"/proc/{old}/cmdline")
        if old != os.getpid() and command.exists() and b"live_service.py" in command.read_bytes():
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
    def __init__(self, root: Path, map_step: int, radius: float, min_inliers: int, max_features: int,
                 forget_camera: str | None = None):
        self.radius, self.min_inliers, self.max_features = radius, min_inliers, max_features
        self.model = load_model(root)
        self.floor = json.loads((root / "out" / "floor.json").read_text())
        self.plan_rotation = np.array(self.floor["rotation"])  # model axes to plan axes
        self.walls = np.array(json.loads((root / self.floor["plan"]["file"]).read_text())["walls"]).reshape(-1, 4)
        self.frames = map_frames(self.model, map_step)
        self.point_ids = map_point_ids(self.frames)
        self.frame_xy = to_floor(self.floor, np.array([m.projection_center() for m in self.frames]))[:, :2]

        shutil.rmtree(WORK, ignore_errors=True)
        (WORK / "pictures").mkdir(parents=True)
        self.db = WORK / "map.db"
        shutil.copy(root / "out" / "map.db", self.db)
        self.forget()                                          # keep only features: the match tables hold one picture

        self.focal_file = STATE / "cameras.json"                # per "<camera> <width>x<height>": newest estimates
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

    def locate(self, name: str, jpeg: bytes) -> dict:
        start = time.time()
        self.count += 1
        picture = f"live/{re.sub(r'[^A-Za-z0-9_-]', '_', name)}/{self.count:07d}.jpg"
        path = WORK / "pictures" / picture
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(jpeg)
        extract(self.db, WORK / "pictures", [picture], self.max_features)
        path.unlink()

        state = self.cameras.setdefault(name, {"last": None, "misses": 0})
        frames = self.candidates(state)
        with pycolmap.Database.open(self.db) as database:
            query = database.read_image_with_name(picture)
        if query is None:                                      # extract skips a JPEG that it cannot read
            state["misses"] += 1
            return {"camera": name, "fix": False, "x": None, "y": None, "heading_deg": None, "inliers": 0, "matches": 0,
                    "searched": 0, "seconds": round(time.time() - start, 3), "focal": None, "focal_state": None,
                    "error": "the picture could not be read"}
        match_pairs(self.db, [(picture, m.name) for m in frames], WORK / "pairs.txt")
        with pycolmap.Database.open(self.db) as database:
            p2d, p3d = correspondences(database, self.model, query.image_id, frames, self.point_ids)
            camera = database.read_camera(query.camera_id)
        self.forget(query.image_id)

        result, focal_state = self.pose(name, camera, p2d, p3d)
        inliers = int(result["num_inliers"]) if result else 0
        x = y = heading = None
        if result:
            x, y = (round(float(v), 3) for v in to_floor(self.floor, result["cam_from_world"].inverse().translation)[0, :2])
            # the optical axis is camera +z; in model axes it is row 2 of the cam_from_world rotation
            axis = self.plan_rotation @ result["cam_from_world"].rotation.matrix()[2]
            heading = round(float(np.degrees(np.arctan2(axis[1], axis[0]))), 1)
        fix = inliers >= self.min_inliers
        state["last"], state["misses"] = (np.array([x, y]), 0) if fix else (state["last"], state["misses"] + 1)
        return {"camera": name, "fix": fix, "x": x, "y": y, "heading_deg": heading, "inliers": inliers, "matches": len(p2d),
                "searched": len(frames), "seconds": round(time.time() - start, 3),
                "focal": round(camera.focal_length, 1), "focal_state": focal_state}

    def pose(self, name: str, camera, p2d: np.ndarray, p3d: np.ndarray):
        """Pose with the focal-length rules of cmd_locate. Changes `camera` to the focal length that was used.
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
    parser.add_argument("--root", default="~/venue-loc/m1")
    parser.add_argument("--map-step", type=int, default=4, help="match against every n-th map frame (4 = 388 frames)")
    parser.add_argument("--radius", type=float, default=8.0, help="metres around the last fix to search")
    parser.add_argument("--min-inliers", type=int, default=30, help="fewest inliers for a fix")
    parser.add_argument("--max-features", type=int, default=4096)
    parser.add_argument("--forget-camera", help="start this camera without its saved focal estimates (the replay "
                                                "measures a camera that the service has never seen)")
    a = parser.parse_args()
    for sig in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, lambda *_: sys.exit(0))
    pycolmap.logging.minloglevel = 2

    pid_file = claim_process_id()
    locator = None
    try:
        start = time.time()
        locator = Locator(Path(a.root).expanduser(), a.map_step, a.radius, a.min_inliers, a.max_features,
                          a.forget_camera)
        send({**locator.hello(), "load_seconds": round(time.time() - start, 1)})
        log(f"ready: {len(locator.frames)} map frames, loaded in {time.time() - start:.1f} s")
        while (request := receive()) is not None:
            header, jpeg = request
            send(locator.locate(header["camera"], jpeg))
        log("the relay closed the connection")
    except BrokenPipeError:
        log("the relay is gone")
    finally:
        if locator and locator.unsaved:
            locator.save_focals()
        shutil.rmtree(WORK, ignore_errors=True)
        if pid_file.exists() and pid_file.read_text() == str(os.getpid()):
            pid_file.unlink()


if __name__ == "__main__":
    main()

"""Live locate service. Runs on the Mac inside .venv-locator; the station starts one per camera.

  .venv-locator/bin/python -u -m robomap.locator.service --instance maixcam --root data/map --focal 520

The station starts one service per camera, so each camera gets a position at its own rate. `--instance` names the
copy: its process id file carries that name. `--focal` is the calibrated focal length of the camera, in pixels at the
size of its pictures (`focal_px` of the camera in station.toml).

The service answers one picture at a time over standard input and output, so it opens no network port and it ends
when the station closes its standard input. The messages are those of robomap/wire.py:
  request  {"camera": "maixcam", "jpeg": <byte count>, "mount": {...}, "gravity": [x, y, z]}, then the JPEG bytes.
           mount and gravity are optional. mount: the body mount of the camera (locator/mount.py). gravity: the
           direction of gravity in camera axes (x right, y down, z forward), measured by the board for this picture.
  answer   {"camera", "fix", "x", "y", "heading_deg", "camera_x", "camera_y", "camera_heading_deg", "tilt_error_deg",
            "inliers", "matches", "searched", "seconds"}, "rejected" for a refused pose, and "kept" for a kept fix.
           camera_x, camera_y in plan metres (null without a pose). fix = at least --min-inliers inliers (a strong
           fix), or a pose with fewer inliers that agrees with the last strong fix of the camera (a kept fix,
           locator/keep.py). Both need a tilt error of at most --max-tilt-error degrees.
           camera_heading_deg: direction of the optical axis on the floor, in degrees from plan +x towards plan +y
           (0 = +x, 90 = +y, range -180 to 180; counter-clockwise on the page, which draws +y upwards).
           x, y, heading_deg: the pose of the wearer, from the camera pose and the mount. Without a mount, the same as
           the camera pose. Null when the picture gives no pose.
           tilt_error_deg: the angle between the measured gravity and the gravity of the pose. Null without gravity.
           searched: the map frames that the picture was matched with.
           rejected: why a pose with enough inliers is no fix.
The first message is {"type": "hello", ...} with the walls, the taped points and the floor transform.

The service searches the --top-near map frames with the most similar MegaLoc descriptor within --radius metres of the
last strong fix, or the --top-lost most similar map frames of the whole map while the camera has no recent fix. It runs
the functions of localize.py, so a live position is found the same way as by `python -m robomap.mapping.pipeline locate`.
"""
import os
import sys

PROTOCOL = os.fdopen(os.dup(1), "wb")   # answers go to the real standard output
os.dup2(2, 1)                            # libraries print to standard output: send those lines to standard error

import argparse
import json
import re
import signal
import subprocess
import tempfile
import time
from pathlib import Path

import numpy as np

from robomap import wire
from robomap.locator.keep import KEEP_MIN_MATCHES, keeps_fix
from robomap.locator.localize import POSE_MIN_MATCHES, NeuralMap, camera_for, solve, to_floor
from robomap.locator.mount import tilt_error_deg, wearer_pose
from robomap.locator.neural import Models, decode

MODULE = "robomap.locator.service"              # how a running copy shows in its command line
STATE = Path(tempfile.gettempdir()) / "robomap-live"   # the process ids of the running services
FULL_SEARCH_AFTER = 3                           # pictures in a row without a fix before the whole map is searched
INSTANCE_NAME = re.compile(r"^[A-Za-z0-9_-]{1,40}$")


def log(text: str) -> None:
    print(f"[service] {text}", file=sys.stderr, flush=True)


# ---------------------------------------------------------------- one running copy per instance

def command_of(pid: int) -> str:
    """The command line of a process, or "" when no such process runs."""
    found = subprocess.run(["ps", "-p", str(pid), "-o", "command="], capture_output=True, text=True)
    return found.stdout.strip()


def claim_process_id(instance: str) -> Path:
    """Stop a copy of this instance that an earlier, broken station left behind, then record this process."""
    STATE.mkdir(parents=True, exist_ok=True)
    pid_file = STATE / f"{instance}.pid"
    if pid_file.exists():
        old = int(pid_file.read_text() or 0)
        if old and old != os.getpid() and MODULE in command_of(old):
            log(f"stopping the service that is still running from an earlier start (process {old})")
            os.kill(old, signal.SIGTERM)
            for _ in range(100):
                if not command_of(old):
                    break
                time.sleep(0.1)
            else:
                os.kill(old, signal.SIGKILL)
    pid_file.write_text(str(os.getpid()))
    return pid_file


# ---------------------------------------------------------------- locate

class Locator:
    def __init__(self, root: Path, radius: float, min_inliers: int, max_tilt_error: float, focal: float,
                 top_near: int, top_lost: int):
        self.radius, self.min_inliers, self.max_tilt_error, self.focal = radius, min_inliers, max_tilt_error, focal
        self.top_near, self.top_lost = top_near, top_lost
        self.floor = json.loads((root / "out" / "floor.json").read_text())
        self.plan_rotation = np.array(self.floor["rotation"])  # model axes to plan axes
        self.model_down = self.plan_rotation.T @ np.array([0.0, 0.0, -1.0])   # plan +z is up
        self.walls = np.array(json.loads((root / self.floor["plan"]["file"]).read_text())["walls"]).reshape(-1, 4)
        self.map = NeuralMap(root)
        self.frame_xy = to_floor(self.floor, self.map.centres)[:, :2]
        self.every_frame = np.arange(len(self.map))
        self.models = Models(root / "weights")
        self.warm_up()
        self.cameras: dict[str, dict] = {}     # per camera name: last strong fix (camera x, y, heading), misses

    def warm_up(self) -> None:
        """One pass through the three models: the first pass on the GPU compiles its kernels and takes seconds."""
        picture = np.zeros((480, 640, 3), np.uint8)
        self.models.place(picture)
        self.models.features(picture)
        first = self.map.features(0)
        self.models.match(first, [first])

    def hello(self) -> dict:
        return {"type": "hello", "map_frames": len(self.map),
                "walls": np.round(self.walls, 3).tolist(),
                "stops": [{"point": s["point"], "xy": s["xy"]} for s in self.floor["stops"]],
                "floor": {k: self.floor[k] for k in ("rotation", "scale", "offset")},
                "focal": self.focal, "device": str(self.models.device)}

    def candidates(self, state: dict, place: np.ndarray) -> np.ndarray:
        """The map frames most like the picture: near the last strong fix while the camera keeps getting fixes,
        else in the whole map."""
        if state["last"] is not None and state["misses"] < FULL_SEARCH_AFTER:
            near = np.flatnonzero(np.linalg.norm(self.frame_xy - np.array(state["last"][:2]), axis=1) <= self.radius)
            if len(near):
                return self.map.rank(place, near, self.top_near)
        return self.map.rank(place, self.every_frame, self.top_lost)

    def locate(self, name: str, jpeg: bytes, mount: dict | None = None, gravity: list[float] | None = None) -> dict:
        start = time.time()
        state = self.cameras.setdefault(name, {"last": None, "misses": 0})
        picture = decode(jpeg)
        if picture is None:
            state["misses"] += 1
            return {"camera": name, "fix": False, "x": None, "y": None, "heading_deg": None, "camera_x": None,
                    "camera_y": None, "camera_heading_deg": None, "tilt_error_deg": None, "inliers": 0, "matches": 0,
                    "searched": 0, "seconds": round(time.time() - start, 3), "error": "the picture could not be read"}
        query = self.models.features(picture)
        frames = self.candidates(state, self.models.place(picture))
        p2d, p3d = self.map.correspondences(self.models, query, frames)
        height, width = picture.shape[:2]
        fewest = POSE_MIN_MATCHES if state["last"] is None else KEEP_MIN_MATCHES
        result = solve(p2d, p3d, camera_for(width, height, self.focal), free_focal=False) if len(p2d) >= fewest else None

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
        strong = inliers >= self.min_inliers
        fix = strong or (result is not None and keeps_fix(state["last"], cx, cy, heading, inliers))
        rejected = None
        if fix and tilt is not None and tilt > self.max_tilt_error:
            fix, rejected = False, f"the pose tilts {tilt:.0f}° away from the gravity that the board measured"
        x, y, wearer_heading = cx, cy, heading
        if mount and cx is not None:
            x, y, wearer_heading = wearer_pose(cx, cy, heading, mount)
        if fix and strong:                                     # a kept fix does not move the place it is compared with
            state["last"] = (cx, cy, heading)
        state["misses"] = 0 if fix else state["misses"] + 1
        answer = {"camera": name, "fix": fix, "x": x, "y": y, "heading_deg": wearer_heading, "camera_x": cx,
                  "camera_y": cy, "camera_heading_deg": heading, "tilt_error_deg": tilt, "inliers": inliers,
                  "matches": len(p2d), "searched": len(frames), "seconds": round(time.time() - start, 3)}
        if rejected:
            answer["rejected"] = rejected
        if fix and not strong:
            answer["kept"] = True
        return answer


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--instance", required=True, help="name of this copy: letters, digits, - or _")
    parser.add_argument("--root", default="data/map",
                        help="the data root, with out/neural, out/floor.json and weights (robomap/locator/neural.py)")
    parser.add_argument("--radius", type=float, default=8.0, help="metres around the last fix to search")
    parser.add_argument("--top-near", type=int, default=10, help="map frames to match near the last fix")
    parser.add_argument("--top-lost", type=int, default=20, help="map frames to match when the camera has no fix")
    parser.add_argument("--min-inliers", type=int, default=30, help="fewest inliers for a fix")
    parser.add_argument("--max-tilt-error", type=float, default=25.0,
                        help="degrees between the gravity of the pose and the gravity that the board measured, above "
                             "which a pose is no fix. Walking moves the measured gravity by some degrees.")
    parser.add_argument("--focal", type=float, required=True,
                        help="calibrated focal length of the camera, in pixels at the size of its pictures")
    a = parser.parse_args()
    if not INSTANCE_NAME.match(a.instance):
        parser.error("--instance: use letters, digits, - or _")
    if a.focal <= 0:
        parser.error("--focal: give the focal length in pixels, more than 0")
    if a.top_near < 1 or a.top_lost < 1:
        parser.error("--top-near and --top-lost: at least 1 map frame")
    for sig in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, lambda *_: sys.exit(0))

    pid_file = claim_process_id(a.instance)
    try:
        start = time.time()
        locator = Locator(Path(a.root).expanduser(), a.radius, a.min_inliers, a.max_tilt_error, a.focal, a.top_near,
                          a.top_lost)
        wire.write_message(PROTOCOL, {**locator.hello(), "load_seconds": round(time.time() - start, 1)})
        log(f"ready: {len(locator.map)} map frames on {locator.models.device}, loaded in {time.time() - start:.1f} s")
        while (request := wire.read_request(sys.stdin.buffer)) is not None:
            header, jpeg = request
            wire.write_message(PROTOCOL, locator.locate(header["camera"], jpeg, header.get("mount"), header.get("gravity")))
        log("the station closed the connection")
    except BrokenPipeError:
        log("the station is gone")
    finally:
        if pid_file.exists() and pid_file.read_text() == str(os.getpid()):
            pid_file.unlink()


if __name__ == "__main__":
    main()

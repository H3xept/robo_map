"""From one picture to one position on the floor plan. Runs on the Mac, inside .venv-locator.

The live service (service.py) and the batch tool (mapping/pipeline.py locate) both call these functions, so a live
position is found the same way as a batch position.

The map is data/map/out/neural (mapping/fal_neural_map.py): the camera poses of the COLMAP map, with SuperPoint
keypoints, LightGlue matches and MegaLoc place descriptors. A picture is located in four steps:
  1. SuperPoint keypoints and a MegaLoc descriptor of the picture (neural.Models).
  2. The map frames with the most similar MegaLoc descriptors (NeuralMap.rank).
  3. LightGlue matches with those frames; a match to a keypoint with a map point gives a 2D-3D pair.
  4. The pose from the 2D-3D pairs (solve).

All image names are relative to the data root, for example walk-a/frames/loop1/00012.jpg.
"""
from functools import lru_cache
from pathlib import Path

import h5py
import numpy as np
import pycolmap

from robomap.locator.neural import COLMAP_SHIFT, Models

FOCAL_MIN_MATCHES = 30      # a picture with fewer 2D-3D matches gives no focal length estimate
FOCAL_MIN_INLIERS = 50      # a focal length estimate counts from this many inliers
FOCAL_MIN_ESTIMATES = 5     # with fewer estimates the camera keeps its start value
POSE_MIN_MATCHES = 12       # fewer 2D-3D matches: no pose
FEATURE_CACHE = 512         # map frames whose features stay in memory


def load_model(root: Path) -> pycolmap.Reconstruction:
    return pycolmap.Reconstruction(root / "out" / "model")


def to_floor(frame: dict, xyz: np.ndarray) -> np.ndarray:
    """Model coordinates to plan metres. `frame` is floor.json: rotation (3x3), scale, offset (3)."""
    return frame["scale"] * (np.array(frame["rotation"]) @ np.atleast_2d(xyz).T).T + np.array(frame["offset"])


def camera_for(width: int, height: int, focal: float) -> pycolmap.Camera:
    """The camera of a picture: the focal length in pixels, the principal point at the centre, no distortion."""
    return pycolmap.Camera(model="SIMPLE_RADIAL", width=width, height=height, params=[focal, width / 2, height / 2, 0.0])


class NeuralMap:
    """data/map/out/neural: map.npz (frame names, poses, map point of each keypoint, point xyz) and features.h5
    (keypoints, descriptors, size and place of each frame). The place descriptors stay in memory; the keypoints and
    descriptors are read when a frame is a candidate."""

    def __init__(self, root: Path):
        folder = root / "out" / "neural"
        with np.load(folder / "map.npz") as stored:
            self.names = [str(n) for n in stored["names"]]
            cam_from_world = stored["cam_from_world"]
            self.offsets = stored["point_offsets"]
            self.point_ids = stored["point_ids"]
            self.points = stored["points"]
        rotation, translation = cam_from_world[:, :, :3], cam_from_world[:, :, 3]
        self.centres = -np.einsum("nji,nj->ni", rotation, translation)      # camera centre: -R^T t, model axes
        self.file = h5py.File(folder / "features.h5", "r")
        places = np.stack([self.file[n]["place"][()] for n in self.names]).astype(np.float32)
        self.places = places / np.linalg.norm(places, axis=1, keepdims=True)
        self.features = lru_cache(FEATURE_CACHE)(self._read)

    def __len__(self) -> int:
        return len(self.names)

    def _read(self, index: int) -> dict:
        group = self.file[self.names[index]]
        return {key: group[key][()] for key in ("keypoints", "descriptors", "size")}

    def rank(self, place: np.ndarray, among: np.ndarray, count: int) -> np.ndarray:
        """The `count` frames of `among` (frame indices) whose place descriptor is closest to `place`, best first."""
        scores = self.places[among] @ (place / np.linalg.norm(place))
        return among[np.argsort(-scores)[:count]]

    def correspondences(self, models: Models, query: dict, frames: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """2D-3D pairs of one picture: its LightGlue matches with `frames`, where the map keypoint has a map point.
        The 2D points are in COLMAP pixels (the centre of the top-left pixel at 0.5, 0.5)."""
        seen, q_index, p_index = set(), [], []
        for frame, matches in zip(frames, models.match(query, [self.features(int(f)) for f in frames])):
            ids = self.point_ids[self.offsets[frame] + matches[:, 1]]
            for qi, pid in zip(matches[ids >= 0, 0].tolist(), ids[ids >= 0].tolist()):
                if (qi, pid) not in seen:
                    seen.add((qi, pid))
                    q_index.append(qi)
                    p_index.append(pid)
        p2d = query["keypoints"][np.array(q_index, dtype=np.int64)].astype(np.float64) + COLMAP_SHIFT
        return p2d.reshape(-1, 2), self.points[np.array(p_index, dtype=np.int64)].reshape(-1, 3)


def solve(p2d: np.ndarray, p3d: np.ndarray, camera, free_focal: bool):
    """Pose of one picture. With free_focal, the focal length of `camera` is estimated too (camera changes)."""
    estimate, refine = pycolmap.AbsolutePoseEstimationOptions(), pycolmap.AbsolutePoseRefinementOptions()
    estimate.estimate_focal_length = free_focal
    estimate.ransac.max_error = 8.0
    refine.refine_focal_length = free_focal
    refine.refine_extra_params = False
    return pycolmap.estimate_and_refine_absolute_pose(p2d, p3d, camera, estimate, refine)

"""From one picture to one position on the floor plan. Runs on the Halo inside ~/venue-loc/.venv.

The live service (service.py) and the batch tool (mapping/pipeline.py locate) both call these functions, so a live
position is found the same way as a batch position.

All image names are relative to the data root, for example walk-a/frames/loop1/00012.jpg.
"""
from pathlib import Path

import numpy as np
import pycolmap

CPU = pycolmap.Device.cpu

FOCAL_MIN_MATCHES = 30      # a picture with fewer 2D-3D matches gives no focal length estimate
FOCAL_MIN_INLIERS = 50      # a focal length estimate counts from this many inliers
FOCAL_MIN_ESTIMATES = 5     # with fewer estimates the camera keeps its start value
POSE_MIN_MATCHES = 12       # fewer 2D-3D matches: no pose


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


def load_model(root: Path) -> pycolmap.Reconstruction:
    return pycolmap.Reconstruction(root / "out" / "model")


def to_floor(frame: dict, xyz: np.ndarray) -> np.ndarray:
    """Model coordinates to plan metres. `frame` is floor.json: rotation (3x3), scale, offset (3)."""
    return frame["scale"] * (np.array(frame["rotation"]) @ np.atleast_2d(xyz).T).T + np.array(frame["offset"])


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

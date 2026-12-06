# /// script
# requires-python = "==3.10.*"
# dependencies = ["fal==1.85.0"]
# ///
"""Give the COLMAP map learned features on a fal.ai H100: SuperPoint keypoints, LightGlue matches, MegaLoc place
descriptors. The locate service then finds live pictures with the same features (robomap/locator/neural.py).

  uv run --python 3.10 robomap/mapping/fal_neural_map.py --smoke    200 frames: checks the setup
  uv run --python 3.10 robomap/mapping/fal_neural_map.py            every frame, then downloads to data/map/out/neural

Needs FAL_KEY in .env and the uploads /data/venue/model.tar (the SIFT map: out/model) and /data/venue/frames.tar
(every frame folder that the map places). The camera poses stay those of the SIFT map: only the 3D points are made
again, from the new matches. So floor.json and the splat stay valid for the new map.

Steps on the runner:
  1. SuperPoint keypoints and a MegaLoc descriptor for each placed frame.
  2. Pairs: each frame with the --pairs frames that share the most 3D points with it in the SIFT map.
  3. LightGlue matches for each pair; a match counts when it fits the known poses (epipolar error at most 4 px).
  4. COLMAP triangulates the matches with the poses held fixed.

Results in /data/venue/neural/<run>/ on fal and in data/map/out/neural/ on the Mac:
  model/        the COLMAP map with the new points (same images, cameras and poses as the SIFT map)
  features.h5   per frame name: keypoints, descriptors, size, place. Keypoint i is point2D i of the frame in model/.
  map.npz       what the locate service reads instead of model/: names, cam_from_world, point ids, point xyz
  stats.json    counts and timings
"""
import argparse
import os
import shutil
import subprocess
import sys
import time
from pathlib import Path

import fal

ROOT = Path(__file__).resolve().parents[2]
NEURAL = ROOT / "robomap" / "locator" / "neural.py"
REQUIREMENTS = [
    "torch==2.4.1",
    "torchvision==0.19.1",
    "pycolmap==4.2.1",
    "opencv-python-headless==4.10.0.84",
    "h5py",
    "safetensors",
    "numpy<2.3",
    "lightglue @ git+https://github.com/cvg/LightGlue",
]
MAX_EPIPOLAR_PX = 4.0       # a match is kept when both keypoints lie this close to the epipolar line of the other


def build(run: str, neural_source: str, pairs_per_frame: int, limit: int) -> dict:
    """Runs on the fal runner."""
    import json
    import tarfile
    import types
    from collections import Counter
    from concurrent.futures import ThreadPoolExecutor

    import cv2
    import h5py
    import numpy as np
    import pycolmap
    import torch

    t_start = time.time()
    neural = types.ModuleType("neural")
    exec(compile(neural_source, "neural.py", "exec"), neural.__dict__)
    work, out = Path("/tmp/venue"), Path("/data/venue/neural") / run
    shutil.rmtree(out, ignore_errors=True)
    out.mkdir(parents=True)
    for name in ("model.tar", "frames.tar"):
        with tarfile.open(f"/data/venue/{name}") as tar:
            tar.extractall(work)
    sift = pycolmap.Reconstruction(str(work / "model"))
    images = sorted((i for i in sift.images.values() if i.has_pose), key=lambda i: i.name)
    if limit:
        images = images[:limit]
    keep = {i.image_id for i in images}
    stats = {"run": run, "gpu": torch.cuda.get_device_name(), "frames": len(images), "pairs_per_frame": pairs_per_frame}
    print(f"[neural] {len(images)} frames, unpacked in {time.time() - t_start:.0f} s on {stats['gpu']}", flush=True)

    # ------------------------------------------------------------ 1. features
    t = time.time()
    weights = Path("/tmp/weights")
    neural.fetch(weights)
    models = neural.Models(weights, torch.device("cuda"))
    features = {}
    with ThreadPoolExecutor(8) as pool:
        for image, bgr in zip(images, pool.map(lambda i: cv2.imread(str(work / i.name)), images)):
            found = models.features(bgr)
            found["place"] = models.place(bgr).astype(np.float16)
            features[image.name] = found
    stats["features_seconds"] = round(time.time() - t)
    stats["keypoints_median"] = int(np.median([len(f["keypoints"]) for f in features.values()]))
    print(f"[neural] features in {stats['features_seconds']} s, median {stats['keypoints_median']} keypoints", flush=True)

    # ------------------------------------------------------------ 2. pairs from the SIFT map
    pairs = set()
    for image in images:
        shared = Counter()
        for p in image.points2D:
            if p.has_point3D():
                shared.update(e.image_id for e in sift.points3D[p.point3D_id].track.elements)
        shared.pop(image.image_id, None)
        for other, _ in [(o, n) for o, n in shared.most_common() if o in keep][:pairs_per_frame]:
            pairs.add((min(image.image_id, other), max(image.image_id, other)))
    pairs = sorted(pairs)
    stats["pairs"] = len(pairs)
    print(f"[neural] {len(pairs)} pairs", flush=True)

    # ------------------------------------------------------------ 3. matches that fit the known poses
    def skew(v):
        return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])

    def normalised(image, keypoints):
        camera = sift.cameras[image.camera_id]
        return np.c_[camera.cam_from_img(keypoints.astype(np.float64) + neural.COLMAP_SHIFT), np.ones(len(keypoints))]

    t = time.time()
    database = work / "neural.db"
    kept_matches, ratios = {}, []
    for k, (id0, id1) in enumerate(pairs):
        image0, image1 = sift.images[id0], sift.images[id1]
        f0, f1 = features[image0.name], features[image1.name]
        matches = models.match(f0, [f1])[0]
        if len(matches):
            relative = image1.cam_from_world() * image0.cam_from_world().inverse()
            essential = skew(relative.translation) @ relative.rotation.matrix()
            x0, x1 = normalised(image0, f0["keypoints"][matches[:, 0]]), normalised(image1, f1["keypoints"][matches[:, 1]])
            line1, line0 = x0 @ essential.T, x1 @ essential
            error1 = np.abs(np.sum(x1 * line1, 1)) / np.linalg.norm(line1[:, :2], axis=1)
            error0 = np.abs(np.sum(x0 * line0, 1)) / np.linalg.norm(line0[:, :2], axis=1)
            good = (error0 <= sift.cameras[image0.camera_id].cam_from_img_threshold(MAX_EPIPOLAR_PX)) & \
                   (error1 <= sift.cameras[image1.camera_id].cam_from_img_threshold(MAX_EPIPOLAR_PX))
            ratios.append(float(good.mean()))
            matches = matches[good]
        kept_matches[(id0, id1)] = matches.astype(np.uint32)
        if k % 5000 == 0:
            print(f"[neural] matched {k} of {len(pairs)} pairs in {time.time() - t:.0f} s", flush=True)
    stats["match_seconds"] = round(time.time() - t)
    stats["matches_median"] = int(np.median([len(m) for m in kept_matches.values()]))
    stats["epipolar_kept_median"] = round(float(np.median(ratios)), 3) if ratios else 0.0
    print(f"[neural] matches in {stats['match_seconds']} s, median {stats['matches_median']} per pair", flush=True)

    # ------------------------------------------------------------ 4. triangulate with the poses held fixed
    t = time.time()
    reference = pycolmap.Reconstruction(str(work / "model"))
    with pycolmap.Database.open(database) as db:
        for camera_id, camera in reference.cameras.items():
            db.write_camera(camera, use_camera_id=True)
        for rig_id, rig in reference.rigs.items():
            db.write_rig(rig, use_rig_id=True)
        for frame_id, frame in reference.frames.items():
            db.write_frame(frame, use_frame_id=True)
        for image_id, image in reference.images.items():   # a frame without features (--smoke) gets no keypoints
            db.write_image(image, use_image_id=True)
            found = features.get(image.name)
            keypoints = np.zeros((0, 2), np.float32) if found is None else found["keypoints"] + neural.COLMAP_SHIFT
            db.write_keypoints(image_id, keypoints.astype(np.float32))
        calibrated = pycolmap.TwoViewGeometryConfiguration.CALIBRATED   # COLMAP skips pairs left UNDEFINED
        for (id0, id1), matches in kept_matches.items():
            db.write_matches(id0, id1, matches)
            db.write_two_view_geometry(id0, id1, pycolmap.TwoViewGeometry(inlier_matches=matches, config=calibrated))
    model_dir = out / "model"
    model_dir.mkdir()
    options = pycolmap.IncrementalPipelineOptions()
    options.triangulation.ignore_two_view_tracks = False   # the epipolar check above already vetted each match
    model = pycolmap.triangulate_points(reference, str(database), str(work), str(model_dir), options=options)
    placed = sorted((i for i in model.images.values() if i.has_pose and i.name in features), key=lambda i: i.name)
    stats["triangulate_seconds"] = round(time.time() - t)
    stats["points"] = model.num_points3D()
    stats["mean_track_length"] = round(float(model.compute_mean_track_length()), 2)
    stats["observations_per_frame_median"] = int(np.median([i.num_points3D for i in placed]))
    print(f"[neural] {stats['points']} points, triangulated in {stats['triangulate_seconds']} s", flush=True)

    # ------------------------------------------------------------ files for the locate service
    point_index = {pid: n for n, pid in enumerate(sorted(model.points3D))}
    ids = [np.array([point_index[p.point3D_id] if p.has_point3D() else -1 for p in i.points2D], np.int32) for i in placed]
    for image, frame_ids in zip(placed, ids):
        if len(frame_ids) != len(features[image.name]["keypoints"]):
            raise SystemExit(f"{image.name}: {len(frame_ids)} points2D but {len(features[image.name]['keypoints'])} keypoints")
    np.savez(out / "map.npz",
             names=np.array([i.name for i in placed]),
             cam_from_world=np.stack([i.cam_from_world().matrix() for i in placed]).astype(np.float64),
             point_offsets=np.cumsum([0] + [len(x) for x in ids]).astype(np.int64),
             point_ids=np.concatenate(ids),
             points=np.array([model.points3D[pid].xyz for pid in sorted(model.points3D)], np.float64))
    with h5py.File(out / "features.h5", "w") as fd:
        for image in placed:
            group = fd.create_group(image.name)
            for key, value in features[image.name].items():
                group.create_dataset(key, data=value)
    stats["total_seconds"] = round(time.time() - t_start)
    (out / "stats.json").write_text(json.dumps(stats, indent=1))
    return stats


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--smoke", action="store_true", help="the first 200 frames only: checks the setup")
    parser.add_argument("--pairs", type=int, default=20, help="partner frames per frame, by shared 3D points")
    a = parser.parse_args()
    for line in (ROOT / ".env").read_text().splitlines():
        key, _, value = line.partition("=")
        if key.strip() and value:
            os.environ.setdefault(key.strip(), value.strip().strip('"'))
    run = time.strftime("%m%d-%H%M") + ("-smoke" if a.smoke else "")

    remote = fal.function("virtualenv", requirements=REQUIREMENTS, python_version="3.10", machine_type="GPU-H100",
                          keep_alive=10, request_timeout=3 * 3600, startup_timeout=1800)(build)
    started = time.time()
    print(f"[fal] run {run}", flush=True)
    stats = remote(run, NEURAL.read_text(), a.pairs, 200 if a.smoke else 0)
    minutes = (time.time() - started) / 60
    print(f"[fal] done in {minutes:.1f} min (runner time, about ${minutes / 60 * 4.5:.2f} at the H100 list price)")
    print(stats)
    if a.smoke:
        return
    target = ROOT / "data" / "map" / "out" / "neural"
    download = target.parent / f"neural-{run}"
    shutil.rmtree(download, ignore_errors=True)
    subprocess.run([sys.executable, "-m", "fal", "files", "download", f"/data/venue/neural/{run}", str(target.parent)],
                   check=True)
    (target.parent / run).rename(download)
    if target.is_symlink() or target.exists():
        target.unlink()
    target.symlink_to(download.name)
    print(f"[fal] downloaded to {download}; {target.name} points to it")


if __name__ == "__main__":
    sys.exit(main())

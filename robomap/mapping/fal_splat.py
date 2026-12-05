# /// script
# requires-python = "==3.10.*"
# dependencies = ["fal==1.85.0"]
# ///
"""Train a Gaussian splat of the venue on a fal.ai H100 from the current COLMAP map.

  uv run --python 3.10 robomap/mapping/fal_splat.py --smoke     short run (300 steps) that checks the setup
  uv run --python 3.10 robomap/mapping/fal_splat.py             full run, then downloads the result to data/splat/

Needs FAL_KEY in .env and the uploads /data/venue/model.tar (out/model of the Halo) and /data/venue/frames.tar
(every frame folder that the model places, for example walk-a/frames/loop1 and walk-c/frames/p1). Portrait frames
are turned to landscape, with their camera, because training needs one picture size. The splat stays in the
coordinates of the COLMAP map, so floor.json turns it into plan metres exactly as it does for the live positions.

Two aids against the floaters of a single walked path:
  depth     Depth Anything V2 (Base, Apache-2.0) gives a dense relative depth per frame; a scale and shift per
            frame, fitted to the COLMAP points that frame sees, make it a target for the rendered depth.
  exposure  the iPhone changed exposure along the walk; a gain and bias per colour, as knots every 10 frames of a
            loop and kept near zero, absorb it in training. Held-out frames take the correction of their neighbours.

Results in /data/venue/splat/<run>/ on fal and in data/splat/<run>/ on the Mac:
  venue.splat   compact file for the browser (32 bytes per Gaussian, no view-dependent colour)
  venue.ply     full file (standard 3DGS layout, for SuperSplat and other viewers)
  stats.json    timings, Gaussian count, image quality on held-out frames, camera centres
  views/*.jpg   held-out frame | rendered splat, side by side
"""
import argparse
import os
import subprocess
import sys
import time
from pathlib import Path

import fal

ROOT = Path(__file__).resolve().parents[2]
REQUIREMENTS = [
    "torch==2.4.1",
    "torchvision==0.19.1",
    "gsplat @ https://github.com/nerfstudio-project/gsplat/releases/download/v1.5.3/gsplat-1.5.3%2Bpt24cu121-cp310-cp310-linux_x86_64.whl",
    "pycolmap==4.2.1",
    "opencv-python-headless==4.10.0.84",
    "scipy",
    "transformers==4.46.3",
    "numpy<2.3",
]
DEPTH_WEIGHT = 0.1          # relative inverse-depth error against the Depth Anything target
EXPOSURE_WEIGHT = 0.1       # keeps the exposure correction near zero, so the splat keeps the true colours


def train(run: str, steps: int, sh_degree: int, holdout_every: int) -> dict:
    """Runs on the fal runner."""
    import json
    import math
    import tarfile
    from concurrent.futures import ThreadPoolExecutor

    import cv2
    import numpy as np
    import pycolmap
    import torch
    import torch.nn.functional as F
    from gsplat import rasterization
    from gsplat.strategy import DefaultStrategy
    from scipy.spatial import cKDTree

    t_start = time.time()
    device = torch.device("cuda")
    work, out = Path("/tmp/venue"), Path("/data/venue/splat") / run
    (out / "views").mkdir(parents=True, exist_ok=True)
    for name in ("model.tar", "frames.tar"):
        with tarfile.open(f"/data/venue/{name}") as tar:
            tar.extractall(work)
    print(f"[splat] unpacked in {time.time() - t_start:.0f} s on {torch.cuda.get_device_name()}", flush=True)

    # ------------------------------------------------------------ cameras and pictures
    model = pycolmap.Reconstruction(str(work / "model"))
    images = sorted((i for i in model.images.values() if i.has_pose), key=lambda i: i.name)
    # Each video starts and ends on the Mac screen (clock match), filmed from about 30 cm. Those frames would
    # put a small copy of the screen into the venue, so frames whose map points are much closer than usual are left out.
    depth = {}
    for image in images:
        pose = image.cam_from_world()
        xyz = np.array([model.points3D[p.point3D_id].xyz for p in image.points2D if p.has_point3D()])
        depth[image.image_id] = np.median((xyz @ pose.rotation.matrix().T + pose.translation)[:, 2])
    typical = np.median(list(depth.values()))
    close = [i.name for i in images if depth[i.image_id] < 0.15 * typical]
    images = [i for i in images if depth[i.image_id] >= 0.15 * typical]
    print(f"[splat] left out {len(close)} close-up frames (Mac screen), for example {close[:3]}", flush=True)
    holdout = set(range(0, len(images), holdout_every))
    # A portrait frame turns 90 degrees clockwise after undistortion: pixel (u, v) goes to (h - 1 - v, u), so the
    # camera axes become x' = -y, y' = x. QUARTER applies that turn to the camera pose.
    QUARTER = np.array([[0, -1, 0, 0], [1, 0, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]], dtype=float)
    viewmats, Ks, maps, forwards, portrait = [], [], {}, [], set()
    for image in images:
        camera = model.cameras[image.camera_id]
        f, cx, cy, k = camera.params
        K = np.array([[f, 0, cx], [0, f, cy], [0, 0, 1]])
        if camera.camera_id not in maps:     # SIMPLE_RADIAL k equals the OpenCV k1 term
            maps[camera.camera_id] = cv2.initUndistortRectifyMap(K, np.array([k, 0, 0, 0]), None, K,
                                                                  (camera.width, camera.height), cv2.CV_32FC1)
        pose = image.cam_from_world()
        view = np.eye(4)
        view[:3, :3], view[:3, 3] = pose.rotation.matrix(), pose.translation
        if camera.height > camera.width:
            portrait.add(camera.camera_id)
            K = np.array([[f, 0, camera.height - 1 - cy], [0, f, cx], [0, 0, 1]])
            view = QUARTER @ view
        viewmats.append(view)
        forwards.append(view[2, :3])        # the camera z axis (viewing direction) in map coordinates
        Ks.append(K)
    map_views = np.array(viewmats)          # cam_from_world in map units, after the portrait turn: for the depth fit
    # Train in a normalised world (cameras around the origin, farthest camera at distance 1), as gsplat's own
    # trainer does: its learning rates and size thresholds assume that size. The export goes back to map coordinates.
    viewmats = np.array(viewmats)
    centres = -np.einsum("nji,nj->ni", viewmats[:, :3, :3], viewmats[:, :3, 3])     # -R^T t
    middle = centres.mean(0)
    size = np.linalg.norm(centres - middle, axis=1).max()
    viewmats[:, :3, 3] = (np.einsum("nij,j->ni", viewmats[:, :3, :3], middle) + viewmats[:, :3, 3]) / size
    viewmats = torch.tensor(viewmats, dtype=torch.float32, device=device)
    Ks = torch.tensor(np.array(Ks), dtype=torch.float32, device=device)
    sizes = {tuple(sorted((model.cameras[i.camera_id].width, model.cameras[i.camera_id].height), reverse=True))
             for i in images}
    if len(sizes) != 1:
        raise SystemExit(f"training needs one picture size, the model has {sizes}")
    width, height = sizes.pop()

    def load(image) -> np.ndarray:
        picture = cv2.imread(str(work / image.name))[:, :, ::-1]
        picture = cv2.remap(np.ascontiguousarray(picture), *maps[image.camera_id], cv2.INTER_LINEAR)
        return cv2.rotate(picture, cv2.ROTATE_90_CLOCKWISE) if image.camera_id in portrait else picture

    with ThreadPoolExecutor(16) as pool:
        pictures = torch.from_numpy(np.stack(list(pool.map(load, images)))).to(device)   # [N, H, W, 3] uint8
    print(f"[splat] {len(images)} pictures {width} x {height} loaded, {len(holdout)} held out: "
          f"{time.time() - t_start:.0f} s", flush=True)

    # ------------------------------------------------------------ people masks
    # People moved during the walks. Pixels of a person are left out of the loss, so no ghosts appear.
    from torchvision.models.detection import MaskRCNN_ResNet50_FPN_V2_Weights, maskrcnn_resnet50_fpn_v2
    detector = maskrcnn_resnet50_fpn_v2(weights=MaskRCNN_ResNet50_FPN_V2_Weights.DEFAULT).to(device).eval()
    keep = torch.ones(len(images), height, width, dtype=torch.bool, device=device)
    with torch.no_grad():
        for start in range(0, len(images), 16):
            batch = pictures[start:start + 16].permute(0, 3, 1, 2).float() / 255
            for n, found in enumerate(detector(list(batch))):
                person = (found["labels"] == 1) & (found["scores"] > 0.5)
                if person.any():
                    mask = (found["masks"][person, 0] > 0.5).any(dim=0).float()
                    mask = F.max_pool2d(mask[None, None], 31, stride=1, padding=15)[0, 0] > 0   # grow by 15 px
                    keep[start + n] = ~mask
    del detector
    torch.cuda.empty_cache()
    masked = 1 - keep.float().mean().item()
    print(f"[splat] people masks: {masked * 100:.1f} % of all pixels left out: {time.time() - t_start:.0f} s", flush=True)

    # ------------------------------------------------------------ depth targets
    # Floaters sit in front of the true surface. A dense depth target per frame shows where that surface is.
    # Depth Anything gives relative inverse depth; a scale and shift per frame, fitted to the inverse depth of the
    # COLMAP points that frame sees, put it in the units of the normalised world.
    from transformers import AutoModelForDepthEstimation
    depth_model = AutoModelForDepthEstimation.from_pretrained(
        "depth-anything/Depth-Anything-V2-Base-hf", cache_dir="/data/venue/hf").to(device).half().eval()
    imagenet = (torch.tensor([0.485, 0.456, 0.406], device=device).view(1, 3, 1, 1),
                torch.tensor([0.229, 0.224, 0.225], device=device).view(1, 3, 1, 1))
    target = torch.zeros(len(images), height, width, dtype=torch.float16, device=device)    # inverse depth
    target_scale = torch.zeros(len(images), device=device)        # median target per frame; 0: no target
    fit_errors = []                                                # median relative error of the fit, per frame
    with torch.no_grad():
        for start in range(0, len(images), 16):
            batch = pictures[start:start + 16].permute(0, 3, 1, 2).float() / 255
            batch = (F.interpolate(batch, size=(518, 924), mode="bilinear") - imagenet[0]) / imagenet[1]  # 14 px patches
            relative = depth_model(pixel_values=batch.half()).predicted_depth.float()
            relative = F.interpolate(relative[:, None], size=(height, width), mode="bilinear")[:, 0]
            for n, index in enumerate(range(start, start + len(relative))):
                image = images[index]
                xyz = np.array([model.points3D[p.point3D_id].xyz for p in image.points2D if p.has_point3D()])
                if len(xyz) < 50:
                    continue
                camera_xyz = xyz @ map_views[index, :3, :3].T + map_views[index, :3, 3]
                uv = camera_xyz @ Ks[index].cpu().numpy().T
                z = camera_xyz[:, 2]
                u, v = (uv[:, 0] / z).round().astype(int), (uv[:, 1] / z).round().astype(int)
                inside = (z > 0) & (u >= 0) & (u < width) & (v >= 0) & (v < height)
                inside[inside] &= keep[index].cpu().numpy()[v[inside], u[inside]]
                if inside.sum() < 50:
                    continue
                mono = relative[n].cpu().numpy()[v[inside], u[inside]]
                sparse = size / z[inside]                                     # inverse depth, normalised world
                use = np.ones(len(mono), dtype=bool)
                for _ in range(2):      # fit, then refit without the worst fifth
                    a, b = np.polyfit(mono[use], sparse[use], 1)
                    error = np.abs(a * mono + b - sparse)
                    use = error <= np.quantile(error, 0.8)
                if a <= 0:
                    continue
                aligned = (a * relative[n] + b).clamp(0.2, 50)
                target[index] = aligned.half()
                target_scale[index] = aligned[keep[index]].median()
                fit_errors.append(float(np.median(error[use] / sparse[use])))
    del depth_model
    torch.cuda.empty_cache()
    depth_frames = int((target_scale > 0).sum())
    print(f"[splat] depth targets for {depth_frames} of {len(images)} frames, median fit error "
          f"{np.median(fit_errors) * 100:.0f} % of the inverse depth: {time.time() - t_start:.0f} s", flush=True)

    # ------------------------------------------------------------ exposure knots
    # One knot every 10 frames of a loop; a frame interpolates its two knots. Each knot sees about 50 training
    # steps, so it can learn; a free correction per frame would see only about 5 in 7,000 steps.
    position, knot, weight, total = {}, [], [], 0
    for index, image in enumerate(images):
        folder = str(Path(image.name).parent)
        if folder not in position:
            frames = sum(str(Path(i.name).parent) == folder for i in images)
            position[folder] = [total, 0]
            total += frames // 10 + 2
        base, j = position[folder]
        knot.append(base + j // 10)
        weight.append(j % 10 / 10)
        position[folder][1] += 1
    knot = torch.tensor(knot, device=device)
    weight = torch.tensor(weight, device=device)
    exposure = torch.nn.Embedding(total, 6, sparse=True).to(device)     # log gain RGB, bias RGB
    torch.nn.init.zeros_(exposure.weight)
    exposure_optimizer = torch.optim.SparseAdam(exposure.parameters(), lr=1e-2)

    def corrected(index: int, image: torch.Tensor) -> tuple[torch.Tensor, torch.Tensor]:
        rows = exposure(knot[index:index + 1] + torch.tensor([0, 1], device=device))
        e = (1 - weight[index]) * rows[0] + weight[index] * rows[1]
        return image * torch.exp(e[:3]) + e[3:], e

    # ------------------------------------------------------------ Gaussians from the map points
    xyz = ((np.array([p.xyz for p in model.points3D.values()]) - middle) / size).astype(np.float32)
    rgb = np.array([p.color for p in model.points3D.values()], dtype=np.float32) / 255
    distances, _ = cKDTree(xyz).query(xyz, k=4)
    scene_scale = 1.1
    SH0 = 0.28209479177387814
    n = len(xyz)
    params = torch.nn.ParameterDict({
        "means": torch.tensor(xyz),
        "scales": torch.log(torch.tensor(distances[:, 1:].mean(1) + 1e-7, dtype=torch.float32)).unsqueeze(1).repeat(1, 3),
        "quats": torch.rand(n, 4),
        "opacities": torch.logit(torch.full((n,), 0.1)),
        "sh0": ((torch.tensor(rgb) - 0.5) / SH0).unsqueeze(1),
        "shN": torch.zeros(n, (sh_degree + 1) ** 2 - 1, 3),
    }).to(device)
    rates = {"means": 1.6e-4 * scene_scale, "scales": 5e-3, "quats": 1e-3, "opacities": 5e-2, "sh0": 2.5e-3, "shN": 2.5e-3 / 20}
    optimizers = {k: torch.optim.Adam([{"params": params[k], "lr": rate, "name": k}], eps=1e-15) for k, rate in rates.items()}
    means_decay = torch.optim.lr_scheduler.ExponentialLR(optimizers["means"], gamma=0.01 ** (1 / steps))
    # Classic 3DGS densification: split and clone where the screen-space gradient is large; prune large or transparent
    # Gaussians. MCMC densification lost almost all Gaussians on this walk (12 dB), so it is not used.
    # The walk has about 1,500 pictures, so most Gaussians keep large gradients and densification never settles:
    # densifying until step 15,000 grew 13 M Gaussians full of floaters (11.7 dB). Stopping at step 4,000 keeps
    # about 2.4 M Gaussians (16.3 dB after 7,000 steps). Training on to 30,000 steps grows floaters in front of the
    # cameras (14.3 dB), so 7,000 steps is the default.
    strategy = DefaultStrategy(refine_stop_iter=min(steps // 2, 4000), refine_scale2d_stop_iter=min(steps // 2, 4000))
    state = strategy.initialize_state(scene_scale=scene_scale)
    strategy.check_sanity(params, optimizers)

    window = torch.exp(-((torch.arange(11, device=device) - 5) ** 2) / (2 * 1.5 ** 2))
    window = (window[:, None] * window[None, :] / window.sum() ** 2).expand(3, 1, 11, 11)

    def ssim_map(a: torch.Tensor, b: torch.Tensor) -> torch.Tensor:     # [3, H, W] each
        def blur(x: torch.Tensor) -> torch.Tensor:
            return F.conv2d(x[None], window, padding=5, groups=3)[0]

        mu_a, mu_b = blur(a), blur(b)
        var_a, var_b, cov = blur(a * a) - mu_a ** 2, blur(b * b) - mu_b ** 2, blur(a * b) - mu_a * mu_b
        return ((2 * mu_a * mu_b + 1e-4) * (2 * cov + 9e-4)) / ((mu_a ** 2 + mu_b ** 2 + 1e-4) * (var_a + var_b + 9e-4))

    def render(index: int, degree: int):
        image, _, info = rasterization(params["means"], params["quats"], torch.exp(params["scales"]),
                                       torch.sigmoid(params["opacities"]), torch.cat([params["sh0"], params["shN"]], 1),
                                       viewmats[index:index + 1], Ks[index:index + 1], width, height,
                                       sh_degree=degree, packed=False, render_mode="RGB+ED")
        return image[0, ..., :3], image[0, ..., 3], info     # colour [H, W, 3], expected depth [H, W]

    def held_out(degree: int, views: bool = False) -> tuple[list[float], list[float]]:
        """PSNR on the held-out frames, people left out: with the exposure of the neighbours, and raw.
        views: save truth | raw render pairs (the raw colours are the ones the viewer shows)."""
        with_exposure, raw = [], []

        def psnr(a: torch.Tensor, b: torch.Tensor, index: int) -> float:
            return -10 * math.log10(((a - b) ** 2)[keep[index]].mean().item())

        with torch.no_grad():
            for k, index in enumerate(sorted(holdout)):
                rendered = render(index, degree)[0]
                truth = pictures[index].float() / 255
                raw.append(psnr(rendered.clamp(0, 1), truth, index))
                with_exposure.append(psnr(corrected(index, rendered)[0].clamp(0, 1), truth, index))
                if views and k % max(1, len(holdout) // 8) == 0:
                    pair = torch.cat([truth, rendered.clamp(0, 1)], 1).mul(255).byte().cpu().numpy()[:, :, ::-1]
                    name = Path(images[index].name)
                    cv2.imwrite(str(out / "views" / f"{name.parent.name}-{name.stem}.jpg"), pair, [cv2.IMWRITE_JPEG_QUALITY, 85])
        return with_exposure, raw

    train_ids = [i for i in range(len(images)) if i not in holdout]
    order = torch.randperm(len(train_ids)).tolist()
    t_train = time.time()
    for step in range(steps):
        index = train_ids[order[step % len(order)]]
        if step % len(order) == len(order) - 1:
            order = torch.randperm(len(train_ids)).tolist()
        rendered, depth, info = render(index, min(step // 1000, sh_degree))
        rendered, e = corrected(index, rendered)
        truth = pictures[index].float() / 255
        valid = keep[index].float()[..., None]
        count = valid.sum() * 3 + 1
        l1 = ((rendered - truth).abs() * valid).sum() / count
        ssim = (ssim_map(rendered.permute(2, 0, 1), truth.permute(2, 0, 1)).permute(1, 2, 0) * valid).sum() / count
        loss = 0.8 * l1 + 0.2 * (1 - ssim) + EXPOSURE_WEIGHT * (e ** 2).sum()
        if target_scale[index] > 0:     # relative error of the rendered inverse depth
            error = (1 / depth.clamp(min=1e-3) - target[index].float()).abs() / target_scale[index]
            loss = loss + DEPTH_WEIGHT * (error * valid[..., 0]).sum() / (valid.sum() + 1)
        strategy.step_pre_backward(params, optimizers, state, step, info)
        loss.backward()
        for optimizer in [*optimizers.values(), exposure_optimizer]:
            optimizer.step()
            optimizer.zero_grad(set_to_none=True)
        means_decay.step()
        strategy.step_post_backward(params, optimizers, state, step, info, packed=False)
        if step % 500 == 0 or step == steps - 1:
            rate = (step + 1) / (time.time() - t_train)
            print(f"[splat] step {step:6d}/{steps}  loss {loss.item():.4f}  Gaussians {len(params['means']):,}  "
                  f"{rate:.1f} steps/s  {time.time() - t_start:.0f} s", flush=True)
        if step % 5000 == 4999:
            corrected_psnrs, raw_psnrs = held_out(min(step // 1000, sh_degree))
            print(f"[splat] step {step + 1}: held-out PSNR {np.mean(corrected_psnrs):.2f} dB with exposure, "
                  f"{np.mean(raw_psnrs):.2f} dB raw", flush=True)
    train_seconds = time.time() - t_train

    # ------------------------------------------------------------ quality on held-out frames
    psnrs, raw_psnrs = held_out(sh_degree, views=True)

    # ------------------------------------------------------------ export
    with torch.no_grad():
        alive = torch.sigmoid(params["opacities"]) > 0.005
        means = params["means"][alive].cpu().numpy() * size + middle            # back to map coordinates
        scales = params["scales"][alive].cpu().numpy() + np.log(size)
        quats = F.normalize(params["quats"][alive], dim=1).cpu().numpy()
        opacities = params["opacities"][alive].cpu().numpy()
        sh0 = params["sh0"][alive].cpu().numpy()[:, 0]
        shN = params["shN"][alive].transpose(1, 2).reshape(int(alive.sum()), -1).cpu().numpy()
    count = len(means)
    fields = ["x", "y", "z", "nx", "ny", "nz", *[f"f_dc_{i}" for i in range(3)], *[f"f_rest_{i}" for i in range(shN.shape[1])],
              "opacity", *[f"scale_{i}" for i in range(3)], *[f"rot_{i}" for i in range(4)]]
    rows = np.concatenate([means, np.zeros_like(means), sh0, shN, opacities[:, None], scales, quats], 1).astype("<f4")
    header = "ply\nformat binary_little_endian 1.0\nelement vertex %d\n%send_header\n" % (
        count, "".join(f"property float {name}\n" for name in fields))
    with open(out / "venue.ply", "wb") as handle:
        handle.write(header.encode())
        handle.write(rows.tobytes())
    # .splat: position, linear scale, RGBA bytes, rotation bytes (w x y z), largest and most opaque first
    alpha = 1 / (1 + np.exp(-opacities))
    order = np.argsort(-np.exp(scales.sum(1)) * alpha)
    record = np.zeros(count, dtype=[("p", "<f4", 3), ("s", "<f4", 3), ("c", "u1", 4), ("r", "u1", 4)])
    record["p"], record["s"] = means[order], np.exp(scales[order])
    record["c"] = np.clip(np.concatenate([0.5 + SH0 * sh0, alpha[:, None]], 1)[order] * 255, 0, 255).astype(np.uint8)
    record["r"] = np.clip(quats[order] * 128 + 128, 0, 255).astype(np.uint8)
    (out / "venue.splat").write_bytes(record.tobytes())

    stats = {"run": run, "gpu": torch.cuda.get_device_name(), "pictures": len(images), "held_out": len(holdout),
             "steps": steps, "sh_degree": sh_degree, "gaussians": count,
             "people_masked_percent": round(masked * 100, 2), "scene_scale": scene_scale,
             "psnr_held_out_mean": float(np.mean(psnrs)), "psnr_held_out_median": float(np.median(psnrs)),
             "psnr_held_out_raw_mean": float(np.mean(raw_psnrs)), "depth_target_frames": depth_frames,
             "train_seconds": round(train_seconds), "total_seconds": round(time.time() - t_start),
             "camera_centres": np.round(centres, 4).tolist(),
             "camera_forward": np.round(forwards, 4).tolist(),
             "camera_fov_vertical_deg": round(float(np.degrees(2 * np.arctan(height / 2 / Ks[0, 1, 1].item()))), 2),
             "camera_folders": [str(Path(i.name).parent) for i in images]}
    (out / "stats.json").write_text(json.dumps(stats))
    print(f"[splat] {count:,} Gaussians, held-out PSNR {stats['psnr_held_out_mean']:.2f} dB with exposure, "
          f"{stats['psnr_held_out_raw_mean']:.2f} dB raw, "
          f"training {train_seconds / 60:.1f} min, total {stats['total_seconds'] / 60:.1f} min", flush=True)
    return {k: v for k, v in stats.items() if not k.startswith("camera_")}


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--smoke", action="store_true", help="300 steps: checks the setup")
    parser.add_argument("--steps", type=int, default=7_000)
    parser.add_argument("--sh-degree", type=int, default=3)
    a = parser.parse_args()
    for line in (ROOT / ".env").read_text().splitlines():
        key, _, value = line.partition("=")
        if key.strip() and value:
            os.environ.setdefault(key.strip(), value.strip().strip('"'))
    run = time.strftime("%m%d-%H%M") + ("-smoke" if a.smoke else "")
    steps = 300 if a.smoke else a.steps

    remote = fal.function("virtualenv", requirements=REQUIREMENTS, python_version="3.10", machine_type="GPU-H100",
                          keep_alive=10, request_timeout=4 * 3600, startup_timeout=1800)(train)
    started = time.time()
    print(f"[fal] run {run}: {steps} steps", flush=True)
    result = remote(run, steps, a.sh_degree, 50)
    minutes = (time.time() - started) / 60
    print(f"[fal] done in {minutes:.1f} min (runner time, about ${minutes / 60 * 4.5:.2f} at the H100 list price)")
    print(result)
    local = ROOT / "data" / "splat"
    local.mkdir(parents=True, exist_ok=True)
    subprocess.run([sys.executable, "-m", "fal", "files", "download", f"/data/venue/splat/{run}", str(local)], check=True)
    print(f"[fal] downloaded to {local / run}")


if __name__ == "__main__":
    sys.exit(main())

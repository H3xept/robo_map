# /// script
# requires-python = ">=3.10"
# dependencies = ["numpy", "scipy"]
# ///
"""Build the files of the 3D view of the dashboard from a Gaussian splat of the venue.

  uv run robomap/mapping/splat_clean.py                  newest run in data/splat/
  uv run robomap/mapping/splat_clean.py --run 1205-0147  a given run

Writes data/venue3d/: scene.json (walls, taped points, walk poses, the map-to-metres transform), lower.splat and
upper.splat. The station serves these files at /api/venue3d/, and the 3D view of the dashboard (/venue3d) draws
them with the live positions on top.

The splat stays in COLMAP map coordinates; venue/floor.json turns it into plan metres, the same transform as the
live positions.

The walk saw the venue from 1.2 m only, so the splat looks right only near the walked path. The 3D view therefore
offers the walk view (the recorded camera poses, one by one), and this tool cleans the splat: no Gaussians outside
the plan, next to the camera path, or huge. Gaussians below the floor stay: they draw the reflections in the shiny
floor. The part above CEILING_CUT is a file of its own, so the view from above can hide it.
"""
import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

ROOT = Path(__file__).resolve().parents[2]      # the repository
VENUE = ROOT / "venue"                          # floor.json and plan.json
SPLATS = ROOT / "data" / "splat"                # one folder per run of fal_splat.py
OUT = ROOT / "data" / "venue3d"
CAMERA_HEIGHT = 1.2                             # metres above the floor in walk A, as in view3d.py
RECORD = np.dtype([("p", "<f4", 3), ("s", "<f4", 3), ("c", "u1", 4), ("r", "u1", 4)])     # one .splat Gaussian
NEAR_CAMERA = 0.35      # m: haze that only one frame needs (18 % of the Gaussians without depth targets, 1.5 % with)
MAX_SIZE = 0.5          # m: larger Gaussians are blobs in places that no frame saw well
PLAN_MARGIN = 1.0       # m around the plan walls
CEILING_CUT = 2.6       # m above the floor: the view from above hides what is higher


def build(run: Path) -> tuple[dict, bytes, bytes]:
    """The scene (plan, taped points, walk poses, map-to-metres transform) and the cleaned splat: below and above
    CEILING_CUT."""
    frame = json.loads((VENUE / "floor.json").read_text())
    stats = json.loads((run / "stats.json").read_text())
    rotation, scale, offset = np.array(frame["rotation"]), frame["scale"], np.array(frame["offset"])
    track = scale * np.array(stats["camera_centres"]) @ rotation.T + offset
    floor = float(np.median(track[:, 2])) - CAMERA_HEIGHT     # the same floor as view3d.py
    offset[2] -= floor
    track[:, 2] -= floor
    matrix = np.c_[scale * rotation, offset].ravel().tolist()
    walls = np.array(json.loads((VENUE / "plan.json").read_text())["walls"]).reshape(-1, 4)

    gaussians = np.fromfile(run / "venue.splat", dtype=RECORD)
    xyz = scale * gaussians["p"] @ rotation.T + offset
    low, high = walls.reshape(-1, 2).min(0) - PLAN_MARGIN, walls.reshape(-1, 2).max(0) + PLAN_MARGIN
    near = cKDTree(track).query(xyz, distance_upper_bound=NEAR_CAMERA)[0] < NEAR_CAMERA
    keep = ((xyz[:, :2] >= low).all(1) & (xyz[:, :2] <= high).all(1) & ~near
            & (gaussians["s"].max(1) * scale <= MAX_SIZE))
    below = xyz[:, 2] < CEILING_CUT
    lower, upper = gaussians[keep & below].tobytes(), gaussians[keep & ~below].tobytes()

    def directions(name: str) -> list[float]:
        return np.round(np.array(stats[name]) @ rotation.T, 4).ravel().tolist()

    size = len(lower) + len(upper)
    scene = {"run": run.name, "gaussians": size // RECORD.itemsize, "megabytes": round(size / 1e6),
             "matrix": [*matrix, 0, 0, 0, 1], "eye": CAMERA_HEIGHT,
             "centre": np.round(track[:, :2].mean(0), 2).tolist(),
             "walls": np.unique(np.round(walls, 2), axis=0).tolist(),
             "stops": [{"point": s["point"], "xy": s["xy"]} for s in frame["stops"]],
             "walk": {"p": np.round(track, 3).ravel().tolist(), "f": directions("camera_forward"),
                      "fov": stats["camera_fov_vertical_deg"],
                      "folder": [Path(f).name for f in stats["camera_folders"]]}}
    return scene, lower, upper


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--run", help="folder name in data/splat (default: the newest full run)")
    a = parser.parse_args()
    runs = sorted((p for p in SPLATS.glob("*") if (p / "venue.splat").exists()),
                  key=lambda p: (not p.name.endswith("-smoke"), p.name))
    run = SPLATS / a.run if a.run else (runs[-1] if runs else None)
    if run is None or not (run / "venue.splat").exists():
        raise SystemExit("no splat found in data/splat/: run robomap/mapping/fal_splat.py first")
    scene, lower, upper = build(run)
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / "scene.json").write_text(json.dumps(scene))
    (OUT / "lower.splat").write_bytes(lower)
    (OUT / "upper.splat").write_bytes(upper)
    print(f"[splat] {run.name}: {scene['gaussians']:,} Gaussians, {scene['megabytes']} MB -> data/venue3d/. "
          "Open the 3D view of the dashboard: http://127.0.0.1:8780/venue3d")


if __name__ == "__main__":
    main()

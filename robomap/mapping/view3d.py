"""3D viewer page of the map. Runs on the Halo inside ~/venue-loc/.venv.

  python -m robomap.mapping.view3d --root ~/venue-loc/m1      reads out/model and out/floor.json, writes out/map-3d.html

The page holds the map points, the walks, the taped points and the floor plan, all in metres with z up.
It loads three.js from the internet.
"""
import argparse
import base64
import json
from pathlib import Path

import numpy as np
import pycolmap

CAMERA_HEIGHT = 1.2     # metres above the floor in walk A

PAGE = """<!doctype html><meta charset=utf-8><title>Venue map in 3D</title>
<style>
html,body{margin:0;height:100%;background:#0b0f14;color:#cbd5e1;font:14px system-ui}
canvas{display:block}
#info{position:fixed;left:14px;top:12px;line-height:1.6;background:#0b0f14cc;padding:8px 12px;border-radius:8px}
#info b{color:#fff} .key{display:inline-block;width:18px;height:3px;vertical-align:middle;margin-right:6px}
</style>
<div id=info><b>Venue map in 3D</b> &middot; __COUNT__ points<br>
Drag: turn &middot; right drag: move &middot; wheel: zoom<br>
__LEGEND__<span class=key style="background:#f59e0b"></span>taped point<br>
<label>Point size <input id=size type=range min=0.02 max=0.3 step=0.01 value=0.08></label></div>
<script type="importmap">{"imports":{"three":"https://cdn.jsdelivr.net/npm/three@0.160.0/build/three.module.js",
"three/addons/":"https://cdn.jsdelivr.net/npm/three@0.160.0/examples/jsm/"}}</script>
<script type="module">
import * as THREE from 'three';
import {OrbitControls} from 'three/addons/controls/OrbitControls.js';
const data = __DATA__;
const buffer = async text => (await fetch('data:application/octet-stream;base64,' + text)).arrayBuffer();

THREE.ColorManagement.enabled = false;          // the point colours are the pixel colours of the videos
THREE.Object3D.DEFAULT_UP.set(0, 0, 1);
const renderer = new THREE.WebGLRenderer({antialias: true});
renderer.outputColorSpace = THREE.LinearSRGBColorSpace;
renderer.setPixelRatio(devicePixelRatio);
document.body.appendChild(renderer.domElement);
const scene = new THREE.Scene();
const camera = new THREE.PerspectiveCamera(55, 1, 0.1, 500);
const [cx, cy] = data.centre;
camera.position.set(cx, cy - 45, 35);
const controls = new OrbitControls(camera, renderer.domElement);
controls.target.set(cx, cy, 0);

const cloud = new THREE.BufferGeometry();
cloud.setAttribute('position', new THREE.BufferAttribute(new Float32Array(await buffer(data.points)), 3));
cloud.setAttribute('color', new THREE.BufferAttribute(new Uint8Array(await buffer(data.colours)), 3, true));
const material = new THREE.PointsMaterial({size: 0.08, vertexColors: true});
scene.add(new THREE.Points(cloud, material));
document.getElementById('size').oninput = event => { material.size = +event.target.value; };

const line = (xyz, colour, segments) => {
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute('position', new THREE.BufferAttribute(new Float32Array(xyz), 3));
  const Kind = segments ? THREE.LineSegments : THREE.Line;
  scene.add(new Kind(geometry, new THREE.LineBasicMaterial({color: colour})));
};
line(data.walls.flatMap(([x1, y1, x2, y2]) => [x1, y1, 0, x2, y2, 0]), 0x64748b, true);
for (const walk of data.walks) line(walk.xyz, walk.colour, false);

for (const point of data.stops) {
  const ball = new THREE.Mesh(new THREE.SphereGeometry(0.3, 20, 12), new THREE.MeshBasicMaterial({color: 0xf59e0b}));
  ball.position.set(point.xy[0], point.xy[1], 0.15);
  scene.add(ball);
  const canvas = Object.assign(document.createElement('canvas'), {width: 128, height: 128});
  const pen = canvas.getContext('2d');
  pen.font = 'bold 84px system-ui'; pen.textAlign = 'center'; pen.textBaseline = 'middle';
  pen.fillStyle = '#fff'; pen.fillText(point.point, 64, 68);
  const label = new THREE.Sprite(new THREE.SpriteMaterial({map: new THREE.CanvasTexture(canvas), depthTest: false}));
  label.position.set(point.xy[0], point.xy[1], 1.6);
  label.scale.set(1.6, 1.6, 1);
  scene.add(label);
}

const resize = () => {
  renderer.setSize(innerWidth, innerHeight);
  camera.aspect = innerWidth / innerHeight;
  camera.updateProjectionMatrix();
};
addEventListener('resize', resize);
resize();
renderer.setAnimationLoop(() => { controls.update(); renderer.render(scene, camera); });
</script>
"""

COLOURS = ["#3b82f6", "#10b981", "#e879f9", "#f43f5e"]


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--root", default="~/venue-loc/m1")
    a = parser.parse_args()
    root = Path(a.root).expanduser()
    out = root / "out"
    frame = json.loads((out / "floor.json").read_text())
    model = pycolmap.Reconstruction(out / "model")
    rotation, scale, offset = np.array(frame["rotation"]), frame["scale"], np.array(frame["offset"])

    def metres(xyz: np.ndarray) -> np.ndarray:
        return scale * (rotation @ xyz.T).T + offset

    placed = sorted((i for i in model.images.values() if i.has_pose), key=lambda i: i.name)
    track = metres(np.array([i.projection_center() for i in placed]))
    floor = np.median(track[:, 2]) - CAMERA_HEIGHT
    track[:, 2] -= floor
    folders = sorted({str(Path(i.name).parent) for i in placed})
    walks = [{"name": Path(folder).name, "colour": COLOURS[k % len(COLOURS)],
              "xyz": np.round(track[[str(Path(i.name).parent) == folder for i in placed]], 3).ravel().tolist()}
             for k, folder in enumerate(folders)]

    points = metres(np.array([p.xyz for p in model.points3D.values()]))
    points[:, 2] -= floor
    colours = np.array([p.color for p in model.points3D.values()], dtype=np.uint8)
    low, high = track[:, :2].min(axis=0) - 15, track[:, :2].max(axis=0) + 15     # stray points far outside the venue
    keep = np.all((points[:, :2] > low) & (points[:, :2] < high), axis=1) & (points[:, 2] > -1) & (points[:, 2] < 15)
    plan = frame.get("plan")
    walls = np.array(json.loads((root / plan["file"]).read_text())["walls"]).reshape(-1, 4).tolist() if plan else []

    data = {"points": base64.b64encode(points[keep].astype("<f4").tobytes()).decode(),
            "colours": base64.b64encode(colours[keep].tobytes()).decode(),
            "centre": track[:, :2].mean(axis=0).round(2).tolist(), "walks": walks, "walls": walls,
            "stops": [{"point": s["point"], "xy": s["xy"]} for s in frame["stops"]]}
    legend = "".join(f'<span class=key style="background:{w["colour"]}"></span>walk {w["name"]}<br>' for w in walks)
    page = (PAGE.replace("__DATA__", json.dumps(data)).replace("__COUNT__", f"{int(keep.sum()):,}")
            .replace("__LEGEND__", legend))
    (out / "map-3d.html").write_text(page)
    print(f"[view3d] out/map-3d.html: {int(keep.sum())} of {len(points)} points, {len(walks)} walks, "
          f"{len(walls)} wall lines, floor at z = 0")


if __name__ == "__main__":
    main()

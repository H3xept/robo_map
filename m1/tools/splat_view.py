# /// script
# requires-python = ">=3.10"
# dependencies = ["numpy", "scipy"]
# ///
"""3D page of the venue: the Gaussian splat, the floor plan walls, the taped points and the live camera dots.

  uv run m1/tools/splat_view.py                  newest run in m1/out/splat/, page on http://127.0.0.1:8781/
  uv run m1/tools/splat_view.py --run 1205-0147  a given run

The live dots come from the live map (live.py, http://127.0.0.1:8780). This server forwards its event stream, so
the page works with or without the live map. Without it, the page shows the splat and the plan only.
The splat stays in COLMAP map coordinates; floor.json turns it into plan metres, the same transform as the live
positions. The page loads three.js and Spark (the splat renderer) from the internet.

The walk saw the venue from 1.2 m only, so the splat looks right only near the walked path. The page therefore
offers the walk view (the recorded camera poses, one by one) and serves a cleaned splat: no Gaussians outside the
plan, next to the camera path, or huge. Gaussians below the floor stay: they draw the reflections in the shiny
floor. The part above CEILING_CUT loads separately, so the view from above can hide it.
"""
import argparse
import json
import urllib.error
import urllib.request
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

ROOT = Path(__file__).resolve().parents[1]      # the m1 folder
CAMERA_HEIGHT = 1.2                             # metres above the floor in walk A, as in view3d.py
RECORD = np.dtype([("p", "<f4", 3), ("s", "<f4", 3), ("c", "u1", 4), ("r", "u1", 4)])     # one .splat Gaussian
NEAR_CAMERA = 0.35      # m: haze that only one frame needs (18 % of the Gaussians without depth targets, 1.5 % with)
MAX_SIZE = 0.5          # m: larger Gaussians are blobs in places that no frame saw well
PLAN_MARGIN = 1.0       # m around the plan walls
CEILING_CUT = 2.6       # m above the floor: the view from above hides what is higher

PAGE = """<!doctype html><meta charset=utf-8><title>Venue splat</title>
<style>
html,body{margin:0;height:100%;background:#0b0f14;color:#cbd5e1;font:14px system-ui;overflow:hidden}
#info{position:fixed;left:14px;top:12px;line-height:1.7;background:#0b0f14d0;padding:8px 12px;border-radius:8px;max-width:330px}
#info b{color:#fff} button{font:13px system-ui;margin:2px 4px 2px 0}
#live{margin-top:4px} .dot{display:inline-block;width:10px;height:10px;border-radius:50%;margin-right:6px}
</style>
<div id=info><b>Venue splat</b> &middot; __COUNT__ Gaussians<br>
Drag: turn &middot; right drag: move &middot; wheel: zoom<br>
<label><input id=walls type=checkbox checked> plan walls</label>
<label><input id=points type=checkbox checked> taped points</label>
<label><input id=splat type=checkbox checked> splat</label>
<label><input id=ceiling type=checkbox> ceiling</label><br>
<button id=top>View from above</button><button id=walk>Walk view</button>
<div id=walkbar hidden><input id=step type=range min=0 value=0 style="width:100%"><br>
<button id=play>Play</button> <span id=where></span></div>
<div id=loading>Loading the splat (__MB__ MB)...</div>
<div id=live>Live map: connecting...</div></div>
<script type="importmap">{"imports":{"three":"https://cdn.jsdelivr.net/npm/three@0.180.0/build/three.module.js",
"three/addons/":"https://cdn.jsdelivr.net/npm/three@0.180.0/examples/jsm/",
"@sparkjsdev/spark":"https://sparkjs.dev/releases/spark/2.4.0/spark.module.js"}}</script>
<script type="module">
import * as THREE from 'three';
import {OrbitControls} from 'three/addons/controls/OrbitControls.js';
import {SparkRenderer, SplatMesh} from '@sparkjsdev/spark';
const data = __DATA__;
const $ = id => document.getElementById(id);

THREE.Object3D.DEFAULT_UP.set(0, 0, 1);         // plan metres, z up, floor at z = 0
const renderer = new THREE.WebGLRenderer({antialias: false});
renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
document.body.appendChild(renderer.domElement);
const scene = new THREE.Scene();
scene.add(new SparkRenderer({renderer}));
const camera = new THREE.PerspectiveCamera(60, 1, 0.05, 500);
const controls = new OrbitControls(camera, renderer.domElement);
const [cx, cy] = data.centre;

const meshes = ['lower', 'upper'].map(part => {
  const mesh = new SplatMesh({url: part + '.splat', onLoad: () => { if (part === 'lower') $('loading').hidden = true; }});
  mesh.matrixAutoUpdate = false;
  mesh.matrix.set(...data.matrix);              // COLMAP map -> plan metres
  scene.add(mesh);
  return mesh;
});
const showSplat = () => {
  meshes[0].visible = $('splat').checked;
  meshes[1].visible = $('splat').checked && $('ceiling').checked;
};
$('splat').onchange = $('ceiling').onchange = showSplat;

let playing = null;
const stop = () => { clearInterval(playing); playing = null; $('play').textContent = 'Play'; };
const fromAbove = () => {
  stop();
  $('walkbar').hidden = true;
  $('ceiling').checked = false;
  taped.visible = $('points').checked = true;
  showSplat();
  camera.fov = 60;
  camera.updateProjectionMatrix();
  camera.position.set(cx, cy - 1, 55);
  controls.target.set(cx, cy, 0);
};
// walk view: the camera stands where a walk frame was taken and looks where that frame looked
const walkCount = data.walk.p.length / 3;
const pose = i => {
  const p = data.walk.p.slice(3 * i, 3 * i + 3), f = data.walk.f.slice(3 * i, 3 * i + 3);
  camera.position.set(...p);
  controls.target.set(p[0] + 0.3 * f[0], p[1] + 0.3 * f[1], p[2] + 0.3 * f[2]);
  $('where').textContent = `frame ${i + 1} of ${walkCount} (${data.walk.folder[i]})`;
};
$('step').max = walkCount - 1;
$('step').oninput = e => { stop(); pose(+e.target.value); };
$('play').onclick = () => {
  if (playing) return stop();
  $('play').textContent = 'Pause';
  playing = setInterval(() => {
    const i = (+$('step').value + 1) % walkCount;
    $('step').value = i;
    pose(i);
  }, 150);
};
// The walk filmed from 1.2 m, so the view from above shows the tops of things no frame saw: the walk view is the
// useful one and opens first. Its taped-point markers would block the picture, so it hides them.
const walkView = () => {
  $('walkbar').hidden = false;
  $('ceiling').checked = true;
  taped.visible = $('points').checked = false;
  showSplat();
  camera.fov = data.walk.fov;
  camera.updateProjectionMatrix();
  pose(+$('step').value);
};
$('top').onclick = fromAbove;
$('walk').onclick = walkView;

const walls = new THREE.BufferGeometry();
walls.setAttribute('position', new THREE.BufferAttribute(
  new Float32Array(data.walls.flatMap(([x1, y1, x2, y2]) => [x1, y1, 0.02, x2, y2, 0.02])), 3));
const wallLines = new THREE.LineSegments(walls, new THREE.LineBasicMaterial({color: 0x38bdf8, transparent: true, opacity: 0.6}));
scene.add(wallLines);
$('walls').onchange = e => { wallLines.visible = e.target.checked; };

const taped = new THREE.Group();
for (const point of data.stops) {
  const ball = new THREE.Mesh(new THREE.SphereGeometry(0.2, 16, 10), new THREE.MeshBasicMaterial({color: 0xf59e0b}));
  ball.position.set(point.xy[0], point.xy[1], 0.1);
  taped.add(ball);
  const canvas = Object.assign(document.createElement('canvas'), {width: 128, height: 128});
  const pen = canvas.getContext('2d');
  pen.font = 'bold 84px system-ui'; pen.textAlign = 'center'; pen.textBaseline = 'middle';
  pen.fillStyle = '#f59e0b'; pen.fillText(point.point, 64, 68);
  const label = new THREE.Sprite(new THREE.SpriteMaterial({map: new THREE.CanvasTexture(canvas), depthTest: false}));
  label.position.set(point.xy[0], point.xy[1], 0.9);
  taped.add(label);
}
scene.add(taped);
$('points').onchange = e => { taped.visible = e.target.checked; };
$('step').value = Math.min(300, walkCount - 1);     // the first frames of loop 1 look down at the floor by the Mac
walkView();

// live dots: one per camera name, grey when the newest picture has no position, trail of the last 60 s
const COLOURS = [0x3b82f6, 0x10b981, 0xe879f9, 0xf43f5e, 0xfacc15];
const GREY = 0x9ca3af, TRAIL_MS = 60000;
const cams = new Map();
function cam(name) {
  if (cams.has(name)) return cams.get(name);
  const colour = COLOURS[cams.size % COLOURS.length];
  const dot = new THREE.Mesh(new THREE.SphereGeometry(0.35, 20, 12), new THREE.MeshBasicMaterial({color: colour, depthTest: false}));
  const stem = new THREE.Mesh(new THREE.CylinderGeometry(0.04, 0.04, data.eye, 8),
                              new THREE.MeshBasicMaterial({color: colour, depthTest: false}));
  stem.rotation.x = Math.PI / 2;
  const trail = new THREE.Line(new THREE.BufferGeometry(), new THREE.LineBasicMaterial({color: colour, depthTest: false}));
  for (const thing of [dot, stem, trail]) { thing.renderOrder = 10; thing.visible = false; scene.add(thing); }
  const c = {name, colour, dot, stem, trail, fixes: [], lastSeq: -1, fix: false};
  cams.set(name, c);
  return c;
}
function apply(a) {
  if (!a.camera) return;
  const c = cam(a.camera);
  if (a.seq <= c.lastSeq) return;
  c.lastSeq = a.seq;
  c.fix = !!a.fix;
  if (a.fix && a.x != null && a.y != null) c.fixes.push({x: a.x, y: a.y, at: Date.now()});
}
function draw() {
  const now = Date.now();
  const rows = [];
  for (const c of cams.values()) {
    c.fixes = c.fixes.filter((p, i) => i === c.fixes.length - 1 || now - p.at < TRAIL_MS);
    const last = c.fixes[c.fixes.length - 1];
    if (!last) continue;
    c.dot.position.set(last.x, last.y, data.eye);
    c.stem.position.set(last.x, last.y, data.eye / 2);
    c.dot.material.color.setHex(c.fix ? c.colour : GREY);
    c.trail.geometry.setFromPoints(c.fixes.map(p => new THREE.Vector3(p.x, p.y, 0.05)));
    for (const thing of [c.dot, c.stem, c.trail]) thing.visible = true;
    const age = Math.round((now - last.at) / 1000);
    rows.push(`<span class=dot style="background:#${(c.fix ? c.colour : GREY).toString(16).padStart(6, '0')}"></span>` +
              `${c.name}${c.fix ? '' : ` &middot; no position for ${age} s`}`);
  }
  if (rows.length) $('live').innerHTML = 'Live map:<br>' + rows.join('<br>');
}
function connect() {
  const events = new EventSource('api/events');
  events.onopen = () => { if (!cams.size) $('live').textContent = 'Live map: connected, no camera yet'; };
  events.onmessage = event => {
    const m = JSON.parse(event.data);
    if (m.type === 'snapshot') (m.answers || []).forEach(apply);
    else if (m.type === 'answer') apply(m);
    draw();
  };
  events.onerror = () => {
    events.close();
    $('live').textContent = 'Live map: not running (start live.py to see the camera dots)';
    setTimeout(connect, 5000);
  };
}
connect();
setInterval(draw, 1000);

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


def build(run: Path) -> tuple[bytes, bytes, bytes]:
    """The page (plan, taped points, walk poses, map-to-metres transform) and the cleaned splat: below and above
    CEILING_CUT."""
    frame = json.loads((ROOT / "out" / "floor.json").read_text())
    stats = json.loads((run / "stats.json").read_text())
    rotation, scale, offset = np.array(frame["rotation"]), frame["scale"], np.array(frame["offset"])
    track = scale * np.array(stats["camera_centres"]) @ rotation.T + offset
    floor = float(np.median(track[:, 2])) - CAMERA_HEIGHT     # the same floor as view3d.py
    offset[2] -= floor
    track[:, 2] -= floor
    matrix = np.c_[scale * rotation, offset].ravel().tolist()
    walls = np.array(json.loads((ROOT / frame["plan"]["file"]).read_text())["walls"]).reshape(-1, 4)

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

    data = {"matrix": [*matrix, 0, 0, 0, 1], "eye": CAMERA_HEIGHT,
            "centre": np.round(track[:, :2].mean(0), 2).tolist(),
            "walls": np.round(walls, 3).tolist(),
            "stops": [{"point": s["point"], "xy": s["xy"]} for s in frame["stops"]],
            "walk": {"p": np.round(track, 3).ravel().tolist(), "f": directions("camera_forward"),
                     "fov": stats["camera_fov_vertical_deg"],
                     "folder": [Path(f).name for f in stats["camera_folders"]]}}
    size = len(lower) + len(upper)
    page = (PAGE.replace("__DATA__", json.dumps(data)).replace("__COUNT__", f"{size // RECORD.itemsize:,}")
            .replace("__MB__", str(round(size / 1e6))))
    return page.encode(), lower, upper


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--run", help="folder name in m1/out/splat (default: the newest full run)")
    parser.add_argument("--port", type=int, default=8781)
    parser.add_argument("--relay", default="http://127.0.0.1:8780", help="address of the live map (live.py)")
    a = parser.parse_args()
    runs = sorted((p for p in (ROOT / "out" / "splat").glob("*") if (p / "venue.splat").exists()),
                  key=lambda p: (not p.name.endswith("-smoke"), p.name))
    run = ROOT / "out" / "splat" / a.run if a.run else (runs[-1] if runs else None)
    if run is None or not (run / "venue.splat").exists():
        raise SystemExit("no splat found in m1/out/splat/: run m1/tools/fal_splat.py first")
    page, lower, upper = build(run)

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args) -> None:
            pass

        def do_GET(self) -> None:
            if self.path == "/":
                self.send(200, "text/html; charset=utf-8", page)
            elif self.path == "/lower.splat":
                self.send(200, "application/octet-stream", lower)
            elif self.path == "/upper.splat":
                self.send(200, "application/octet-stream", upper)
            elif self.path == "/api/events":
                self.forward()
            else:
                self.send(404, "text/plain", b"not found")

        def send(self, code: int, kind: str, body: bytes) -> None:
            self.send_response(code)
            self.send_header("Content-Type", kind)
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def forward(self) -> None:
            """The event stream of the live map, passed through line by line."""
            try:
                upstream = urllib.request.urlopen(a.relay + "/api/events", timeout=30)
            except (urllib.error.URLError, OSError):
                self.send(503, "text/plain", b"live map not running")
                return
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            try:
                with upstream:
                    for line in upstream:
                        self.wfile.write(line)
                        self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass

    server = ThreadingHTTPServer(("127.0.0.1", a.port), Handler)
    url = f"http://127.0.0.1:{a.port}/"
    print(f"[splat] {run.name}: {url}  (Ctrl-C stops)")
    webbrowser.open(url)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()

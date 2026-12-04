"""Live position map. One command on the Mac starts the camera, the Halo service and the page.

  python3 m1/tools/live.py                                    the MaixCAM2 on the USB cable
  python3 m1/tools/live.py --replay walk-b/frames/maixcam     recorded pictures instead (acceptance tests 1 and 2)
  python3 m1/tools/live.py --record                           the MaixCAM2, and keep every picture and answer

The page is http://127.0.0.1:8780/. Ctrl-C stops the camera program on the board and the service on the Halo,
then checks both. Design and tests: docs/live-map-prd.md. Python standard library only.
"""
from __future__ import annotations

import argparse
import csv
import json
import os
import queue
import re
import shlex
import signal
import statistics
import struct
import subprocess
import sys
import tempfile
import threading
import time
import urllib.request
import webbrowser
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

TOOLS = Path(__file__).resolve().parent
M1 = TOOLS.parent
TRAIL_MS = 60_000
NOTES = ["Near taped point 8 the map is wrong by about 1.9 m.",
         "Around taped points 9 to 12 the map sits a few metres off the floor plan drawing, "
         "so the dot can appear outside the top wall."]
CAMERA_NAME = re.compile(r"^[A-Za-z0-9_-]{1,40}$")
GLOG_LINE = re.compile(r"^[IWEF]\d{8} ")     # COLMAP log lines, for example I20261205 07:13:32.123 ...


def say(text: str) -> None:
    print(f"[live] {text}", flush=True)


def now_ms() -> int:
    return int(time.time() * 1000)


def read_exact(stream, count: int) -> bytes | None:
    data = stream.read(count)
    return data if len(data) == count else None


# ---------------------------------------------------------------- remote machines

class Remote:
    """ssh to one machine. The board logs in with its password, the Halo with the Mac's ssh key."""

    def __init__(self, host: str, password: str | None = None):
        self.host, self.env = host, dict(os.environ)
        self.options = ["-o", "ConnectTimeout=8", "-o", "ServerAliveInterval=5", "-o", "ServerAliveCountMax=6"]
        if password is None:
            self.options += ["-o", "BatchMode=yes"]
        else:
            askpass = Path(tempfile.mkstemp(prefix="live-askpass-")[1])
            askpass.write_text(f"#!/bin/sh\necho {shlex.quote(password)}\n")
            askpass.chmod(0o700)
            self.askpass = askpass
            self.env.update(SSH_ASKPASS=str(askpass), SSH_ASKPASS_REQUIRE="force")
            self.options += ["-o", "ControlPath=none", "-o", "PubkeyAuthentication=no",
                             "-o", "StrictHostKeyChecking=accept-new"]

    def command(self, remote: str) -> list[str]:
        return ["ssh", *self.options, self.host, remote]

    def run(self, remote: str, stdin: bytes | None = None, timeout: float = 30) -> str:
        done = subprocess.run(self.command(remote), input=stdin, capture_output=True, env=self.env,
                              timeout=timeout, start_new_session=True)
        if done.returncode != 0:
            raise RuntimeError(f"{self.host}: {remote!r} failed: {done.stderr.decode(errors='replace').strip()}")
        return done.stdout.decode(errors="replace")

    def start(self, remote: str) -> subprocess.Popen:
        # own session: Ctrl-C reaches only live.py, which then stops the remote programs in order
        return subprocess.Popen(self.command(remote), stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                stderr=subprocess.PIPE, env=self.env, start_new_session=True)

    def forget(self) -> None:
        if hasattr(self, "askpass"):
            self.askpass.unlink(missing_ok=True)


def show_lines(stream, prefix: str, keep, recent: deque) -> None:
    """Print the log lines of a remote program that `keep` accepts; remember the last ones for error messages."""
    for raw in iter(stream.readline, b""):
        line = raw.decode(errors="replace").rstrip()
        recent.append(line)
        if keep(line):
            print(f"[{prefix}] {line}", flush=True)


def finish(process: subprocess.Popen | None, seconds: float) -> None:
    """Close standard input (the remote program stops on that), then wait; end ssh if it hangs."""
    if process is None:
        return
    try:
        process.stdin.close()
    except OSError:
        pass
    try:
        process.wait(seconds)
    except subprocess.TimeoutExpired:
        process.terminate()
        process.wait(5)


class Halo:
    def __init__(self, host: str, root: str):
        self.remote, self.root = Remote(host), root.rstrip("/")
        self.process, self.recent = None, deque(maxlen=30)

    def deploy(self) -> None:
        bundle = subprocess.run(["tar", "-C", str(TOOLS), "-cf", "-", "pipeline.py", "live_service.py"],
                                capture_output=True, check=True).stdout
        self.remote.run(f"tar -C {self.root}/tools -xf -", stdin=bundle)

    def start(self, radius: float, forget_camera: str | None) -> None:
        python = f"{self.root}/../.venv/bin/python"
        forget = f" --forget-camera {forget_camera}" if forget_camera else ""   # CAMERA_NAME allows no shell characters
        self.process = self.remote.start(f"cd {self.root}/tools && exec {python} -u live_service.py "
                                         f"--root {self.root} --radius {radius:g}{forget}")
        threading.Thread(target=show_lines, daemon=True,
                         args=(self.process.stderr, "halo", lambda line: not GLOG_LINE.match(line), self.recent)).start()

    def receive(self) -> dict:
        head = read_exact(self.process.stdout, 4)
        body = head and read_exact(self.process.stdout, struct.unpack(">I", head)[0])
        if not body:
            raise ConnectionError("the Halo service stopped. Its last lines:\n  " + "\n  ".join(self.recent))
        return json.loads(body)

    def ask(self, camera: str, jpeg: bytes) -> dict:
        header = json.dumps({"camera": camera, "jpeg": len(jpeg)}).encode()
        try:
            self.process.stdin.write(struct.pack(">I", len(header)) + header + jpeg)
            self.process.stdin.flush()
        except (BrokenPipeError, ValueError) as error:
            raise ConnectionError(f"cannot send to the Halo service: {error}") from error
        return self.receive()

    def stop_and_check(self) -> str:
        finish(self.process, 20)
        left = self.remote.run('pgrep -u "$(id -un)" -f "[l]ive_service.py" || true; '
                               'test -e /dev/shm/venue-live && echo "memory-copy" || true').split()
        if left:
            self.remote.run('pkill -u "$(id -un)" -f "[l]ive_service.py" || true; sleep 1; rm -rf /dev/shm/venue-live')
            return f"Halo: found {' '.join(left)} after the stop, removed it"
        return "Halo: no service runs, no memory copy left"


class Board:
    def __init__(self, host: str, password: str):
        self.remote = Remote(host, password)
        self.process, self.recent = None, deque(maxlen=30)

    def start(self, fps: float, on_picture, on_end) -> None:
        # The pattern names the running program only: this shell names the file too, and pkill must not end it
        self.remote.run('pkill -f "python3 -u /root/[l]ive_camera.py"; cat > /root/live_camera.py',
                        stdin=(TOOLS / "live_camera.py").read_bytes())
        self.process = self.remote.start(f"exec python3 -u /root/live_camera.py {fps:g}")
        keep = lambda line: line.startswith("[camera]") or "Error" in line or "Traceback" in line
        threading.Thread(target=show_lines, args=(self.process.stderr, "board", keep, self.recent), daemon=True).start()
        threading.Thread(target=self.pictures, args=(on_picture, on_end), daemon=True).start()

    def pictures(self, on_picture, on_end) -> None:
        while (head := read_exact(self.process.stdout, 4)) is not None:
            jpeg = read_exact(self.process.stdout, struct.unpack(">I", head)[0])
            if jpeg is None:
                break
            on_picture(jpeg)
        on_end("the camera stream from the board ended. Its last lines:\n  " + "\n  ".join(self.recent))

    def stop_and_check(self) -> str:
        finish(self.process, 5)
        try:
            left = self.remote.run('pgrep -f "[l]ive_camera.py" || true').split()
            if left:
                self.remote.run('pkill -f "[l]ive_camera.py" || true')
                return f"board: camera program {' '.join(left)} still ran after the stop, ended it"
            return "board: no camera program runs"
        finally:
            self.remote.forget()


class Recorder:
    """Keeps every picture that went to the Halo and its answer, so that a live walk can be studied afterwards."""

    def __init__(self, camera: str):
        self.folder = M1 / "out" / f"live-{camera}-{time.strftime('%Y%m%d-%H%M%S')}"
        self.handle = self.writer = None        # opened at the first picture: a failed start leaves no folder
        self.count = self.fixes = self.longest = 0
        self.since: int | None = None           # time of the last fix, or of the first picture before any fix

    def add(self, jpeg: bytes, a: dict) -> None:
        if self.handle is None:
            self.folder.mkdir(parents=True)
            self.handle = open(self.folder / "answers.csv", "w", newline="")
            self.writer = csv.writer(self.handle)
            self.writer.writerow(["picture", "fix", "inliers", "matches", "searched", "x", "y", "heading_deg",
                                  "seconds", "taken", "done"])
        self.count += 1
        name = f"live-{self.count:05d}.jpg"     # not 00001.jpg: those names belong to walk B in --compare
        (self.folder / name).write_bytes(jpeg)
        self.writer.writerow([name, a["fix"], a["inliers"], a["matches"], a["searched"], a["x"], a["y"],
                              a["heading_deg"], a["seconds"], a["taken"], a["done"]])
        self.handle.flush()
        self.since = self.since or a["taken"]
        self.longest = max(self.longest, a["done"] - self.since)
        if a["fix"]:
            self.fixes += 1
            self.since = a["done"]

    def close(self) -> str:
        if self.handle is None:
            return "recorded no picture"
        self.handle.close()
        return (f"recorded {self.count} pictures, {self.fixes} with a fix ({self.fixes / self.count:.0%}); longest "
                f"time without a fix {self.longest / 1000:.0f} s. Folder: m1/out/{self.folder.name}/")


# ---------------------------------------------------------------- relay

class Relay:
    """Newest picture per camera, one picture at a time at the Halo, answers pushed to the pages."""

    def __init__(self, halo: Halo):
        self.halo = halo
        self.lock = threading.Condition()
        self.waiting: dict[str, tuple[bytes, int, dict | None]] = {}   # camera -> (jpeg, taken, reply slot)
        self.answers: deque = deque()          # answers of the last 60 s
        self.last_fix: dict[str, dict] = {}    # newest fixed answer per camera, kept for pages opened later
        self.pages: set[queue.Queue] = set()
        self.status = {"type": "status", "halo": "loading", "message": "Loading the map on the Halo"}
        self.seq = 0
        self.stopping = threading.Event()
        self.failure: str | None = None
        self.recorder: Recorder | None = None

    def submit(self, camera: str, jpeg: bytes, reply: dict | None = None) -> None:
        with self.lock:
            old = self.waiting.get(camera)
            if old and old[2] is not None:     # a newer picture replaces a waiting one
                old[2]["answer"] = {"camera": camera, "dropped": True}
                old[2]["done"].set()
            self.waiting[camera] = (jpeg, now_ms(), reply)
            self.lock.notify_all()

    def run(self) -> None:
        while True:
            with self.lock:
                while not self.waiting and not self.stopping.is_set():
                    self.lock.wait()
                if self.stopping.is_set():
                    return
                camera = min(self.waiting, key=lambda name: self.waiting[name][1])   # the oldest picture goes first
                jpeg, taken, reply = self.waiting.pop(camera)
            try:
                answer = self.halo.ask(camera, jpeg)
            except ConnectionError as error:
                self.fail(str(error))
                return
            with self.lock:
                self.seq += 1
                answer.update(type="answer", seq=self.seq, taken=taken, done=now_ms())
                self.answers.append(answer)
                self.trim()
                if answer["fix"]:
                    self.last_fix[camera] = answer
                self.publish(answer)
            if self.recorder:
                self.recorder.add(jpeg, answer)
            if reply is not None:
                reply["answer"] = answer
                reply["done"].set()

    def publish(self, event: dict) -> None:
        for page in list(self.pages):
            page.put(event)

    def set_status(self, halo: str, message: str) -> None:
        with self.lock:
            self.status = {"type": "status", "halo": halo, "message": message}
            self.publish(self.status)

    def trim(self) -> None:
        while self.answers and self.answers[0]["done"] < now_ms() - TRAIL_MS:
            self.answers.popleft()

    def snapshot(self) -> dict:
        with self.lock:
            self.trim()
            recent = list(self.answers)
            older = [a for a in self.last_fix.values() if a not in recent]
            return {"type": "snapshot", "now": now_ms(), "halo": self.status["halo"],
                    "message": self.status["message"], "answers": sorted(older, key=lambda a: a["seq"]) + recent}

    def fail(self, reason: str) -> None:
        if self.stopping.is_set():
            return
        self.failure = reason
        self.set_status("lost", reason.splitlines()[0])
        self.stop()

    def stop(self) -> None:
        self.stopping.set()
        with self.lock:
            self.lock.notify_all()
            for page in list(self.pages):
                page.put(None)


def serve(relay: Relay, page: bytes, port: int) -> ThreadingHTTPServer:
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args) -> None:
            pass

        def reply(self, code: int, body: bytes, kind: str = "application/json") -> None:
            self.send_response(code)
            self.send_header("Content-Type", kind)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self) -> None:
            path = urlparse(self.path).path
            if path == "/":
                self.reply(200, page, "text/html; charset=utf-8")
            elif path == "/api/state":
                self.reply(200, json.dumps(relay.snapshot()).encode())
            elif path == "/api/events":
                self.events()
            else:
                self.reply(404, b'{"error": "not found"}')

        def events(self) -> None:
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            inbox: queue.Queue = queue.Queue()
            with relay.lock:
                relay.pages.add(inbox)
            try:
                event = relay.snapshot()
                while event is not None and not relay.stopping.is_set():
                    self.wfile.write(b": ping\n\n" if event == "ping" else f"data: {json.dumps(event)}\n\n".encode())
                    self.wfile.flush()
                    try:
                        event = inbox.get(timeout=15)
                    except queue.Empty:
                        event = "ping"
            except (BrokenPipeError, ConnectionResetError):
                pass
            finally:
                with relay.lock:
                    relay.pages.discard(inbox)

        def do_POST(self) -> None:
            url = urlparse(self.path)
            query = parse_qs(url.query)
            camera = query.get("camera", [""])[0]
            if url.path != "/api/picture" or not CAMERA_NAME.match(camera):
                self.reply(400, b'{"error": "POST /api/picture?camera=<letters, digits, - or _> with JPEG bytes"}')
                return
            jpeg = self.rfile.read(int(self.headers.get("Content-Length", 0)))
            if query.get("wait", ["0"])[0] != "1":
                relay.submit(camera, jpeg)
                self.reply(202, b'{"queued": true}')
                return
            slot = {"done": threading.Event()}
            relay.submit(camera, jpeg, slot)
            if slot["done"].wait(120):
                self.reply(200, json.dumps(slot["answer"]).encode())
            else:
                self.reply(504, b'{"error": "no answer from the Halo within 120 s"}')

    class Server(ThreadingHTTPServer):
        daemon_threads = True

    try:
        server = Server(("127.0.0.1", port), Handler)    # this Mac only: the venue WiFi is shared
    except OSError as error:
        raise OSError(f"port {port} on this Mac is busy ({error}); pass --port with another number") from error
    threading.Thread(target=server.serve_forever, daemon=True).start()
    return server


# ---------------------------------------------------------------- replay (acceptance tests 1 and 2)

def replay(relay: Relay, args, hello: dict) -> None:
    pictures = sorted((M1 / args.replay).glob("*.jpg"))[::args.step]
    if not pictures:
        relay.fail(f"no .jpg pictures in {M1 / args.replay}")
        return
    say(f"replay: {len(pictures)} pictures of m1/{args.replay}, camera name {args.camera}")
    rows = []
    for k, path in enumerate(pictures, 1):
        if relay.stopping.is_set():
            return
        request = urllib.request.Request(f"http://127.0.0.1:{args.port}/api/picture?camera={args.camera}&wait=1",
                                         data=path.read_bytes(), headers={"Content-Type": "image/jpeg"})
        try:
            with urllib.request.urlopen(request, timeout=130) as response:
                answer = json.loads(response.read())
        except OSError as error:
            if not relay.stopping.is_set():
                relay.fail(f"replay: the relay did not answer: {error}")
            return
        rows.append((path, answer))
        if k % 50 == 0:
            fixes = sum(a["fix"] for _, a in rows)
            say(f"replay: {k} of {len(pictures)} pictures, {fixes} with a fix")
    report(rows, args, hello)
    say("replay done. The page stays open; press Ctrl-C to stop.")


def plan_xy(floor: dict, xyz: list[float]) -> tuple[float, float]:
    """Model coordinates to plan metres (pipeline.to_floor, first two values)."""
    r, s, o = floor["rotation"], floor["scale"], floor["offset"]
    return tuple(s * sum(r[i][j] * xyz[j] for j in range(3)) + o[i] for i in range(2))


def p90(values: list[float]) -> float:
    return statistics.quantiles(values, n=10, method="inclusive")[-1] if len(values) > 1 else values[0]


def report(rows: list, args, hello: dict) -> None:
    halo = Remote(args.halo)
    batch = {}
    for r in csv.DictReader(halo.run(f"cat {args.halo_root.rstrip('/')}/{args.compare}").splitlines()):
        if r["x"] and int(r["inliers"]) >= 30:
            batch[Path(r["name"]).name] = plan_xy(hello["floor"], [float(r["x"]), float(r["y"]), float(r["z"])])
    out = M1 / "out" / f"live-replay-{args.camera}.csv"
    out.parent.mkdir(exist_ok=True)
    distances, live_fixes = [], 0
    with open(out, "w", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(["picture", "fix", "inliers", "matches", "searched", "x", "y", "heading_deg", "seconds", "delay",
                         "batch_x", "batch_y", "distance"])
        for path, a in rows:
            live_fixes += a["fix"]
            b = batch.get(path.name)
            d = ((a["x"] - b[0]) ** 2 + (a["y"] - b[1]) ** 2) ** 0.5 if a["fix"] and b else None
            if d is not None:
                distances.append(d)
            writer.writerow([path.name, a["fix"], a["inliers"], a["matches"], a["searched"], a["x"], a["y"],
                             a.get("heading_deg"), a["seconds"], (a["done"] - a["taken"]) / 1000, *(b or ("", "")),
                             "" if d is None else round(d, 3)])
    service = [a["seconds"] for _, a in rows]
    delay = [(a["done"] - a["taken"]) / 1000 for _, a in rows]
    gaps = [(b["done"] - a["done"]) / 1000 for (_, a), (_, b) in zip(rows, rows[1:])] or [0.0]
    close = sum(d < 0.3 for d in distances)
    fix_rate = live_fixes / len(rows)
    agree = close / len(distances) if distances else 0.0
    test1 = fix_rate >= 0.85 and agree >= 0.90
    test2 = statistics.median(service) <= 2 and statistics.median(delay) <= 3
    lines = [
        f"Test 1 {'PASS' if test1 else 'FAIL'}: live fix for {live_fixes} of {len(rows)} pictures ({fix_rate:.1%}, "
        f"need 85 %); batch fix for {len(batch)}. Of {len(distances)} pictures with a fix in both, {close} "
        f"({agree:.1%}, need 90 %) differ by less than 0.3 m. Median difference {statistics.median(distances):.3f} m, "
        f"90 % {p90(distances):.3f} m, largest {max(distances):.2f} m." if distances else "Test 1 FAIL: no common fix",
        f"Test 2 {'PASS' if test2 else 'FAIL'}: Halo time per picture median {statistics.median(service):.2f} s, "
        f"90 % {p90(service):.2f} s (need median <= 2 s). Picture-to-dot median {statistics.median(delay):.2f} s, "
        f"90 % {p90(delay):.2f} s (need median <= 3 s).",
        f"Time between two answers: median {statistics.median(gaps):.2f} s, 90 % {p90(gaps):.2f} s.",
        f"Every answer: m1/out/{out.name}",
    ]
    for line in lines:
        say(line)
    (M1 / "out" / f"live-replay-{args.camera}.txt").write_text("\n".join(lines) + "\n")


# ---------------------------------------------------------------- main

def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--halo", default=os.environ.get("LIVE_HALO", "pablo@192.168.117.117"))
    parser.add_argument("--halo-root", default="~/venue-loc/m1", help="m1 folder on the Halo")
    parser.add_argument("--board", default=os.environ.get("MAIXCAM_HOST", "root@10.15.125.1"))
    parser.add_argument("--camera", help="camera name on the page (default: maixcam, or replay with --replay)")
    parser.add_argument("--fps", type=float, default=2.0, help="pictures per second from the board")
    parser.add_argument("--radius", type=float, default=8.0, help="metres around the last fix that the Halo searches")
    parser.add_argument("--port", type=int, default=8780, help="port of the page on this Mac")
    parser.add_argument("--no-browser", action="store_true", help="do not open the page in the browser")
    parser.add_argument("--record", action="store_true",
                        help="keep every picture sent to the Halo and its answer in m1/out/live-<camera>-<time>/")
    parser.add_argument("--replay", help="folder of pictures, relative to m1, instead of the board")
    parser.add_argument("--step", type=int, default=2, help="replay every n-th picture")
    parser.add_argument("--compare", default="out/fixes-walk-b_frames_maixcam.csv",
                        help="batch fixes on the Halo, relative to --halo-root, that the replay is checked against")
    args = parser.parse_args()
    args.camera = args.camera or ("replay" if args.replay else "maixcam")
    if not CAMERA_NAME.match(args.camera):
        parser.error("--camera: use letters, digits, - or _")
    if args.record and args.replay:
        parser.error("--record works with the camera only; the replay writes its own answer file")

    halo = Halo(args.halo, args.halo_root)
    relay = Relay(halo)
    relay.recorder = Recorder(args.camera) if args.record else None
    board = server = dispatcher = None
    signal.signal(signal.SIGTERM, lambda *_: relay.stop())
    try:
        say(f"copying the service to the Halo ({args.halo})")
        halo.deploy()
        halo.start(args.radius, args.camera if args.replay else None)   # the replay measures a new camera
        if not args.replay:
            say(f"starting the camera on the board ({args.board})")
            board = Board(args.board, os.environ.get("MAIXCAM_PASSWORD", "sipeed"))
            board.start(args.fps, lambda jpeg: relay.submit(args.camera, jpeg), relay.fail)
        say("loading the map on the Halo")
        hello = halo.receive()
        relay.set_status("ready", f"Map loaded: {hello['map_frames']} map frames")
        say(f"map loaded in {hello['load_seconds']} s: {hello['map_frames']} map frames. "
            f"Saved focal lengths: {hello['cameras'] or 'none yet'}")
        page = (TOOLS / "live_page.html").read_text().replace(
            "__MAP__", json.dumps({"walls": hello["walls"], "stops": hello["stops"], "notes": NOTES}).replace("</", "<\\/"))
        server = serve(relay, page.encode(), args.port)
        address = f"http://127.0.0.1:{args.port}/"
        say(f"page: {address}   (Ctrl-C stops everything)")
        if not args.no_browser:
            webbrowser.open(address)
        dispatcher = threading.Thread(target=relay.run, daemon=True)
        dispatcher.start()
        if args.replay:
            threading.Thread(target=replay, args=(relay, args, hello), daemon=True).start()
        while not relay.stopping.wait(0.5):
            pass
    except KeyboardInterrupt:
        pass
    except (ConnectionError, RuntimeError, OSError) as error:
        relay.failure = str(error)
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)     # a second Ctrl-C must not cut the stop short
        relay.stop()
        print()
        say("stopping (up to 20 s)")
        if server:
            server.shutdown()
        if dispatcher:
            dispatcher.join(20)                           # let the picture at the Halo finish
        for part in (board, halo):
            if part:
                try:
                    say(part.stop_and_check())
                except (RuntimeError, OSError, subprocess.TimeoutExpired) as error:
                    say(f"could not check {part.remote.host}: {error}")
        if relay.recorder:
            say(relay.recorder.close())
    if relay.failure:
        say(f"stopped because {relay.failure}")
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())

#!/usr/bin/env python3
"""Robot side of the station for a Gorino that walks with the program `m3` (mimicverse/mg-infer-python).

Such a robot has no Onboard Web Console that can start a walk. A person starts its walk in a terminal
(`/opt/teleop/m3-session.sh`) and steers it with keys. This program does the same work as that person, and it
answers the requests that the station sends to an Onboard Web Console (robomap/station/onboard.py lists them). So
the station controls this robot as it controls a robot with the Console: `[gorino] target = "m3"`.

    python3 gorino_sidecar.py [--port 8480] [--session "/opt/teleop/m3-session.sh"]

It listens on 127.0.0.1 only: reach it through `ssh -L` or `adb forward`. It needs only the Python standard library,
and it runs on Python 3.9.

What a request of the station does on the robot:
  submit of the walk run     start the walk session in a terminal. Onboard pauses, the motors go to the HOME pose.
  the first Start            press v when the keyboard of the walk program is ready: the walk policy starts, the robot
                             stands in the walk. The key goes WALK_DELAY_S after the program is ready.
  a Start with a speed       press the arrow keys until the program shows that speed. One key is 0.1 m/s forward or
                             0.1 rad/s of turn: the walk policy knows no smaller step. Zero speed is the key x.
  cancel of the walk run     press q: the walk program switches the motors off, and Onboard starts again.

This program is the last one before the walk program, so the safety rules are here and not in the station:
  - The station sends a heartbeat. After STAND_AFTER_S without one, the speed is zero: the robot stands in the walk.
    After END_AFTER_S without one, the walk run ends: the motors switch off. The second time is long because the
    WiFi of a venue can be silent for some seconds, and a robot that stands is safer than a robot without motors.
  - The speed that this program reports is the speed that the walk program printed, not the speed that it asked for.
  - The key v goes one time in a walk run. A second v stops the walk policy.
  - When this program dies, its terminal closes. The walk program then stops and switches the motors off.
This program cannot see that the robot fell: the walk program prints nothing then. A person watches the robot.
"""
from __future__ import annotations

import argparse
import collections
import json
import os
import pty
import re
import secrets
import shlex
import shutil
import signal
import subprocess
import sys
import threading
import time
from dataclasses import dataclass, field
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlsplit

SKILL = "bipedal_walk"            # the name of the walk skill in the requests of the station
MODE = "m3_walk"
BACKEND = "m3 walk session"       # the station shows it, and [gorino] target = "m3" asks for it
STEP = 100                        # one arrow key: 100 mm/s forward, or 100 mrad/s of turn
FORWARD = (-400, 400)             # the range of the walk program, in mm/s
YAW = (-1000, 1000)               # and in mrad/s; positive turns to the left
HEARTBEAT_MS = 500                # the station sends a heartbeat this often
WALK_DELAY_S = 3.0                # the pause between "the keyboard is ready" and the key v
STAND_AFTER_S = 1.5               # without a heartbeat for this time, the robot stands
END_AFTER_S = 20.0                # without a heartbeat for this time, the walk run ends
KEY_WAIT_S = 0.4                  # the walk program shows a new speed within this time after the keys
QUIT_WAIT_S = 8.0                 # the walk program stops within this time after q, or it gets TERM
TICK_S = 0.05
STALE_S = 5.0                     # a picture older than this is not the view of the camera any more
KEEP_FRAMES = 3
KEEP_STARTS = 50
LOCAL = ("127.0.0.1", "localhost", "::1")
HOME_TEXT = "selected policy is OFF"          # the walk program prints it when the motors are at the HOME pose
READY_TEXT = "stop scheduler"                 # the last line of its keyboard help: it reads keys now
UP, DOWN, LEFT, RIGHT = b"\x1b[A", b"\x1b[B", b"\x1b[D", b"\x1b[C"
SPEED = re.compile(r"\b(vx|vtheta)=(-?\d+(?:\.\d+)?) (?:m/s|rad/s)")
PAGE = ('<!doctype html><html><head><meta charset="utf-8"><title>Gorino sidecar</title>'
        '<meta name="console-instance" content="{instance}"><meta name="media-origin" content=""></head><body>'
        '<p>Gorino sidecar of the station. Backend: <span class="chip backend">{backend}</span></p>'
        '<p>{state}</p><p><a href="/api/sidecar/log">Output of the walk program</a></p></body></html>')


def say(text: str) -> None:
    print(f"{time.strftime('%H:%M:%S')} {text}", file=sys.stderr, flush=True)


class Session:
    """One run of the walk session in its own terminal. A thread reads what the walk program prints."""

    def __init__(self, command: list[str]):
        self.lines: collections.deque = collections.deque(maxlen=300)
        self.lock = threading.Lock()
        self.home: float | None = None            # time when the motors were at the HOME pose
        self.ready: float | None = None           # time when the program started to read keys
        self.policy = False                       # the walk policy runs
        self.speed = (0, 0)                       # the speed that the program printed, in keys: (forward, turn)
        self.exited: int | None = None            # the exit code, when the whole session is over
        self.asked: float | None = None           # time of the request to stop
        self.termed = False
        env = dict(os.environ, CAMREC="0", MICROBAN_INPUT="keyboard")     # the camera belongs to this program
        path = shutil.which(command[0]) or command[0]     # found before the fork: the new process only starts it
        self.pid, self.master = pty.fork()
        if self.pid == 0:
            try:
                os.execve(path, command, env)
            except OSError as error:
                os.write(2, f"cannot start {command[0]}: {error}\r\n".encode())
            os._exit(127)
        threading.Thread(target=self.read, daemon=True).start()

    def read(self) -> None:
        rest = b""
        while True:
            try:
                data = os.read(self.master, 4096)
            except OSError:                       # the last program of the session closed the terminal
                data = b""
            if not data:
                break
            *lines, rest = re.split(rb"[\r\n]+", rest + data)
            for line in lines:
                self.take(line.decode(errors="replace").strip())
        self.take(rest.decode(errors="replace").strip())
        _, status = os.waitpid(self.pid, 0)
        with self.lock:
            self.exited, self.policy = os.waitstatus_to_exitcode(status), False
            os.close(self.master)

    def take(self, line: str) -> None:
        if not line:
            return
        self.lines.append(f"{time.strftime('%H:%M:%S')} {line}")
        now = time.monotonic()
        with self.lock:
            if HOME_TEXT in line:
                self.home = self.home or now
            elif READY_TEXT in line:
                self.ready = self.ready or now
            elif "Move 'walk' enabled" in line:
                self.policy, self.speed = True, (0, 0)
            elif "Move 'walk' disabled" in line:
                self.policy = False
            elif "Velocity reset to zero" in line:
                self.speed = (0, 0)
            else:
                shown = SPEED.search(line)
                if shown:
                    keys = round(float(shown.group(2)) * 1000 / STEP)
                    self.speed = (keys, self.speed[1]) if shown.group(1) == "vx" else (self.speed[0], keys)

    def keys(self, data: bytes) -> None:
        with self.lock:
            if self.exited is None:
                try:
                    os.write(self.master, data)
                except OSError:
                    pass                          # the session ends now: the reader thread sees it

    def end(self, now: float) -> None:
        """Ask the session to stop. Call it again and again until the session is over. The key q is the stop of
        the walk program. Before the program reads keys, and when q does not help, the session gets TERM: the
        scripts of the session pass it on, and the walk program switches the motors off."""
        with self.lock:
            if self.exited is not None or self.termed:
                return
            ready, first = self.ready is not None, self.asked is None
            self.asked = now if first else self.asked
            term = not ready or now - self.asked > QUIT_WAIT_S
            self.termed = term
        if term:
            try:
                os.kill(self.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass                              # the session ended a moment ago
        elif first:
            self.keys(b"q")

    def last_line(self) -> str:
        return self.lines[-1].split(" ", 1)[1] if self.lines else "it printed nothing"


@dataclass
class Start:
    original: bytes
    speed: tuple[int, int] | None                 # in keys. None: the first Start of the run
    state: str = "Prepared"                       # Prepared, Running, Finished, Interrupted or Failed


@dataclass
class Run:
    """One walk run of the station."""
    number: int
    original: bytes
    request: bytes
    session: str
    pulsed: float                                 # time of the newest heartbeat
    open: bool = True                             # the session of the station is good
    task: int | None = None
    program: Session | None = None
    walk: bool = False                            # the station sent the first Start
    pressed: bool = False                         # the key v went to the program
    target: tuple[int, int] = (0, 0)              # the speed that the station wants, in keys
    typed: float = float("-inf")                  # time of the newest speed keys
    ended: bool = False                           # this program ends the run
    noted: bool = False                           # this program saw the end of the walk session
    detail: str = ""                              # why the run ended
    starts: dict = field(default_factory=dict)    # the request of a Start -> the Start

    def over(self) -> bool:
        if self.program is None:
            return self.ended or not self.open
        return self.program.exited is not None


class Camera:
    """The head camera. A recorder program writes its pictures as numbered JPEG files into `folder`; this class
    gives the newest one, and removes the older ones."""

    def __init__(self, command: list[str], folder: str, fps: float):
        self.command, self.folder, self.fps = command, folder, fps
        self.recorder: subprocess.Popen | None = None
        self.starts = 0
        self.stopped = threading.Event()

    def watch(self) -> None:
        """Keep the recorder running until `stop`."""
        while not self.stopped.is_set():
            os.makedirs(self.folder, exist_ok=True)
            for name in os.listdir(self.folder):          # an old picture with a high number would look like the newest
                if name.startswith(("frame_", ".frame_", "frames.csv")):
                    self.drop(name)
            self.starts += 1
            try:
                self.recorder = subprocess.Popen([*self.command, "--out", self.folder, "--fps", f"{self.fps:g}"],
                                                 stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL)
            except OSError as error:
                say(f"camera: cannot start {self.command[0]}: {error}")
                self.stopped.wait(5)
                continue
            while self.recorder.poll() is None and not self.stopped.wait(1):
                for name in self.frames()[:-KEEP_FRAMES]:
                    self.drop(name)
            if not self.stopped.is_set():
                say(f"camera: the recorder ended with code {self.recorder.returncode}; it starts again")
                self.stopped.wait(2)

    def drop(self, name: str) -> None:
        try:
            os.remove(os.path.join(self.folder, name))
        except OSError:
            pass                                  # the recorder removed it

    def frames(self) -> list[str]:
        try:
            return sorted(name for name in os.listdir(self.folder) if name.startswith("frame_") and name.endswith(".jpg"))
        except OSError:
            return []

    def newest(self) -> tuple[bytes, str] | None:
        """The newest picture and its sequence. None when the camera gave no picture in the last STALE_S."""
        for name in reversed(self.frames()):
            path = os.path.join(self.folder, name)
            try:
                if time.time() - os.path.getmtime(path) > STALE_S:
                    return None
                with open(path, "rb") as file:
                    return file.read(), f"{self.starts}-{name[6:-4]}"
            except OSError:
                continue                          # the watcher removed it: try the one before
        return None

    def stop(self) -> None:
        self.stopped.set()
        if self.recorder and self.recorder.poll() is None:
            self.recorder.terminate()


def jpeg_size(data: bytes) -> tuple[int, int] | None:
    """Width and height of a JPEG, from its frame header."""
    at = 2
    while at + 9 <= len(data) and data[at] == 0xFF:
        marker, length = data[at + 1], int.from_bytes(data[at + 2:at + 4], "big")
        if marker in (0xC0, 0xC1, 0xC2):
            return int.from_bytes(data[at + 7:at + 9], "big"), int.from_bytes(data[at + 5:at + 7], "big")
        at += 2 + length
    return None


class Sidecar:
    backend = BACKEND                             # the page names it
    program = Session                             # the class that runs the walk session of a run. The simulator of
    #                                               the station (robomap/station/simulated/gorino.py) puts a stand-in here

    def __init__(self, session: list[str], camera: Camera | None = None, walk_delay_s: float = WALK_DELAY_S,
                 stand_after_s: float = STAND_AFTER_S, end_after_s: float = END_AFTER_S):
        self.session, self.camera = session, camera
        self.walk_delay_s, self.stand_after_s, self.end_after_s = walk_delay_s, stand_after_s, end_after_s
        self.instance = secrets.token_hex(8)      # changes with each start, as the instance of a Console
        self.lock = threading.Lock()
        self.run: Run | None = None
        self.count = 0
        self.closed = threading.Event()

    # ---- the requests of the station --------------------------------------------------------------------------

    def handle(self, path: str, body: bytes | None, headers) -> tuple[int, object, dict]:
        """One request: GET without a body, POST with one. Returns the status, the answer and its headers."""
        if body is None and path == "/":
            return 200, PAGE.format(instance=self.instance, backend=self.backend, state=self.state()).encode(), {
                "Content-Type": "text/html; charset=utf-8"}
        if body is None and path == "/api/sidecar/log":
            with self.lock:
                program = self.run.program if self.run else None
            lines = list(program.lines) if program else ["no walk session yet"]
            return 200, ("\n".join(lines) + "\n").encode(), {"Content-Type": "text/plain; charset=utf-8"}
        # A web page of another site that is open in a browser on the Mac must not reach the robot: its requests
        # have another Origin, and a browser does not let it set X-Console-Instance.
        if urlsplit(headers.get("Origin") or "").hostname not in LOCAL:
            return 403, {"detail": "this request does not come from the station"}, {}
        if headers.get("X-Console-Instance") != self.instance:
            return 409, {"detail": "the sidecar started again"}, {"X-Console-Changed": "true"}
        if body is None:
            return self.read(path)
        with self.lock:
            return self.post(path, body, headers, time.monotonic())

    def post(self, path: str, body: bytes, headers, now: float) -> tuple[int, object, dict]:
        run = self.run
        if path == "/api/motion/prepare":
            if body != SKILL.encode():
                return 422, {"detail": "no such skill"}, {}
            if self.closed.is_set() or (run and not run.over()):
                return 409, {"detail": "a walk run is active on the robot"}, {}
            self.count += 1
            run = self.run = Run(self.count, secrets.token_bytes(8), secrets.token_bytes(8), secrets.token_hex(16), now)
            return 200, {"original": list(run.original), "request": list(run.request), "session": run.session,
                         "heartbeat_ms": HEARTBEAT_MS}, {}
        if path == "/api/motion/cancel":
            if run is None or body != run.original:
                return 422, {"detail": "no such walk run", "disposition": "NotAdmitted"}, {}
            self.end(run, "")
            return 200, ({"disposition": "PreventedAdmission"} if run.task is None else {"task_id": run.task}), {}
        if run is None or not run.open or headers.get("X-Motion-Session") != run.session:
            return 409, {"detail": "the session of the walk run ended"}, {}
        if path == "/api/motion/pulse":
            run.pulsed = now
            return 200, {}, {}
        if path == "/api/motion/submit" and body == run.request and run.task is None:
            try:
                run.program = self.program(self.session)
            except OSError as error:
                return 422, {"detail": f"the walk session did not start: {error}"}, {}
            run.task, run.pulsed = run.number, now
            say(f"walk run {run.number}: the walk session starts")
            return 200, {"task_id": run.task}, {}
        if path == "/api/motion/start/prepare":
            speed = None
            if headers.get("Content-Type", "").startswith("application/json"):
                speed = speed_of(body, run)
                if speed is None:
                    return 422, {"detail": "the robot does not take this speed"}, {}
            elif body != SKILL.encode():
                return 422, {"detail": "no such skill"}, {}
            request, start = secrets.token_bytes(8), Start(secrets.token_bytes(8), speed)
            run.starts[request] = start
            for old in list(run.starts)[:-KEEP_STARTS]:
                del run.starts[old]
            return 200, {"original": list(start.original), "request": list(request)}, {}
        if path == "/api/motion/start/submit" and body in run.starts and run.task is not None:
            start, program = run.starts[body], run.program
            if start.state != "Prepared":
                return 422, {"detail": "this Start went to the robot before"}, {}
            if start.speed is None:
                if run.walk:
                    return 422, {"detail": "the walk run has its first Start"}, {}
                run.walk = True
            else:
                if not program.policy:
                    return 422, {"detail": "the robot does not stand in the walk"}, {}
                self.aim(run, start.speed)
            start.state = "Running"
            return 200, {}, {}
        if path == "/api/motion/start/original":
            for start in run.starts.values():
                if start.original == body and start.state != "Prepared":
                    return 200, {"state": start.state}, {}
        return 422, {"detail": f"the sidecar does not take {path} now"}, {}

    def read(self, path: str) -> tuple[int, object, dict]:
        if path == "/api/motion/actions":
            return 200, {"manual_actions": [SKILL]}, {}
        if path == "/api/media/camera":
            if self.camera is None:
                return 404, {"detail": "the sidecar runs without the camera"}, {}
            newest = self.camera.newest()
            size = jpeg_size(newest[0]) if newest else None
            if size is None:
                return 503, {"detail": "the camera gave no picture in the last seconds"}, {}
            return 200, newest[0], {"Content-Type": "image/jpeg", "X-Camera-Width": size[0], "X-Camera-Height": size[1],
                                    "X-Camera-Stride": size[0], "X-Camera-Sequence": newest[1]}
        with self.lock:
            run = self.run
            if run is None or run.task is None or path != f"/api/task-handbacks/{run.task}":
                return 404, {"detail": "not here"}, {}
            program, walk = run.program, None
            if program.policy:
                forward, yaw = program.speed
                walk = {"grant": "1", "device_generation": str(run.number), "mode": MODE,
                        "phase": "Walking" if program.speed != (0, 0) else "Supporting",
                        "last_adoption": {"commanded_velocity": {
                            "forward_m_per_s": forward * STEP / 1000, "lateral_m_per_s": 0.0,
                            "yaw_rad_per_s": yaw * STEP / 1000}},
                        "walk_control": {"forward_m_per_s": [FORWARD[0] / 1000, FORWARD[1] / 1000],
                                         "lateral_m_per_s": [0.0, 0.0], "yaw_rad_per_s": [YAW[0] / 1000, YAW[1] / 1000],
                                         "forward_step_m_per_s": STEP / 1000, "yaw_step_rad_per_s": STEP / 1000}}
            # Settled when the walk session is over and this program has the reason: the station reads both at once.
            return 200, {"task_id": run.task, "executions": [{"locomotion": walk}], "settled": run.ended and run.over(),
                         "detail": run.detail}, {}

    def state(self) -> str:
        with self.lock:
            run = self.run
            if run is None or run.over():
                return "No walk run."
            program = run.program
            if program is None:
                return f"Walk run {run.number}: prepared."
            return (f"Walk run {run.number}: " + ("the robot walks." if program.policy and program.speed != (0, 0) else
                    "the robot stands in the walk." if program.policy else "the walk session starts."))

    # ---- the control: call these with the lock ----------------------------------------------------------------

    def aim(self, run: Run, speed: tuple[int, int]) -> None:
        """Set the speed that the robot must take. The Starts of an older speed are over."""
        for start in run.starts.values():
            if start.speed is not None and start.state == "Running":
                start.state = "Interrupted"
        run.target = speed

    def end(self, run: Run, why: str) -> None:
        if not run.ended:
            run.ended, run.open, run.detail = True, False, why
            say(f"walk run {run.number}: ends. {why}")

    def tick(self, now: float) -> None:
        """One step of the control, TICK_S apart: the heartbeat watch, and the keys for the walk program."""
        with self.lock:
            run = self.run
            if run is None or run.noted:
                return
            program, silent = run.program, now - run.pulsed
            if silent > self.end_after_s:
                self.end(run, f"The station was silent for {self.end_after_s:g} s, so the sidecar ended the walk run.")
            if program is None:
                return
            if program.exited is not None:
                self.exit(run, program)
                return
            if run.ended:
                program.end(now)
                return
            if not program.policy:
                ready = program.home is not None and program.ready is not None
                if run.walk and not run.pressed and ready and now - program.ready >= self.walk_delay_s:
                    run.pressed = True                # one time only: a second v stops the walk policy
                    program.keys(b"v")
                return
            for start in run.starts.values():
                if start.speed is None and start.state == "Running":
                    start.state = "Finished"
            if silent > self.stand_after_s and run.target != (0, 0):
                say(f"walk run {run.number}: no heartbeat for {self.stand_after_s:g} s: the robot stands")
                self.aim(run, (0, 0))
            have, want = program.speed, run.target
            if have == want:
                for start in run.starts.values():
                    if start.speed == want and start.state == "Running":
                        start.state = "Finished"
            elif want == (0, 0):
                if now - run.typed >= KEY_WAIT_S / 2:      # the stop does not wait for older keys
                    run.typed = now
                    program.keys(b"x")
            elif now - run.typed >= KEY_WAIT_S:
                run.typed = now
                program.keys((UP if want[0] > have[0] else DOWN) * abs(want[0] - have[0])
                             + (LEFT if want[1] > have[1] else RIGHT) * abs(want[1] - have[1]))

    def exit(self, run: Run, program: Session) -> None:
        """The walk session is over: the motors are off."""
        for start in run.starts.values():
            if start.state == "Running":
                start.state = "Failed"
        if not run.ended:
            self.end(run, f"The walk program ended by itself with code {program.exited}. Its last line: "
                          f"{program.last_line()}")
        run.noted = True
        say(f"walk run {run.number}: the walk session is over (code {program.exited})")

    def watch(self) -> None:
        """The control thread. It must not die: without it nothing watches the heartbeat."""
        while not self.closed.wait(TICK_S):
            try:
                self.tick(time.monotonic())
            except Exception as error:                # noqa: BLE001
                say(f"control: {type(error).__name__}: {error}")

    def close(self, wait_s: float = 30.0) -> None:
        """This program stops: end the walk run, and wait until the walk session is over."""
        self.closed.set()
        deadline = time.monotonic() + wait_s
        while time.monotonic() < deadline:
            with self.lock:
                run = self.run
                if run is None or run.over():
                    break
                self.end(run, "The sidecar stopped.")
                if run.program:
                    run.program.end(time.monotonic())
            time.sleep(TICK_S)
        if self.camera:
            self.camera.stop()


def speed_of(body: bytes, run: Run) -> tuple[int, int] | None:
    """The speed of a Start in keys. None when the robot does not take it."""
    try:
        update = json.loads(body)
        target = update["target"]
        forward, lateral, yaw = (target[name] for name in ("forward_mm_per_s", "lateral_mm_per_s", "yaw_mrad_per_s"))
        right = (update["mode"], update["grant"], update["device_generation"]) == (MODE, "1", str(run.number))
    except (ValueError, KeyError, TypeError):
        return None
    if not right or any(type(value) is not int for value in (forward, lateral, yaw)) or lateral:
        return None
    if forward % STEP or yaw % STEP or not FORWARD[0] <= forward <= FORWARD[1] or not YAW[0] <= yaw <= YAW[1]:
        return None
    return forward // STEP, yaw // STEP


def serve(sidecar: Sidecar, port: int) -> ThreadingHTTPServer:
    """Start the server and the control thread. Returns the server: `server_address[1]` is its port."""
    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, *args):
            pass

        def do_GET(self):
            self.answer(None)

        def do_POST(self):
            self.answer(self.rfile.read(int(self.headers.get("Content-Length") or 0)))

        def answer(self, body):
            status, payload, headers = sidecar.handle(self.path, body, self.headers)
            data = payload if isinstance(payload, bytes) else json.dumps(payload).encode()
            self.send_response(status)
            for name, value in {"Content-Type": "application/json", **headers, "Content-Length": len(data)}.items():
                self.send_header(name, str(value))
            self.end_headers()
            self.wfile.write(data)

    class Server(ThreadingHTTPServer):
        daemon_threads = True

    server = Server(("127.0.0.1", port), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    threading.Thread(target=sidecar.watch, daemon=True).start()
    if sidecar.camera:
        threading.Thread(target=sidecar.camera.watch, daemon=True).start()
    return server


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--port", type=int, default=8480, help="the port on 127.0.0.1 (default 8480)")
    parser.add_argument("--session", default="/opt/teleop/m3-session.sh", help="the command of the walk session")
    parser.add_argument("--camera", default="/usr/bin/python3 /opt/teleop/camrec.py",
                        help='the command of the camera recorder; "" runs without the camera')
    parser.add_argument("--frames", default="/dev/shm/gorino-sidecar/frames", help="the folder for the pictures")
    parser.add_argument("--camera-fps", type=float, default=5.0)
    parser.add_argument("--walk-delay", type=float, default=WALK_DELAY_S, help="seconds before the key v")
    parser.add_argument("--stand-after", type=float, default=STAND_AFTER_S, help="seconds without a heartbeat")
    parser.add_argument("--end-after", type=float, default=END_AFTER_S, help="seconds without a heartbeat")
    args = parser.parse_args()
    camera = Camera(shlex.split(args.camera), args.frames, args.camera_fps) if args.camera.strip() else None
    sidecar = Sidecar(shlex.split(args.session), camera, args.walk_delay, args.stand_after, args.end_after)
    stop = threading.Event()
    for name in (signal.SIGTERM, signal.SIGINT, signal.SIGHUP):
        signal.signal(name, lambda *_: stop.set())
    server = serve(sidecar, args.port)
    say(f"gorino sidecar on http://127.0.0.1:{server.server_address[1]}/ ; walk session: {args.session}")
    stop.wait()
    say("stopping: the walk run ends")
    sidecar.close()
    server.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())

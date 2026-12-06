"""The HTTP server of the station: the dashboard, the tools of the agent, and the inbox for pictures and speech.

On the loopback of the Mac (port 8780 by default):
  GET  /                    the dashboard, 2D view                 GET /venue3d    the dashboard, 3D view
  GET  /api/venue           walls, taped points, places; 503 while the first locator loads the map
  GET  /api/state           robots, people, cameras, places, STOP (the same as the agent tool get_state, plus `now`, `mode`,
                            `chat`: true when the dashboard chat reaches the agent, and `voice`: true when the station
                            takes voice commands)
  GET  /api/events[?log=1]  server-sent events: one snapshot, then answer, status, venue and frame events (tracker.py);
                            with log=1 also the event log of the station (journal.py)
  GET  /api/frame?camera=<name>   the newest picture of a camera (JPEG), for the Feeds tab; the headers X-Frame-N
                            (its number, from 1) and X-Frame-Taken (when the camera took it, station milliseconds)
  GET  /api/venue3d/<file>  scene.json, lower.splat, upper.splat (built by robomap/mapping/splat_clean.py)
  POST /api/picture?camera=<name>[&wait=1]   one JPEG; with wait=1 the response is the answer of the locator
  POST /api/stop, /api/release               the STOP button
  POST /api/sim/add                          a new simulated robot on a random point of the floor (sim.py)
  POST /api/sim/remove      {"robot": "sim-1"}: remove a simulated robot
  POST /api/gorino/run      {"robot": "gorino", "action": "start" or "end"}: start the walk run of a robot that walks
                            on two legs, or end it; the end switches the motors of the robot off (gorino.py)
  POST /api/simulate        {"robot": "arm", "simulated": true or false}: link a robot to its simulator, or to the
                            robot itself again (robomap/station/simulated/); the running task of the robot stops
  POST /api/command         {"tool": "goto", "follow", "walk", "walk_straight", "walk_circle", "emotion", "gimbal",
                            "prompt", "face_tracking" or "imu_mode", "arguments": {...}}:
                            the same tools as the agent; the response is the state with actual SDK `answer`
  POST /api/chat            {"text": "..."}: one message to the OpenClaw agent; the response is {"answer": "..."} (chat.py)
  POST /api/speech          audio of a person (Content-Type audio/...); only with [voice] in station.toml (voice.py)
  POST /mcp                 the tools of the agent (Model Context Protocol, streamable HTTP)

On the network (port 8781, only when station.toml has a camera of the kind push, or [voice] or [polybot] or
[lamp] control, and an [inbox] token), with the header "Authorization: Bearer <inbox token>":
  POST /api/picture?camera=<name>   one JPEG of a push camera
  POST /api/speech                  audio of a voice device, for example the StickS3 (robomap/devices/stick_voice);
                                    the answer gives the number of the voice command ("command") when the agent got it
  POST /api/stick                   {"yaw_deg", "pitch_deg", "zero", "command"}: the orientation of the voice stick; the
                                    answer {"imu_mode": true or false, ...} tells it whether IMU mode is on
                                    (stick_imu.py), and gives the outcome of the voice command "command" (feedback.py)

A picture may come as a snapshot of a board on WiFi (robomap/devices/maixcam_snapshot.py), with three more headers:
  X-Snapshot-Age-Ms   milliseconds from the moment the camera took the picture to the start of the request. The station
                      counts on from the arrival of the request headers: a slow WiFi delivers the body seconds later.
  X-Gravity           "x,y,z": the direction of gravity in camera axes (x right, y down, z forward)
  X-Motion            "age_ms,yaw_deg,shake;...": IMU samples of the board since its last snapshot. The tracker fuses
                      them with the camera fixes into the fused path of the camera (fusion.py).
"""
import hmac
import json
import math
import queue
import sys
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

from robomap.station.agent_tools import Fleet, Refused
from robomap.station.chat import Chat, ChatRefused
from robomap.station.recording import Recorder
from robomap.station.settings import DATA
from robomap.station.tracker import Reply, Tracker, UnknownCamera
from robomap.station.voice import SpeechError, Voice

WEB = Path(__file__).resolve().parent / "web"
VENUE3D = DATA / "venue3d"
VENUE3D_FILES = {"scene.json": "application/json", "lower.splat": "application/octet-stream",
                 "upper.splat": "application/octet-stream"}
PAGES = {"/": "index.html", "/venue3d": "venue3d.html"}
MCP_VERSIONS = ["2025-11-25", "2025-06-18", "2025-03-26", "2024-11-05"]
MAX_BODY = 8_000_000         # bytes; a 1280 x 720 JPEG of the MaixCAM2 has about 300 000, 10 s of WAV 320 000
ANSWER_WAIT_S = 120
MAX_AGE_MS = 60_000          # an older snapshot is a mistake of the sender
MAX_MOTION = 1_000           # IMU samples in one X-Motion header; the board sends 10 per second
DASHBOARD_TOOLS = ("goto", "follow", "walk", "walk_straight", "walk_circle", "emotion", "gimbal", "prompt", "face_tracking",
                   "imu_mode")
INBOX_PATHS = ("/api/picture", "/api/speech", "/api/stick")


def json_object(body: bytes) -> dict:
    try:
        message = json.loads(body)
    except ValueError:
        return {}
    return message if isinstance(message, dict) else {}


def snapshot_of(headers) -> tuple[int, list[float] | None]:
    """The capture age and the gravity of a snapshot, from its headers. ValueError names a wrong header."""
    age, gravity = headers.get("X-Snapshot-Age-Ms"), headers.get("X-Gravity")
    try:
        age_ms = int(age) if age is not None else 0
    except ValueError:
        raise ValueError(f"X-Snapshot-Age-Ms must be whole milliseconds, not {age!r}") from None
    if not 0 <= age_ms <= MAX_AGE_MS:
        raise ValueError(f"X-Snapshot-Age-Ms must be 0 to {MAX_AGE_MS}, not {age_ms}")
    if gravity is None:
        return age_ms, None
    try:
        vector = [float(part) for part in gravity.split(",")]
    except ValueError:
        vector = []
    size = math.sqrt(sum(v * v for v in vector)) if len(vector) == 3 else 0.0
    if not math.isfinite(size) or size < 0.1:
        raise ValueError(f"X-Gravity must be three numbers x,y,z that are not all near 0, not {gravity!r}")
    return age_ms, [round(v / size, 4) for v in vector]


def motion_of(headers, now: int) -> list[tuple[int, float, float]]:
    """The IMU samples of a snapshot (X-Motion), as (station time, yaw_deg, shake), oldest first. ValueError names a
    wrong header."""
    text = headers.get("X-Motion")
    if text is None:
        return []
    samples = []
    for part in text.split(";"):
        try:
            age, yaw, shake = (float(value) for value in part.split(","))
        except ValueError:
            raise ValueError(f"X-Motion must be samples age_ms,yaw_deg,shake joined by ';', not {part[:40]!r}") from None
        if not (math.isfinite(yaw) and 0 <= age <= MAX_AGE_MS and 0 <= shake < math.inf):
            raise ValueError(f"X-Motion needs an age of 0 to {MAX_AGE_MS} ms, a finite yaw and a shake of 0 or more, "
                             f"not {part[:40]!r}")
        samples.append((now - round(age), yaw, shake))
    if len(samples) > MAX_MOTION:
        raise ValueError(f"X-Motion has {len(samples)} samples; at most {MAX_MOTION}")
    return sorted(samples)


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"
    # The header and the body of an answer are two writes. With Nagle, the body waits for the ACK of the header,
    # and a device that delays its ACK (the voice stick) gets each answer up to 200 ms late.
    disable_nagle_algorithm = True
    tracker: Tracker
    fleet: Fleet
    chat: Chat
    voice: Voice | None  # None: station.toml has no [voice]
    mode: str
    hosts: set          # the Host values of the loopback server
    token: str | None   # None: the loopback server. A text: the inbox on the network: pictures and speech only
    senders: dict       # camera name -> network address of its last picture; shared by both servers
    recorder: Recorder | None   # keeps the IMU samples of a session (--record)

    def log_message(self, *args) -> None:
        pass

    def reply(self, status: int, body=b"", kind: str = "application/json") -> None:
        if not isinstance(body, bytes):
            body = json.dumps(body).encode()
        self.send_response(status)
        self.send_header("Content-Type", kind)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def foreign(self) -> bool:
        """A web page of another site must not reach the station through a host name that points to this Mac."""
        if self.headers.get("Host") in self.hosts:
            return False
        self.reply(403, {"error": "open the station by its own address"})
        return True

    # ---- GET ----------------------------------------------------------------------------------------------------

    def do_GET(self) -> None:
        if self.token is not None:
            self.reply(404, {"error": "this port takes pictures, speech and stick readings only"})
            return
        if self.foreign():
            return
        url = urlparse(self.path)
        path = url.path
        if path in PAGES:
            self.reply(200, (WEB / PAGES[path]).read_bytes(), "text/html; charset=utf-8")
        elif path == "/api/venue":
            venue = self.tracker.venue
            self.reply(*((200, venue) if venue else (503, {"error": "the map is still loading"})))
        elif path == "/api/state":
            self.reply(200, {"now": self.tracker.clock(), "mode": self.mode, "chat": self.chat.available,
                             "voice": self.voice is not None,
                             **self.fleet.get_state()})
        elif path == "/api/events":
            self.events(parse_qs(url.query).get("log") == ["1"])
        elif path == "/api/frame":
            self.frame(parse_qs(url.query).get("camera", [""])[0])
        elif path.startswith("/api/venue3d/") and path.rsplit("/", 1)[1] in VENUE3D_FILES:
            name = path.rsplit("/", 1)[1]
            if (VENUE3D / name).exists():
                self.reply(200, (VENUE3D / name).read_bytes(), VENUE3D_FILES[name])
            else:
                self.reply(404, {"error": "the 3D view is not built: run robomap/mapping/splat_clean.py"})
        else:
            self.reply(405 if path == "/mcp" else 404, {"error": "not here"})

    def frame(self, camera: str) -> None:
        frame = self.tracker.frame(camera)
        if frame is None:
            known = self.tracker.camera_state(camera) is not None
            self.reply(404, {"error": f"camera {camera!r} sent no picture yet" if known else
                             f"no camera with the name {camera!r}"})
            return
        self.send_response(200)
        self.send_header("Content-Type", "image/jpeg")
        self.send_header("Content-Length", str(len(frame.jpeg)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Frame-N", str(frame.n))
        self.send_header("X-Frame-Taken", str(frame.taken))
        self.end_headers()
        self.wfile.write(frame.jpeg)

    def events(self, log: bool) -> None:
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Connection", "close")
        self.end_headers()
        self.close_connection = True
        inbox = self.tracker.listen()
        if log:
            self.fleet.journal.listen(inbox)
        try:
            while True:
                try:
                    event = inbox.get(timeout=15)
                except queue.Empty:
                    self.wfile.write(b": ping\n\n")
                else:
                    if event is None:
                        return
                    self.wfile.write(f"data: {json.dumps(event)}\n\n".encode())
                self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError):
            pass
        finally:
            self.tracker.unlisten(inbox)
            self.fleet.journal.unlisten(inbox)

    # ---- POST ---------------------------------------------------------------------------------------------------

    def do_POST(self) -> None:
        started = self.tracker.clock()            # before the body, which takes seconds on a slow WiFi
        url = urlparse(self.path)
        length = int(self.headers.get("Content-Length") or 0)
        if length > MAX_BODY:
            self.close_connection = True
            self.reply(413, {"error": f"more than {MAX_BODY} bytes"})
            return
        body = self.rfile.read(length)
        kind = self.headers.get_content_type()
        if self.token is not None:
            sent = self.headers.get("Authorization", "")
            if url.path not in INBOX_PATHS:
                self.reply(404, {"error": "this port takes pictures, speech and stick readings only"})
            elif not hmac.compare_digest(sent.encode(), f"Bearer {self.token}".encode()):
                self.reply(401, {"error": "send the inbox token: Authorization: Bearer <token>"})
            elif url.path == "/api/speech":
                self.speech(body, kind)
            elif url.path == "/api/stick":
                self.stick(body, kind)
            else:
                self.picture(parse_qs(url.query), body, kind, started)
            return
        if self.foreign():
            return
        if url.path == "/api/picture":
            self.picture(parse_qs(url.query), body, kind, started)
        elif url.path == "/api/speech":
            self.speech(body, kind)
        elif kind != "application/json":      # a form of another site cannot send this type
            self.reply(415, {"error": "send application/json"})
        elif url.path == "/api/stop":
            self.fleet.press_stop()
            self.reply(200, self.fleet.get_state())
        elif url.path == "/api/release":
            self.fleet.release()
            self.reply(200, self.fleet.get_state())
        elif url.path == "/api/chat":
            self.talk(body)
        elif url.path in ("/api/sim/add", "/api/sim/remove"):
            self.sim(url.path, json_object(body))
        elif url.path == "/api/gorino/run":
            self.walk_run(json_object(body))
        elif url.path == "/api/simulate":
            self.simulate(json_object(body))
        elif url.path == "/api/gorino/drive":
            self.drive(json_object(body))
        elif url.path == "/api/command":
            self.dashboard_command(json_object(body))
        elif url.path == "/mcp":
            self.rpc(json.loads(body))
        else:
            self.reply(404, {"error": "not here"})

    def sim(self, path: str, message: dict) -> None:
        try:
            if path == "/api/sim/add":
                self.fleet.add_sim()
            else:
                self.fleet.remove_sim(str(message.get("robot", "")))
        except Refused as refusal:
            self.reply(409, {"error": str(refusal)})
            return
        self.reply(200, self.fleet.get_state())

    def walk_run(self, message: dict) -> None:
        try:
            self.fleet.walk_run(str(message.get("robot", "")), str(message.get("action", "")))
        except Refused as refusal:
            self.reply(409, {"error": str(refusal)})
            return
        self.reply(200, self.fleet.get_state())

    def simulate(self, message: dict) -> None:
        if not isinstance(message.get("simulated"), bool):
            self.reply(400, {"error": "simulated must be true or false"})
            return
        try:
            self.fleet.simulate(str(message.get("robot", "")), message["simulated"])
        except Refused as refusal:
            self.reply(409, {"error": str(refusal)})
            return
        self.reply(200, self.fleet.get_state())

    def drive(self, message: dict) -> None:
        try:
            self.fleet.drive(str(message.get("robot", "")), message.get("forward"), message.get("turn"))
        except Refused as refusal:
            self.reply(409, {"error": str(refusal)})
            return
        self.reply(200, {})

    def dashboard_command(self, message: dict) -> None:
        tool, arguments = message.get("tool"), message.get("arguments")
        if tool not in DASHBOARD_TOOLS or not isinstance(arguments, dict):
            self.reply(400, {"error": f"tool must be one of {', '.join(DASHBOARD_TOOLS)}; arguments must be an object"})
            return
        try:
            answer = self.fleet.call(tool, arguments, by="dashboard")
        except Refused as refusal:
            self.reply(409, {"error": str(refusal)})
            return
        self.reply(200, {**self.fleet.get_state(), "answer": answer})

    def talk(self, body: bytes) -> None:
        try:
            message = json.loads(body)
        except ValueError:
            message = None
        try:
            answer = self.chat.ask(message.get("text") if isinstance(message, dict) else None)
        except ChatRefused as refusal:
            self.reply(refusal.status, {"error": str(refusal)})
            return
        self.reply(200, {"answer": answer})

    def picture(self, query: dict, jpeg: bytes, kind: str, started: int) -> None:
        """started: the station time at which the headers of the request came. The ages in the headers end there."""
        camera = query.get("camera", [""])[0]
        if kind != "image/jpeg" or not jpeg:      # a page of another site cannot send this type without asking first
            self.reply(415, {"error": "send the JPEG bytes with Content-Type: image/jpeg"})
            return
        now = self.tracker.clock()
        try:
            age_ms, gravity = snapshot_of(self.headers)
            motion = motion_of(self.headers, started)
        except ValueError as error:
            self.reply(400, {"error": str(error)})
            return
        reply = Reply() if query.get("wait", ["0"])[0] == "1" else None
        try:
            if motion:                            # first: the fix of this picture needs the samples up to it
                self.tracker.move(camera, motion)
            self.tracker.submit(camera, jpeg, reply, age_ms + now - started, gravity)
        except UnknownCamera:
            self.reply(404, {"error": f"no camera with the name {camera!r} in station.toml"})
            return
        if motion and self.recorder:
            self.recorder.add_motion(camera, now, motion)
        address = self.client_address[0]
        if self.senders.get(camera) != address:     # a board on WiFi gets its address from the network: show it
            self.senders[camera] = address
            print(f"[station] camera {camera}: pictures come from {address}", flush=True)
        if reply is None:
            self.reply(202, {"queued": True})
        elif not reply.done.wait(ANSWER_WAIT_S):
            self.reply(504, {"error": f"no answer from the locator within {ANSWER_WAIT_S} s"})
        else:
            self.reply(502 if "error" in reply.answer else 200, reply.answer)

    def stick(self, body: bytes, kind: str) -> None:
        if kind != "application/json":
            self.reply(415, {"error": "send application/json"})
            return
        try:
            answer = self.fleet.stick_reading(json_object(body))
        except ValueError as error:
            self.reply(400, {"error": str(error)})
            return
        self.reply(200, answer)

    def speech(self, audio: bytes, kind: str) -> None:
        if self.voice is None:
            self.reply(404, {"error": "voice commands are off: station.toml has no [voice] section"})
        elif not kind.startswith("audio/") or not audio:     # a page of another site cannot send this type without asking
            self.reply(415, {"error": "send the audio bytes with Content-Type: audio/... (WAV, WebM, Ogg or MP4)"})
        else:
            try:
                heard = self.voice.command(audio)
            except SpeechError as error:
                self.reply(502, {"error": str(error)})
            else:
                self.reply(502 if "error" in heard else 200, heard)

    def rpc(self, message: dict) -> None:
        """Model Context Protocol, streamable HTTP: one JSON-RPC request in, one JSON answer out."""
        method, ident = message.get("method"), message.get("id")
        if ident is None:                 # a notification needs no answer
            self.reply(202)
            return
        if method == "initialize":
            asked = message["params"].get("protocolVersion")
            result = {"protocolVersion": asked if asked in MCP_VERSIONS else MCP_VERSIONS[0],
                      "capabilities": {"tools": {}}, "serverInfo": {"name": "fleet", "version": "1"}}
        elif method == "ping":
            result = {}
        elif method == "tools/list":
            result = {"tools": self.fleet.specs()}
        elif method == "tools/call":
            params = message["params"]
            try:
                answer, refused = self.fleet.call(params["name"], params.get("arguments", {})), False
            except Refused as refusal:
                answer, refused = {"error": str(refusal)}, True
            result = {"content": [{"type": "text", "text": json.dumps(answer)}], "isError": refused}
        else:
            self.reply(200, {"jsonrpc": "2.0", "id": ident,
                             "error": {"code": -32601, "message": f"unknown method {method}"}})
            return
        self.reply(200, {"jsonrpc": "2.0", "id": ident, "result": result})


class Server(ThreadingHTTPServer):
    daemon_threads = True

    def handle_error(self, request, client_address) -> None:
        """A client that drops its connection, such as a camera that closes a kept-alive socket, is not an error."""
        if isinstance(sys.exception(), ConnectionError):
            return
        super().handle_error(request, client_address)


def serve(tracker: Tracker, fleet: Fleet, chat: Chat, mode: str, port: int,
          inbox: tuple[str, int, str] | None = None, voice: Voice | None = None,
          recorder: Recorder | None = None) -> list[Server]:
    """Start the loopback server and, with inbox = (address, port, token), the inbox on the network. The inbox
    takes pictures and speech with the token; the chat and everything else come through the loopback server."""
    shared = {"tracker": tracker, "fleet": fleet, "chat": chat, "mode": mode, "voice": voice, "senders": {},
              "recorder": recorder,
              "hosts": {f"{host}:{port}" for host in ("127.0.0.1", "localhost", "host.docker.internal")}}
    servers = []
    for address, number, token in [("127.0.0.1", port, None), *([inbox] if inbox else [])]:
        handler = type("StationHandler", (Handler,), {**shared, "token": token})
        try:
            server = Server((address, number), handler)
        except OSError as error:
            for started in servers:
                started.server_close()
            raise OSError(f"port {number} on this Mac is busy ({error}); set another port in station.toml") from error
        threading.Thread(target=server.serve_forever, daemon=True).start()
        servers.append(server)
    return servers

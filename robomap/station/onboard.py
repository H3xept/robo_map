"""A client of the Onboard Web Console: the web page that the Onboard software of a Gorino robot serves.

The Console has no API for other programs. The station sends the same requests as the page of the Console
(apps/operator-console of github.com/mimicverse/onboard, release m3-linux-v0.2.1):

  GET  /                           the page: the instance of the Console, the origin of its pictures, and its backend
                                   ("Board runtime" = the real robot, "MuJoCo simulation" = the simulator)
  GET  /api/motion/actions         the skills that the Console can run
  POST /api/motion/prepare         the walk skill -> the walk run: its ID (`original`), the request, a session
  POST /api/motion/pulse           the heartbeat of the session. Without it, the Console cancels the run.
  POST /api/motion/submit          the request of the run -> the task
  POST /api/motion/start/prepare   the first Start of the run, or a new speed -> one Start: its ID and the request
  POST /api/motion/start/submit    the request of the Start
  POST /api/motion/start/original  the ID of a Start -> the state of that Start
  GET  /api/task-handbacks/<task>  the state of the run on the robot: phase, speed, range of the speed, `settled`
  POST /api/motion/cancel          the ID of the run: the robot ends the run and switches its motors off
  GET  /api/media/camera           the newest picture of the camera: NV12 or JPEG

Each request has the header Origin with the origin of the Console and the header X-Console-Instance. A Console that
restarted has a new instance: it answers 409 with X-Console-Changed, and the client reads the page again.

A request without an answer has an unknown result: the Console may have done it. The client raises Unreachable and
never sends the request again by itself. The caller decides.
"""
import http.client
import json
import math
import ssl
import subprocess
import time
import urllib.error
import urllib.request
from dataclasses import dataclass
from html.parser import HTMLParser

SKILL = "bipedal_walk"
TIMEOUT_S = 3.0
# [gorino] target -> the backend that the page of the Console names. "m3 walk session" is the page of
# robomap/devices/gorino_sidecar.py: it answers as a Console, for a robot that walks with the program m3.
BACKENDS = {"robot": "Board runtime", "simulation": "MuJoCo simulation", "m3": "m3 walk session"}
ENDED = ("Finished", "Failed", "Interrupted", "Cancelled", "TimedOut")       # states of a Start that is over
NOT_ADMITTED = ("NotAdmitted", "Expired", "Cancelled", "CapacityUnavailable")   # the Console has no task for the run
BYTES = "application/octet-stream"


class ConsoleError(Exception):
    """The Console did not do what the station asked. The text says why."""


class Unreachable(ConsoleError):
    """No answer. The Console may have done what the request asked."""


class Refused(ConsoleError):
    """The Console answered with an error. `status` is the HTTP status, `disposition` the reason code of the Console."""

    def __init__(self, status: int, detail: str, disposition: str = ""):
        super().__init__(detail)
        self.status, self.disposition = status, disposition


class Changed(Refused):
    """The Console restarted: its page has a new instance, and it knows no session of the old one."""


class Unexpected(ConsoleError):
    """The Console answered, but not with what its page expects."""


@dataclass(frozen=True)
class Page:
    instance: str                 # changes with each start of the Console
    media: str                    # origin of the pictures; "" = the origin of the Console
    backend: str                  # "Board runtime" or "MuJoCo simulation"


@dataclass(frozen=True)
class Stage:
    """One prepared request of the Console: the ID that names it, and the bytes to submit."""
    original: bytes
    request: bytes


@dataclass(frozen=True)
class Prepared:
    stage: Stage
    session: str                  # the station proves with it that it owns the run
    heartbeat_s: float            # the Console wants a pulse this often


@dataclass(frozen=True)
class Live:
    """The walk of the robot in a run, while the robot takes a new speed."""
    mode: str
    grant: str
    generation: str
    forward: tuple[int, int]      # the range of the forward speed, in mm/s
    yaw: tuple[int, int]          # the range of the turn rate, in mrad/s; positive turns to the left
    adopted: tuple[int, int] | None   # the speed that the robot follows now: (mm/s, mrad/s). None before the first.
    step: tuple[int, int] = (1, 1)    # the robot takes only multiples of these: (mm/s, mrad/s)


@dataclass(frozen=True)
class Frame:
    data: bytes
    jpeg: bool                    # False: NV12, `stride` bytes per row
    width: int
    height: int
    stride: int
    sequence: str


class PageParser(HTMLParser):
    def __init__(self):
        super().__init__()
        self.meta: dict[str, str] = {}
        self.backend = ""
        self.inside = False

    def handle_starttag(self, tag, attrs):
        attrs = dict(attrs)
        if tag == "meta" and attrs.get("name"):
            self.meta[attrs["name"]] = attrs.get("content") or ""
        self.inside = tag == "span" and "backend" in (attrs.get("class") or "").split()

    def handle_data(self, data):
        if self.inside:
            self.backend += data

    def handle_endtag(self, tag):
        self.inside = False


class NoRedirect(urllib.request.HTTPRedirectHandler):
    def redirect_request(self, *args, **kwargs):
        return None               # a command for the robot goes to the configured Console, or nowhere


class Console:
    def __init__(self, origin: str, ca_file: str = "", clock=time.monotonic, timeout: float = TIMEOUT_S):
        self.origin, self.clock, self.timeout = origin.rstrip("/"), clock, timeout
        handlers = [urllib.request.ProxyHandler({}), NoRedirect()]          # the robot is on the local network
        if ca_file:
            handlers.append(urllib.request.HTTPSHandler(context=ssl.create_default_context(cafile=ca_file)))
        self.opener = urllib.request.build_opener(*handlers)
        self.page: Page | None = None
        self.heard = -math.inf        # time of the newest answer of the Console, on `clock`

    # ---- requests -----------------------------------------------------------------------------------------------

    def send(self, url: str, body: bytes | None = None, kind: str = BYTES, session: str | None = None):
        """One request: POST with a body, GET without. Returns the body and the headers of a 200 answer."""
        headers = {"Origin": self.origin}
        page = self.page
        if page:
            headers["X-Console-Instance"] = page.instance
        if body is not None:
            headers["Content-Type"] = kind
        if session is not None:
            headers["X-Motion-Session"] = session
        request = urllib.request.Request(url, body, headers, method="GET" if body is None else "POST")
        try:
            with self.opener.open(request, timeout=self.timeout) as response:
                data = response.read()
                self.heard = self.clock()
                return data, response.headers
        except urllib.error.HTTPError as error:
            with error:
                try:
                    problem = json.loads(error.read())
                except (OSError, ValueError, http.client.HTTPException):
                    problem = None
            self.heard = self.clock()
            problem = problem if isinstance(problem, dict) else {}
            detail = str(problem.get("detail") or f"HTTP {error.code} {error.reason}")
            if error.code == 409 and error.headers.get("X-Console-Changed") == "true":
                if self.page is page:
                    self.page = None
                raise Changed(409, detail) from None
            raise Refused(error.code, detail, str(problem.get("disposition") or "")) from None
        except (OSError, http.client.HTTPException) as error:
            raise Unreachable(f"no answer from {self.origin}: {getattr(error, 'reason', None) or error}") from None

    def load(self) -> Page:
        """Read the page of the Console again."""
        self.page = None
        parser = PageParser()
        parser.feed(self.send(f"{self.origin}/")[0].decode(errors="replace"))
        instance = parser.meta.get("console-instance", "")
        if not instance or "media-origin" not in parser.meta:
            raise Unexpected(f"the page at {self.origin}/ is not an Onboard Web Console")
        self.page = Page(instance, parser.meta["media-origin"].rstrip("/"), parser.backend.strip())
        return self.page

    def call(self, path: str, body: bytes | None = None, kind: str = BYTES, session: str | None = None) -> dict:
        """One request of the API. Returns the JSON object of the answer."""
        if self.page is None:
            self.load()
        try:
            answer = json.loads(self.send(self.origin + path, body, kind, session)[0])
        except ValueError:
            answer = None
        if not isinstance(answer, dict):
            raise Unexpected(f"{path} did not answer with a JSON object")
        return answer

    # ---- the walk run -------------------------------------------------------------------------------------------

    def manual_skills(self) -> list:
        """The skills that a program steers while they run."""
        skills = self.call("/api/motion/actions").get("manual_actions", [])
        return skills if isinstance(skills, list) else []

    def prepare(self) -> Prepared:
        """Open the walk run. The Console refuses with 409 while an older run is not over on the robot."""
        answer = self.call("/api/motion/prepare", SKILL.encode(), "text/plain", "")
        session, beat = answer.get("session"), answer.get("heartbeat_ms")
        if not isinstance(session, str) or not session or type(beat) not in (int, float) or beat <= 0:
            raise Unexpected("the Console prepared the walk run without a session")
        return Prepared(stage_of(answer), session, beat / 1000)

    def pulse(self, session: str) -> None:
        self.call("/api/motion/pulse", b"", session=session)

    def submit(self, session: str, request: bytes) -> int:
        """Send the walk run to the robot. Returns the number of its task."""
        task = self.call("/api/motion/submit", request, session=session).get("task_id")
        if type(task) is not int or task < 1:
            raise Unexpected("the Console took the walk run without a task number")
        return task

    def prepare_start(self, session: str, live: Live | None = None, speed: tuple[int, int] = (0, 0)) -> Stage:
        """Prepare the first Start of the run (without `live`), or a new speed: (mm/s forward, mrad/s to the left)."""
        if live is None:
            return stage_of(self.call("/api/motion/start/prepare", SKILL.encode(), "text/plain", session))
        update = {"mode": live.mode, "grant": live.grant, "device_generation": live.generation,
                  "target": {"forward_mm_per_s": speed[0], "lateral_mm_per_s": 0, "yaw_mrad_per_s": speed[1]}}
        return stage_of(self.call("/api/motion/start/prepare", json.dumps(update).encode(), "application/json", session))

    def submit_start(self, session: str, request: bytes) -> None:
        self.call("/api/motion/start/submit", request, session=session)

    def start_state(self, session: str, original: bytes) -> str:
        """The state of one Start. It is over when the state is one of ENDED."""
        return str(self.call("/api/motion/start/original", original, session=session).get("state"))

    def handback(self, task: int) -> tuple[bool, Live | None, str]:
        """The state of the run on the robot: True when the run is over and the robot gave its motors back, the
        walk while the robot takes a new speed, and the reason of the robot for the end of the run ("" when it
        gave none)."""
        answer = self.call(f"/api/task-handbacks/{task}")
        executions = answer.get("executions")
        first = executions[0] if isinstance(executions, list) and executions and isinstance(executions[0], dict) else {}
        detail = answer.get("detail")
        return answer.get("settled") is True, live_of(first.get("locomotion")), detail if isinstance(detail, str) else ""

    def cancel(self, original: bytes) -> int | None:
        """End the walk run: the robot switches its motors off. Returns the number of the task, or None when the
        robot never got the run."""
        answer = self.call("/api/motion/cancel", original)
        if answer.get("disposition") == "PreventedAdmission":
            return None
        task = answer.get("task_id")
        if type(task) is not int or task < 1:
            raise Unexpected("the Console cancelled the walk run without a task number")
        return task

    # ---- the camera ---------------------------------------------------------------------------------------------

    def frame(self) -> Frame:
        """The newest picture of the camera. Refused with 404: the Console has no camera; with 503: no picture yet."""
        page = self.page or self.load()
        data, headers = self.send(f"{page.media or self.origin}/api/media/camera")
        try:
            width, height, stride = (int(headers[f"X-Camera-{name}"]) for name in ("Width", "Height", "Stride"))
        except (TypeError, ValueError):
            raise Unexpected("the picture of the camera has no size") from None
        return Frame(data, headers.get_content_type() == "image/jpeg", width, height, stride,
                     headers.get("X-Camera-Sequence", ""))


def stage_of(answer: dict) -> Stage:
    try:
        return Stage(bytes(answer["original"]), bytes(answer["request"]))
    except (KeyError, TypeError, ValueError):
        raise Unexpected("the Console prepared a request without its bytes") from None


def live_of(walk) -> Live | None:
    """The walk of a handback, when the robot takes a new speed now: it walks, or it stands in the walk."""
    if not isinstance(walk, dict) or walk.get("phase") not in ("Walking", "Supporting"):
        return None
    mode, grant, generation, limits = walk.get("mode"), walk.get("grant"), walk.get("device_generation"), walk.get("walk_control")
    if not (isinstance(mode, str) and mode and isinstance(grant, str) and grant.isdecimal()
            and isinstance(generation, str) and generation.isdecimal() and isinstance(limits, dict)):
        return None
    ranges, steps = [], []
    for axis, grid in (("forward_m_per_s", "forward_step_m_per_s"), ("yaw_rad_per_s", "yaw_step_rad_per_s")):
        low, high = finite(limits.get(axis), 2) or (1, -1)
        if not low <= 0 <= high:
            return None
        ranges.append((math.ceil(low * 1000), math.floor(high * 1000)))     # as the page of the Console rounds
        step = finite([limits.get(grid)], 1)                                # only the sidecar of the m3 walk names one
        steps.append(max(1, round(step[0] * 1000)) if step and step[0] > 0 else 1)
    adoption = walk.get("last_adoption")
    velocity = adoption.get("commanded_velocity") if isinstance(adoption, dict) else None
    speed = finite([velocity.get("forward_m_per_s"), velocity.get("yaw_rad_per_s")], 2) if isinstance(velocity, dict) else None
    return Live(mode, grant, generation, ranges[0], ranges[1], speed and (round(speed[0] * 1000), round(speed[1] * 1000)),
                (steps[0], steps[1]))


def finite(values, count: int) -> list[float] | None:
    ok = (isinstance(values, list) and len(values) == count
          and all(type(v) in (int, float) and math.isfinite(v) for v in values))
    return values if ok else None


def jpeg_of(frame: Frame, ffmpeg: str = "ffmpeg") -> bytes:
    """The picture as a JPEG. An NV12 picture goes through ffmpeg. Raises ValueError for a picture that ffmpeg
    cannot read, and OSError when the Mac has no ffmpeg."""
    if frame.jpeg:
        return frame.data
    width, height, stride = frame.width, frame.height, frame.stride
    if not (0 < width <= stride and height > 0 and height % 2 == 0 and len(frame.data) >= stride * height * 3 // 2):
        raise ValueError(f"the NV12 picture of {width}x{height} (stride {stride}) has {len(frame.data)} bytes")
    crop = ["-vf", f"crop={width}:{height}:0:0"] if stride != width else []
    try:
        done = subprocess.run(
            [ffmpeg, "-loglevel", "error", "-f", "rawvideo", "-pixel_format", "nv12", "-video_size", f"{stride}x{height}",
             "-i", "pipe:0", *crop, "-frames:v", "1", "-f", "image2pipe", "-c:v", "mjpeg", "-q:v", "3", "pipe:1"],
            input=frame.data[:stride * height * 3 // 2], capture_output=True, timeout=10)
    except FileNotFoundError:
        raise OSError("the Mac has no ffmpeg (brew install ffmpeg): the camera of the robot sends NV12 pictures") from None
    except subprocess.TimeoutExpired:
        raise ValueError("ffmpeg did not convert the NV12 picture in 10 s") from None
    if done.returncode or not done.stdout:
        raise ValueError(f"ffmpeg did not convert the NV12 picture: {done.stderr.decode(errors='replace').strip()[-200:]}")
    return done.stdout

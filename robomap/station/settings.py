"""The settings of the station, from station.toml. station.example.toml explains every key."""
import re
import shlex
import tomllib
import urllib.parse
from dataclasses import dataclass, field, fields
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]      # the repository
DATA = ROOT / "data"                            # recordings and build results; git ignores this folder
NAME = re.compile(r"^[A-Za-z0-9_-]{1,40}$")     # camera and robot names: safe in a shell command and in a file name
CAMERA_KINDS = ("maixcam-usb", "push", "gorino")
GORINO_TARGETS = ("robot", "simulation", "m3")


class SettingsError(Exception):
    """station.toml has a mistake. The text names the key."""


@dataclass
class Locator:
    """[locator]: the locate services, one per camera, on this Mac. Relative paths start at the repository."""
    root: str = "data/map"                          # the data root: out/neural (the map) and out/floor.json
    python: str = ".venv-locator/bin/python"        # a Python with torch, lightglue and pycolmap
    radius: float = 8.0                             # metres around the last fix that a locator searches
    top_near: int = 10                              # map frames matched with a picture near the last fix
    top_lost: int = 20                              # map frames matched with a picture of a camera without a fix


@dataclass
class Mount:
    """Where a camera sits on the body of its wearer. robomap/locator/mount.py uses it."""
    yaw_deg: float = 0.0                            # camera direction relative to the wearer's forward; 90 = to the left
    forward_m: float = 0.0                          # camera position relative to the wearer's centre: to the front,
    left_m: float = 0.0                             # and to the left


@dataclass
class Camera:
    name: str
    kind: str                                       # maixcam-usb: the station starts the camera over ssh; push: the device
    #                                                 posts; gorino: the station reads the Onboard Console of [gorino]
    focal_px: float                                 # calibrated focal length, in pixels at the size of the pictures it sends
    min_inliers: int = 30                           # fewest inliers of a pose for a fix; 12 or more (docs/runbook.md)
    host: str = ""                                  # maixcam-usb only; empty: the board on the USB cable (ssh.usb_board)
    fps: float = 2.0                                # maixcam-usb, gorino, and the board app that robomap.station.board installs
    mount: Mount | None = None                      # [camera.mount]: the camera is worn on the body


@dataclass
class Inbox:
    port: int = 8781
    bind: str = "0.0.0.0"
    token: str = ""


@dataclass
class Arm:
    host: str
    name: str = "arm"
    wave: str = "wave"                              # the motion robomap/station/motions/<wave>.json
    # The board where the arm draws a graph: a vertical rectangle in front of the arm, seen by a person who faces it.
    board_forward_m: float = 0.40                   # distance in front of the axis of the base joint
    board_up_m: float = 0.42                        # height of its centre above the foot of the arm
    board_width_m: float = 0.30
    board_height_m: float = 0.20
    board_left_m: float = 0.0                       # its centre to the left of the axis of the base joint
    simulated: bool = False                         # start on the simulator of the station (simulated/), not the robot


@dataclass
class So101:
    """[so101]: the Seeed Studio SO-101 arm on the USB cable of this Mac. robomap/station/so101.py uses it."""
    port: str                                       # the serial port of its bus servo board: /dev/cu.usbmodem...
    name: str = "so101"
    wave: str = "so101-wave"                        # the motion robomap/station/motions/<wave>.json
    simulated: bool = False                         # start on the simulator of the station (simulated/), not the robot


@dataclass
class Shoulder:
    host: str
    name: str = "shoulder"
    dashboard_port: int = 8765                      # port of the robot dashboard on the loopback of the Orange Pi
    local_port: int = 8765                          # the Mac end of the ssh tunnel to that port
    camera: str = ""                                # name of the camera that this robot carries


@dataclass
class Polybot:
    host: str
    name: str = "polybot"
    camera: str = ""
    host_key_alias: str = ""                        # existing trusted SSH identity when the Pi changes networks
    simulated: bool = False                         # start on the simulator of the station (simulated/), not the robot


@dataclass
class Gorino:
    """[gorino]: a robot that walks on two legs and has a camera in its head. robomap/station/gorino.py uses it."""
    console: str                                    # the address of the Onboard Web Console of the robot
    camera: str                                     # the [[camera]] of the kind gorino: the camera in its head
    name: str = "gorino"
    target: str = "robot"                           # robot: the real robot; simulation: the simulator of Onboard;
    #                                                 m3: a robot with robomap/devices/gorino_sidecar.py
    speed_m_s: float = 0.2                          # the fastest walk, and
    turn_deg_s: float = 20.0                        # the fastest turn that the station asks for
    clearance_m: float = 0.5                        # a way of goto and follow stays this far from the walls
    ca_file: str = ""                               # certificate authority of an https Console with a private certificate
    simulated: bool = False                         # start on the simulator of the station (simulated/), not the robot


@dataclass
class Lamp:
    host: str = "lamp-340d.local"                    # public label suffix, not an SDK password
    name: str = "lamp"
    control: bool = False                           # the paired control link: lamp_move, and IMU mode with [inbox] token
    pairing: str = ""                               # optional exact paired lamp ID; otherwise match host
    simulated: bool = False                         # start on the simulator of the station (simulated/), not the robot


@dataclass
class Robot:
    """[[robot]]: a robot that carries a camera and takes no command. robomap/station/camera_robot.py uses it."""
    name: str
    camera: str = ""                                # the [[camera]] that this robot carries; default: the robot name
    simulated: bool = False                         # start on the simulator of the station (simulated/), not the robot


@dataclass
class Voice:
    # The command of a Python that has parakeet-mlx; the station adds "-m robomap.voice.transcriber --model <model>"
    python: str = "uv run --no-project --python 3.12 --with parakeet-mlx==0.8.0 python"
    model: str = "mlx-community/parakeet-tdt-0.6b-v3"   # v3 hears 25 European languages; -v2 hears English only


@dataclass
class Stick:
    """[stick]: the voice stick sends over Bluetooth, not WiFi. robomap/station/stick_link.py runs the bridge."""
    # The command of a Python that has bleak; the station adds "-m robomap.voice.stick_bridge --inbox <address>"
    python: str = "uv run --no-project --python 3.12 --with bleak==3.1.0 python"


@dataclass
class Station:
    port: int = 8780                                # the dashboard and the agent tools, on the loopback of the Mac
    gateway: str = "http://127.0.0.1:18789"         # the OpenClaw Gateway


@dataclass
class Settings:
    port: int = 8780
    gateway: str = "http://127.0.0.1:18789"         # the OpenClaw Gateway
    locator: Locator = field(default_factory=Locator)
    cameras: list[Camera] = field(default_factory=list)
    inbox: Inbox = field(default_factory=Inbox)
    arm: Arm | None = None
    so101: So101 | None = None
    shoulder: Shoulder | None = None
    polybot: Polybot | None = None
    gorino: Gorino | None = None
    lamp: Lamp | None = None
    robots: list[Robot] = field(default_factory=list)
    voice: Voice | None = None
    stick: Stick | None = None

    def camera(self, name: str) -> Camera | None:
        return next((camera for camera in self.cameras if camera.name == name), None)

    @property
    def push_cameras(self) -> list[Camera]:
        return [camera for camera in self.cameras if camera.kind == "push"]


def build(kind, table: dict, where: str):
    """One settings object from one TOML table. A key that the object does not have is a mistake."""
    if not isinstance(table, dict):
        raise SettingsError(f"[{where}] must be a table")
    known = {f.name: f for f in fields(kind)}
    unknown = sorted(set(table) - set(known))
    if unknown:
        raise SettingsError(f"[{where}] has unknown keys {unknown}. Known keys: {sorted(known)}")
    for key, value in table.items():
        wanted = known[key].type
        ok = (isinstance(value, (int, float)) and not isinstance(value, bool)) if wanted is float else isinstance(value, wanted)
        if not ok:
            raise SettingsError(f"[{where}] {key} must be of type {wanted.__name__}, not {value!r}")
    try:
        return kind(**table)
    except TypeError as error:                  # a key without a default is missing
        raise SettingsError(f"[{where}] {str(error).split(') ', 1)[-1]}") from None


def camera_of(table: dict) -> Camera:
    """One [[camera]], with its [camera.mount] table."""
    if not isinstance(table, dict):
        raise SettingsError("[camera] must be a table")
    camera = build(Camera, {key: value for key, value in table.items() if key != "mount"}, "camera")
    if "mount" in table:
        camera.mount = build(Mount, table["mount"], f"camera {camera.name} mount")
    return camera


def robot_of(table: dict) -> Robot:
    robot = build(Robot, table, "robot")
    robot.camera = robot.camera or robot.name
    return robot


def parse(text: str) -> Settings:
    try:
        raw = tomllib.loads(text)
    except tomllib.TOMLDecodeError as error:
        raise SettingsError(f"not valid TOML: {error}") from None
    unknown = sorted(set(raw) - {"station", "locator", "camera", "inbox", "arm", "so101", "shoulder", "polybot", "gorino",
                                 "lamp", "robot", "voice", "stick"})
    if unknown:
        raise SettingsError(f"unknown sections {unknown}")
    station = build(Station, raw.get("station", {}), "station")
    settings = Settings(port=station.port, gateway=station.gateway,
                        locator=build(Locator, raw.get("locator", {}), "locator"),
                        inbox=build(Inbox, raw.get("inbox", {}), "inbox"),
                        cameras=[camera_of(table) for table in raw.get("camera", [])],
                        arm=build(Arm, raw["arm"], "arm") if "arm" in raw else None,
                        so101=build(So101, raw["so101"], "so101") if "so101" in raw else None,
                        shoulder=build(Shoulder, raw["shoulder"], "shoulder") if "shoulder" in raw else None,
                        polybot=build(Polybot, raw["polybot"], "polybot") if "polybot" in raw else None,
                        gorino=build(Gorino, raw["gorino"], "gorino") if "gorino" in raw else None,
                        lamp=build(Lamp, raw["lamp"], "lamp") if "lamp" in raw else None,
                        robots=[robot_of(table) for table in raw.get("robot", [])],
                        voice=build(Voice, raw["voice"], "voice") if "voice" in raw else None,
                        stick=build(Stick, raw["stick"], "stick") if "stick" in raw else None)
    check(settings)
    return settings


def check(settings: Settings) -> None:
    names = [camera.name for camera in settings.cameras]
    robots = [robot.name for robot in (settings.arm, settings.so101, settings.shoulder, settings.polybot, settings.gorino,
                                       settings.lamp, *settings.robots) if robot]
    for name in names + robots:
        if not NAME.match(name):
            raise SettingsError(f"the name {name!r} must be 1 to 40 letters, digits, - or _")
    # a [[robot]] may have the name of the camera that it carries: that camera shows only as the robot
    shared = {robot.name for robot in settings.robots if robot.camera == robot.name}
    if len(set(names)) != len(names) or len(set(robots)) != len(robots) or set(names) & (set(robots) - shared):
        raise SettingsError("every camera and every robot needs its own name")
    for camera in settings.cameras:
        if camera.kind not in CAMERA_KINDS:
            raise SettingsError(f"camera {camera.name}: kind must be one of {', '.join(CAMERA_KINDS)}")
        if camera.focal_px <= 0:
            raise SettingsError(f"camera {camera.name}: focal_px must be the calibrated focal length in pixels, more than 0")
        if camera.min_inliers < 12:
            raise SettingsError(f"camera {camera.name}: min_inliers must be 12 or more: a pose with fewer inliers "
                                "can come from false matches")
        mount = camera.mount
        if mount and not (-180 <= mount.yaw_deg <= 180 and abs(mount.forward_m) <= 1 and abs(mount.left_m) <= 1):
            raise SettingsError(f"camera {camera.name} mount: yaw_deg must be -180 to 180, and forward_m and left_m "
                                "-1 to 1 (metres from the centre of the wearer)")
    if settings.push_cameras and not settings.inbox.token:
        raise SettingsError("a camera of the kind push needs [inbox] token: the devices send it with each picture")
    carried = [(f"[shoulder] camera = {settings.shoulder.camera!r}", settings.shoulder.camera)] \
        if settings.shoulder and settings.shoulder.camera else []
    if settings.so101 and not re.fullmatch(r"/dev/[A-Za-z0-9._-]+", settings.so101.port):
        raise SettingsError("[so101] port must be the serial port of the arm, such as /dev/cu.usbmodem5B790811081 "
                            "(ls /dev/cu.usbmodem*)")
    if settings.lamp and not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9.-]*", settings.lamp.host):
        raise SettingsError("[lamp] host must be a hostname or IPv4 address, without a URL, password or port")
    if settings.polybot:
        if not settings.polybot.host or settings.polybot.host.startswith("-") or re.search(r"[\x00-\x20\x7f]", settings.polybot.host):
            raise SettingsError("[polybot] host must be one SSH destination, such as orangepi@192.168.117.167")
        if re.search(r"[\x00-\x20\x7f]", settings.polybot.host_key_alias):
            raise SettingsError("[polybot] host_key_alias must be one trusted SSH host name")
        if settings.polybot.camera:
            carried.append((f"[polybot] camera = {settings.polybot.camera!r}", settings.polybot.camera))
    carried += [(f"[[robot]] {robot.name}: camera = {robot.camera!r}", robot.camera) for robot in settings.robots]
    walker = settings.gorino
    if walker:
        try:
            url = urllib.parse.urlsplit(walker.console)
            plain = url.scheme in ("http", "https") and url.hostname and url.port != 0 and not (
                url.username or url.path.strip("/") or url.query or url.fragment)
        except ValueError:
            plain = False
        if not plain:
            raise SettingsError("[gorino] console must be the address of the Onboard Web Console, without a path, "
                                "such as https://gorino.local:8443")
        if walker.target not in GORINO_TARGETS:
            raise SettingsError(f"[gorino] target must be one of {', '.join(GORINO_TARGETS)}")
        if not (0 < walker.speed_m_s <= 1 and 0 < walker.turn_deg_s <= 90 and 0.2 <= walker.clearance_m <= 2):
            raise SettingsError("[gorino] speed_m_s must be more than 0 and at most 1, turn_deg_s more than 0 and at "
                                "most 90, and clearance_m 0.2 to 2")
        carried.append((f"[gorino] camera = {walker.camera!r}", walker.camera))
    for camera in settings.cameras:
        if (camera.kind == "gorino") != bool(walker and walker.camera == camera.name):
            raise SettingsError(f"camera {camera.name}: a camera of the kind gorino is the camera of [gorino], and "
                                "[gorino] camera must name a camera of the kind gorino")
    for where, camera in carried:
        if camera not in names:
            raise SettingsError(f"{where} is not the name of a [[camera]]")
    if len({camera for _, camera in carried}) != len(carried):
        raise SettingsError("a camera can be carried by one robot only")
    for where, part, package in (("voice", settings.voice, "parakeet-mlx"), ("stick", settings.stick, "bleak")):
        if not part:
            continue
        try:
            program = shlex.split(part.python)
        except ValueError as error:
            raise SettingsError(f"[{where}] python is not a command: {error}") from None
        if not program:
            raise SettingsError(f"[{where}] python must name the command of a Python that has {package}")
    if settings.stick and not settings.inbox.token:
        raise SettingsError("[stick] needs [inbox] token: the Bluetooth bridge sends it with each request of the stick")


def load(path: Path | None) -> Settings:
    """The settings of `path`. Without a path: station.toml of the repository, or one MaixCAM2 on the USB cable."""
    if path is None:
        path = ROOT / "station.toml"
        if not path.exists():
            return Settings(cameras=[Camera("maixcam", "maixcam-usb", 745.0)])
    try:
        return parse(path.read_text())
    except OSError as error:
        raise SettingsError(f"cannot read {path}: {error}") from None
    except SettingsError as error:
        raise SettingsError(f"{path}: {error}") from None

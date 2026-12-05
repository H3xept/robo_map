"""Runs on the MaixCAM2 as a MaixPy app that starts at boot: the camera of a person who wears the board on the body.
The board runs on a power bank and joins the WiFi. This program sends one snapshot per send interval to the inbox
of the station.

The station installs it over the USB cable (docs/runbook.md):
  python3 -m robomap.station.board install <camera>
That copies this file to /maixapp/apps/robomap_snapshot/main.py, writes config.json next to it, and makes the
launcher start the app at boot. config.json:
  {"post": "http://<Mac>.local:8781/api/picture?camera=<name>", "token": "<inbox token>", "fps": 2}
The board finds a .local name by multicast DNS, so a new WiFi address of the Mac changes nothing.

A snapshot is the steadiest frame of its send interval. The program reads every camera frame (60 per second) and the
motion sensor (IMU). Walking shakes a worn camera, and the frame with the smallest turn rate has the least blur.
The snapshot goes to the inbox as one HTTP POST of the JPEG, with three headers (robomap/station/server.py):
  X-Snapshot-Age-Ms   the time from the frame to the start of the request; the station subtracts it from the arrival
  X-Gravity           the direction of gravity in camera axes (x right, y down, z forward), from the accelerometer,
                      averaged over about 0.3 s. The locate service refuses a pose that tilts away from it.
  X-Odometry          "run,steps,yaw_deg,sx,sy": the steps and the turns of the wearer since the app started, at the
                      frame (robomap/station/fusion.py). The station fuses them with the positions of the pictures.
A sender thread posts. A newer snapshot replaces one that still waits, so a slow WiFi drops snapshots and never sends
old ones. Without the IMU, the program sends the newest frame, and no gravity and no odometry.

Log: /maixapp/tmp/robomap_snapshot.log (the launcher empties /maixapp/tmp at each boot). Process id:
/tmp/robomap_snapshot.pid; the station ends the app with it before it uses the camera over the USB cable.
Stops on SIGTERM and SIGHUP, and when the launcher asks the app to exit.
Python standard library and the maix library only.
"""
import http.client
import json
import math
import os
import signal
import sys
import threading
import time
import traceback
from urllib.parse import urlsplit

from maix import app, camera

CONFIG = os.path.join(os.path.dirname(os.path.abspath(__file__)), "config.json")
LOG = "/maixapp/tmp/robomap_snapshot.log"
PID = "/tmp/robomap_snapshot.pid"
# Measured on the board maixcam2-fef5 (2026-12-05), from a camera picture with the image the right way up: the camera
# looked 7° above the horizon, and the accelerometer read (-0.2, +9.6, -1.2). The accelerometer reads up (it measures
# the force that holds the board against gravity), so up is camera -y and a little +z.
# So camera x = IMU x, camera y = -IMU y, camera z = -IMU z (the IMU axes and the camera axes are right-handed).
CAMERA_FROM_IMU = (1.0, -1.0, -1.0)
GRAVITY_TAU_S = 0.3         # the gravity average forgets with this time: walking shakes the accelerometer
VERTICAL_TAU_S = 0.05       # the vertical acceleration is smoothed over this time before the step detector
STEP_UP = 1.0               # m/s²: a step is the vertical acceleration rising above this,
STEP_DOWN = -0.6            # after it fell below this
STEP_MIN_S = 0.25           # at most 4 steps per second
STATUS_S = 60               # one status line per minute in the log

stop = threading.Event()


def log(text: str) -> None:
    line = f"{time.strftime('%H:%M:%S')} [snapshot] {text}"
    print(line, file=sys.stderr, flush=True)
    try:
        with open(LOG, "a") as file:
            file.write(line + "\n")
    except OSError:
        pass


class Odometer:
    """Steps and turns of the wearer from the IMU samples, and the average direction of gravity. Python only: the unit
    tests feed it made-up samples.

    yaw_deg is the turn of the board around gravity, counter-clockwise seen from above, like heading_deg on the plan.
    It is the gyroscope component along the up direction, summed over time; it drifts with the gyroscope bias, and
    the station learns that bias. A step is one rise of the vertical acceleration (gravity removed) above STEP_UP
    after a fall below STEP_DOWN. Each step adds a unit vector towards yaw_deg to (sx, sy), so the station gets the
    direction of every step, also of the steps between two snapshots that it never sees."""

    def __init__(self, run: str):
        self.run = run                      # a new name at each start of the app: the totals start at 0 again
        self.up: tuple | None = None        # the average accelerometer reading, IMU axes; it points up
        self.last: float | None = None
        self.vertical, self.armed, self.last_step = 0.0, False, -math.inf
        self.steps, self.yaw_deg, self.sx, self.sy = 0, 0.0, 0.0, 0.0

    def add(self, acc: tuple, gyro: tuple, now: float) -> None:
        """One sample: acc in m/s², gyro in degrees per second, both in IMU axes; now in seconds."""
        dt = 0.0 if self.last is None else now - self.last
        self.last = now
        share = min(1.0, dt / GRAVITY_TAU_S)
        self.up = acc if self.up is None else tuple(u + share * (a - u) for u, a in zip(self.up, acc))
        size = math.sqrt(sum(u * u for u in self.up))
        if size < 1:
            return
        unit = [u / size for u in self.up]
        self.yaw_deg += sum(g * u for g, u in zip(gyro, unit)) * dt
        vertical = sum(a * u for a, u in zip(acc, unit)) - size
        self.vertical += min(1.0, dt / VERTICAL_TAU_S) * (vertical - self.vertical)
        if self.vertical < STEP_DOWN:
            self.armed = True
        elif self.armed and self.vertical > STEP_UP and now - self.last_step >= STEP_MIN_S:
            self.steps += 1
            self.sx += math.cos(math.radians(self.yaw_deg))
            self.sy += math.sin(math.radians(self.yaw_deg))
            self.armed, self.last_step = False, now

    def gravity(self) -> str | None:
        """The X-Gravity header: the unit vector down, in camera axes."""
        if self.up is None:
            return None
        down = [-sign * value for sign, value in zip(CAMERA_FROM_IMU, self.up)]
        size = math.sqrt(sum(v * v for v in down))
        return ",".join(f"{v / size:.4f}" for v in down) if size > 1 else None

    def odometry(self) -> str | None:
        """The X-Odometry header, once the IMU gave a sample."""
        if self.up is None:
            return None
        return f"{self.run},{self.steps},{self.yaw_deg:.2f},{self.sx:.3f},{self.sy:.3f}"


class Motion:
    """The IMU of the board: the turn rate now, and the odometer that the samples feed."""

    def __init__(self):
        from maix.ext_dev import imu
        self.sensor = imu.IMU("default", mode=imu.Mode.DUAL, acc_scale=imu.AccScale.ACC_SCALE_2G,
                              acc_odr=imu.AccOdr.ACC_ODR_1000, gyro_scale=imu.GyroScale.GYRO_SCALE_256DPS,
                              gyro_odr=imu.GyroOdr.GYRO_ODR_8000)
        self.odometer = Odometer(os.urandom(4).hex())

    def turn_rate(self) -> float:
        """Degrees per second now, or infinity when the IMU has no new sample (it then reads all zeros)."""
        for _ in range(3):
            sample = self.sensor.read_all(calib_gryo=False, radian=False)
            acc = (sample.acc.x, sample.acc.y, sample.acc.z)
            if any(acc):
                break
        else:
            return math.inf
        gyro = (sample.gyro.x, sample.gyro.y, sample.gyro.z)
        self.odometer.add(acc, gyro, time.monotonic())
        return math.sqrt(sum(g * g for g in gyro))


class Sender(threading.Thread):
    """Posts the newest snapshot to the inbox of the station, over one kept connection."""

    def __init__(self, address: str, token: str):
        super().__init__(daemon=True)
        url = urlsplit(address)
        self.host, self.port = url.hostname, url.port or 80
        self.path = url.path + ("?" + url.query if url.query else "")
        self.token = token
        self.connection, self.sent = None, 0
        self.problem: str | None = None     # why the last post failed; None after a post that the station took
        self.ready = threading.Condition()
        self.waiting = None                 # (jpeg, monotonic time of the frame, gravity header, odometry header)

    def put(self, jpeg: bytes, taken: float, gravity: str | None, odometry: str | None) -> None:
        with self.ready:
            self.waiting = (jpeg, taken, gravity, odometry)
            self.ready.notify()

    def run(self) -> None:
        while True:
            with self.ready:
                self.ready.wait_for(lambda: self.waiting is not None)
                snapshot, self.waiting = self.waiting, None
            if not self.post(*snapshot):
                time.sleep(1)               # the WiFi or the station is away: try again with a later snapshot

    def post(self, jpeg: bytes, taken: float, gravity: str | None, odometry: str | None) -> bool:
        headers = {"Content-Type": "image/jpeg", "Authorization": f"Bearer {self.token}",
                   "X-Snapshot-Age-Ms": str(round((time.monotonic() - taken) * 1000))}
        if gravity:
            headers["X-Gravity"] = gravity
        if odometry:
            headers["X-Odometry"] = odometry
        try:
            if self.connection is None:     # each new connection looks the .local name up again
                self.connection = http.client.HTTPConnection(self.host, self.port, timeout=5)
            self.connection.request("POST", self.path, jpeg, headers)
            response = self.connection.getresponse()
            body = response.read()
            if response.status >= 400:
                raise OSError(f"the station answered {response.status}: {body[:200].decode(errors='replace')}")
        except (OSError, http.client.HTTPException) as error:
            problem = f"cannot send a snapshot to {self.host}:{self.port}: {error}"
            if problem != self.problem:     # one line per reason, not one per snapshot
                log(problem)
            self.problem = problem
            if self.connection is not None:
                self.connection.close()
            self.connection = None
            return False
        if self.problem:
            log("the station takes snapshots again")
        self.problem = None
        self.sent += 1
        return True


def main() -> None:
    with open(CONFIG) as file:
        config = json.load(file)
    period = 1.0 / float(config.get("fps", 2.0))
    for sig in (signal.SIGTERM, signal.SIGHUP):
        # a killed process leaves its video group in the driver, and every later camera open fails until a reboot
        signal.signal(sig, lambda *_: stop.set())
    with open(PID, "w") as file:
        file.write(str(os.getpid()))
    try:
        motion = Motion()
    except Exception as error:              # the maix library raises plain exceptions
        log(f"no IMU ({error}): sending the newest frame of each interval, without gravity and odometry")
        motion = None
    sender = Sender(config["post"], config["token"])
    sender.start()
    cam = camera.Camera(1280, 720)
    try:
        for _ in range(30):                 # the exposure settles
            cam.read()
        log(f"sending {1 / period:g} snapshots per second to {config['post'].split('?')[0]}")
        best, due, status, rates = None, time.monotonic() + period, time.monotonic() + STATUS_S, []
        while not stop.is_set() and not app.need_exit():
            try:
                image = cam.read()
            except RuntimeError:
                if stop.wait(0.5):          # a stop signal makes the read fail ("Buffer empty")
                    break
                raise
            now = time.monotonic()
            rate = motion.turn_rate() if motion else math.inf
            if best is None or rate <= best[2]:
                odometer = motion.odometer if motion else None
                best = (image, now, rate, odometer and odometer.gravity(), odometer and odometer.odometry())
            if now >= due:
                sender.put(bytes(best[0].to_jpeg(95).to_bytes()), best[1], best[3], best[4])
                rates.append(best[2])
                best, due = None, max(due + period, now)
            if now >= status:
                steady = sorted(r for r in rates if r != math.inf)
                log(f"last minute: {len(rates)} snapshots, {sender.sent} sent; median turn rate of the snapshots "
                    + (f"{steady[len(steady) // 2]:.0f} deg/s" if steady else "unknown")
                    + (f"; {motion.odometer.steps} steps and {motion.odometer.yaw_deg:.0f}° of turn since the start"
                       if motion else ""))
                status, rates, sender.sent = now + STATUS_S, [], 0
    finally:
        cam.close()
        try:
            with open(PID) as file:
                if file.read() == str(os.getpid()):
                    os.remove(PID)
        except OSError:
            pass
        log("stopped")


if __name__ == "__main__":
    try:
        main()
    except Exception:                       # the launcher keeps no output: put the reason in the log
        log("failed:\n" + traceback.format_exc())
        raise

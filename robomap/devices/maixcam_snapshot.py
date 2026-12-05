"""Runs on the MaixCAM2 as a MaixPy app that starts at boot: the camera of a person who wears the board on the body.
The board runs on a power bank and joins the WiFi. This program sends one snapshot per send interval to the inbox
of the station.

The station installs it over the USB cable (docs/runbook.md):
  python3 -m robomap.station.board install <camera>
That copies this file to /maixapp/apps/robomap_snapshot/main.py, writes config.json next to it, and makes the
launcher start the app at boot. config.json:
  {"post": "http://<Mac>.local:8781/api/picture?camera=<name>", "token": "<inbox token>", "fps": 2}
The board finds a .local name by multicast DNS, so a new WiFi address of the Mac changes nothing.

A snapshot is the steadiest frame of its send interval. The program reads every camera frame (60 per second), and an
IMU process reads the motion sensor (IMU) 200 times per second, also while the main loop waits for a frame or encodes
a JPEG. A thread cannot: cam.read() holds the Python lock for most of a frame, and a thread then gets about 100 reads
per second (measured on the board). Walking shakes a worn camera, and the frame with the smallest turn rate has the
least blur.
The snapshot goes to the inbox as one HTTP POST of the JPEG, with three headers (robomap/station/server.py):
  X-Snapshot-Age-Ms   the time from the frame to the start of the request; the station subtracts it from the arrival
  X-Gravity           the direction of gravity in camera axes (x right, y down, z forward), from the accelerometer,
                      averaged over about 0.3 s. The locate service refuses a pose that tilts away from it.
  X-Motion            the motion of the board since the last snapshot that the station took, 10 samples per second:
                      "age_ms,yaw_deg,shake;..." (the station fuses it with the camera fixes: station/fusion.py)
                      age_ms   the time from the end of the sample to the start of the request
                      yaw_deg  the turn about the vertical since the start of the app, counter-clockwise seen from
                               above, like heading_deg. The gyroscope gives it, less its bias; the gravity average
                               gives the vertical. It never wraps, so a lost sample loses no turn.
                      shake    the standard deviation of the size of the acceleration in the sample, m/s². Near 0
                               when the body that carries the board stands still.
A sender thread posts. A newer snapshot replaces one that still waits, so a slow WiFi drops snapshots and never sends
old ones; the motion of a dropped snapshot goes with the next one. Without the IMU, the program sends the newest frame,
no gravity and no motion.

Log: /maixapp/tmp/robomap_snapshot.log (the launcher empties /maixapp/tmp at each boot), with one status line per
minute: the snapshots, the turn and the IMU reads per second. Process id:
/tmp/robomap_snapshot.pid; the station ends the app with it before it uses the camera over the USB cable.
Stops on SIGTERM and SIGHUP, and when the launcher asks the app to exit.
Python standard library and the maix library only.
"""
import http.client
import json
import math
import multiprocessing
import os
import queue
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
IMU_HZ = 200                # IMU reads per second; the accelerometer makes 1000 samples per second, the gyroscope 8000
MOTION_BIN_S = 0.1          # one motion sample per this time
# The gyroscope reads up to 0.5 deg/s per axis on a board that lies still (maixcam2-fef5, 2026-12-05), and the value
# changes as the board warms up. A sample with less shake and less turn than below is a board that stands still: it
# moves the bias toward the mean gyroscope reading of the sample, with the time BIAS_TAU_S.
STILL_SHAKE = 0.05          # m/s², as STILL_SHAKE of station/fusion.py
STILL_TURN_DPS = 1.5        # deg/s, after the bias
BIAS_TAU_S = 5.0
MAX_MOTION = 600            # motion samples that wait for the station at most (60 s); older ones are dropped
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


# The state that the IMU process shares with the main loop, in one array with one lock.
RATE, UP, YAW, READS, MADE, SHAKIEST = 0, 1, 4, 5, 6, 7     # UP is 3 values: x, y, z


class Motion:
    """The IMU of the board, read in its own process IMU_HZ times per second. The process keeps the turn rate of the
    newest read, the average direction of gravity, the yaw sum and the motion samples (X-Motion). The main loop reads
    them here. The process ends when close() asks, when the main process ends, or on SIGTERM."""

    def __init__(self):
        context = multiprocessing.get_context("fork")      # before the other threads start: see main()
        self.state = context.Array("d", [math.inf, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        self.samples = context.Queue()                       # finished samples: (monotonic end, yaw_deg, shake)
        self.halt = context.Event()
        answer, opened = context.Pipe(duplex=False)
        self.process = context.Process(target=self.run, args=(opened, os.getpid()), daemon=True, name="imu")
        self.process.start()
        opened.close()
        error = answer.recv() if answer.poll(10) else "the IMU process did not answer in 10 s"
        if error:
            self.process.join(1)
            raise RuntimeError(error)

    def run(self, opened, parent: int) -> None:
        try:
            from maix.ext_dev import imu
            sensor = imu.IMU("default", mode=imu.Mode.DUAL, acc_scale=imu.AccScale.ACC_SCALE_2G,
                             acc_odr=imu.AccOdr.ACC_ODR_1000, gyro_scale=imu.GyroScale.GYRO_SCALE_256DPS,
                             gyro_odr=imu.GyroOdr.GYRO_ODR_8000)
        except Exception as error:      # the maix library raises plain exceptions
            opened.send(str(error) or type(error).__name__)
            return
        opened.send(None)
        self.samples.cancel_join_thread()   # an exit must not wait for samples that the main loop never takes
        try:
            self.read_loop(sensor, parent)
        except Exception:
            log("the IMU process stopped:\n" + traceback.format_exc())
            with self.state.get_lock():
                self.state[RATE] = math.inf

    def read_loop(self, sensor, parent: int) -> None:
        period = 1.0 / IMU_HZ
        last = due = time.monotonic()
        closes, sizes, turns = last + MOTION_BIN_S, [], []  # the end of the open sample; its accelerations and turns
        up, yaw = None, 0.0     # the average accelerometer reading (IMU axes, it points up); degrees turned since start
        bias = (0.0, 0.0, 0.0)  # the gyroscope reading of a board that stands still, deg/s
        # stop is the copy of this process: SIGTERM sets it. A killed main process leaves this one to a new parent.
        while not (self.halt.is_set() or stop.is_set()) and os.getppid() == parent:
            due += period
            pause = due - time.monotonic()
            if pause > 0:
                time.sleep(pause)
            else:
                due = time.monotonic()      # late: go on from now, without a burst of reads to catch up
            sample = sensor.read_all(calib_gryo=False, radian=False)
            acc = (sample.acc.x, sample.acc.y, sample.acc.z)
            if not any(acc):
                continue                    # all zeros: the IMU has no new sample
            raw = (sample.gyro.x, sample.gyro.y, sample.gyro.z)
            gyro = tuple(g - b for g, b in zip(raw, bias))
            now = time.monotonic()
            step, last = now - last, now
            share = min(1.0, step / GRAVITY_TAU_S)
            up = acc if up is None else tuple(u + share * (a - u) for u, a in zip(up, acc))
            size = math.sqrt(sum(u * u for u in up))
            if size > 1:
                # the turn about up, by the right-hand rule in the IMU axes, is counter-clockwise seen from above
                yaw += sum(g * u for g, u in zip(gyro, up)) / size * step
            sizes.append(math.sqrt(sum(a * a for a in acc)))
            turns.append(raw)
            shake = None
            if now >= closes:
                mean = sum(sizes) / len(sizes)
                shake = math.sqrt(sum((s - mean) ** 2 for s in sizes) / len(sizes))
                turn = [sum(axis) / len(turns) for axis in zip(*turns)]
                if shake < STILL_SHAKE and math.dist(turn, bias) < STILL_TURN_DPS:
                    bias = tuple(b + MOTION_BIN_S / BIAS_TAU_S * (t - b) for b, t in zip(bias, turn))
                self.samples.put((now, yaw, shake))
                sizes, turns, closes = [], [], max(closes + MOTION_BIN_S, now)
            with self.state.get_lock():
                state = self.state
                state[RATE] = math.sqrt(sum(g * g for g in gyro))
                state[UP], state[UP + 1], state[UP + 2] = up
                state[YAW] = yaw
                state[READS] += 1
                if shake is not None:
                    state[MADE] += 1
                    state[SHAKIEST] = max(state[SHAKIEST], shake)

    def close(self) -> None:
        self.halt.set()
        self.process.join(1)                # no IMU read while the camera closes

    def turn_rate(self) -> float:
        """Degrees per second at the newest read, or infinity before the first read."""
        return self.state[RATE]

    def take(self) -> list[tuple]:
        """The finished motion samples since the last call."""
        samples = []
        try:
            while True:
                samples.append(self.samples.get_nowait())
        except queue.Empty:
            return samples

    def counts(self) -> tuple[int, int, float, float]:
        """For the status line, since the last call: the reads, the finished samples, the largest shake; and the
        yaw sum."""
        with self.state.get_lock():
            state = self.state
            counts = (int(state[READS]), int(state[MADE]), state[SHAKIEST], state[YAW])
            state[READS] = state[MADE] = state[SHAKIEST] = 0.0
            return counts

    def gravity(self) -> str | None:
        """The X-Gravity header: the unit vector down, in camera axes."""
        with self.state.get_lock():
            up = self.state[UP:UP + 3]
        down = [-sign * value for sign, value in zip(CAMERA_FROM_IMU, up)]
        size = math.sqrt(sum(v * v for v in down))
        return ",".join(f"{v / size:.4f}" for v in down) if size > 1 else None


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
        self.waiting = None                 # (jpeg, monotonic time of the frame, gravity header)
        self.motion: list[tuple] = []       # motion samples that the station has not taken yet, oldest first

    def put(self, jpeg: bytes, taken: float, gravity: str | None, motion: list[tuple]) -> None:
        with self.ready:
            self.waiting = (jpeg, taken, gravity)
            self.motion = (self.motion + motion)[-MAX_MOTION:]
            self.ready.notify()

    def run(self) -> None:
        while True:
            with self.ready:
                self.ready.wait_for(lambda: self.waiting is not None)
                snapshot, self.waiting = self.waiting, None
                motion, self.motion = self.motion, []
            if not self.post(*snapshot, motion):
                with self.ready:            # the next snapshot carries this motion
                    self.motion = (motion + self.motion)[-MAX_MOTION:]
                time.sleep(1)               # the WiFi or the station is away: try again with a later snapshot

    def post(self, jpeg: bytes, taken: float, gravity: str | None, motion: list[tuple]) -> bool:
        now = time.monotonic()
        headers = {"Content-Type": "image/jpeg", "Authorization": f"Bearer {self.token}",
                   "X-Snapshot-Age-Ms": str(round((now - taken) * 1000))}
        if gravity:
            headers["X-Gravity"] = gravity
        # the station refuses an age above 60 s: a long loss of the WiFi leaves samples that old
        samples = [f"{round((now - end) * 1000)},{yaw:.2f},{shake:.3f}" for end, yaw, shake in motion if now - end < 55]
        if samples:
            headers["X-Motion"] = ";".join(samples)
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
        motion = Motion()                   # forks the IMU process: before the sender thread starts
    except Exception as error:              # the maix library raises plain exceptions
        log(f"no IMU ({error}): sending the newest frame of each interval, without gravity and motion")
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
                best = (image, now, rate, motion.gravity() if motion else None)
            if now >= due:
                sender.put(bytes(best[0].to_jpeg(95).to_bytes()), best[1], best[3], motion.take() if motion else [])
                rates.append(best[2])
                best, due = None, max(due + period, now)
            if now >= status:
                steady = sorted(r for r in rates if r != math.inf)
                line = (f"last minute: {len(rates)} snapshots, {sender.sent} sent; median turn rate of the snapshots "
                        + (f"{steady[len(steady) // 2]:.0f} deg/s" if steady else "unknown"))
                if motion:
                    reads, made, shakiest, yaw = motion.counts()
                    line += (f"; turned {yaw:.0f} deg counter-clockwise since the start; IMU {reads / STATUS_S:.0f} "
                             f"reads/s, {made / STATUS_S:.1f} motion samples/s, largest shake {shakiest:.3f} m/s²")
                log(line)
                status, rates, sender.sent = now + STATUS_S, [], 0
    finally:
        if motion:
            motion.close()                  # the launcher exit and a failure also end the IMU process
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

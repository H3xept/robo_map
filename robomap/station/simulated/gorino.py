"""The simulated Gorino: an Onboard Web Console on 127.0.0.1 with a body that walks on the floor plan.

The Console is robomap/devices/gorino_sidecar.py, the same program that answers as a Console on a robot that walks
with m3. So the station sends the same requests as to a robot, and the sidecar gives the same answers: a run that
is active, a speed that the robot does not take, a heartbeat that is late. Only the walk program is a stand-in
(Walker): it takes the keys of the sidecar as m3 does, after the same kind of pauses, and it moves nothing on a real
robot. The page of the Console names the backend of `[gorino] target`, so the station takes it as that Console.

The body starts at a random point of the free floor, once the station knows the floor plan. It follows the speed
that the walk program shows, and it does not walk into a wall: there it walks on the spot. Its position goes to
the tracker as the position of the camera of the robot, with "source": "sim", as a simulated robot of sim.py does.
"""
import math
import random
import threading
import time
from collections import deque

from robomap.devices import gorino_sidecar as sidecar
from robomap.station import onboard, settings, sim
from robomap.station.tracker import Tracker

HOME_S = 2.0                         # after the submit of the walk run, the motors are at the HOME pose after this time,
READY_S = 1.0                        # and the walk program reads keys this long after that
WALK_DELAY_S = sidecar.WALK_DELAY_S  # the sidecar presses v this long after the walk program reads keys
POLICY_S = 0.5                       # after v, the robot takes its weight and stands in the walk after this time
KEY_S = 0.2                          # the walk program shows a new speed this long after its keys
QUIT_S = 1.0                         # after q, the walk program switches the motors off and ends after this time
TICK_S = 0.05                        # the body moves this often
CLOSE_WAIT_S = 5.0                   # the stop of the simulator waits this long for the end of a walk run
KEYS = {sidecar.UP: (1, 0), sidecar.DOWN: (-1, 0), sidecar.LEFT: (0, 1), sidecar.RIGHT: (0, -1)}
LIMITS = ((sidecar.FORWARD[0] // sidecar.STEP, sidecar.FORWARD[1] // sidecar.STEP),
          (sidecar.YAW[0] // sidecar.STEP, sidecar.YAW[1] // sidecar.STEP))     # the speed range in keys


class Walker:
    """The walk program of the simulated robot, in place of m3 in its terminal (gorino_sidecar.Session). It gives
    the sidecar the same fields. Its state follows from the time, so it needs no thread. The sidecar calls it with
    its lock held."""

    def __init__(self, command: list[str]):
        self.began = time.monotonic()
        self.lines: deque = deque(maxlen=300)
        self.toggles: list[float] = []            # the times when a key v takes effect
        self.changes: deque = deque()             # (time, speed in keys): the program shows that speed from that time
        self.shown = (0, 0)                       # the speed that the program shows, in keys: (forward, turn)
        self.wanted = (0, 0)                      # the speed after the keys that the program did not show yet
        self.quit = math.inf                      # the program ends at this time
        self.say("the walk session starts")

    def say(self, text: str) -> None:
        self.lines.append(f"{time.strftime('%H:%M:%S')} {text}")

    @property
    def home(self) -> float | None:
        at = self.began + HOME_S
        return at if time.monotonic() >= at else None

    @property
    def ready(self) -> float | None:
        at = self.began + HOME_S + READY_S
        return at if time.monotonic() >= at else None

    @property
    def exited(self) -> int | None:
        return 0 if time.monotonic() >= self.quit else None

    @property
    def policy(self) -> bool:
        now = time.monotonic()
        return self.exited is None and sum(at <= now for at in self.toggles) % 2 == 1

    @property
    def speed(self) -> tuple[int, int]:
        now = time.monotonic()
        while self.changes and self.changes[0][0] <= now:
            self.shown = self.changes.popleft()[1]
        return self.shown

    def keys(self, data: bytes) -> None:
        now = time.monotonic()
        if self.exited is not None or self.ready is None:      # before the keyboard is ready, keys get lost
            return
        while data:
            if data[:1] == b"v":
                self.toggles.append(now + POLICY_S)
                self.changes.append((now + POLICY_S, (0, 0)))   # the walk starts and ends at zero speed
                self.wanted = (0, 0)
                self.say("key v: toggle move 'walk'")
            elif data[:1] == b"x":
                self.wanted = (0, 0)
                self.changes.append((now + KEY_S, self.wanted))
            elif data[:1] == b"q":
                self.quit = min(self.quit, now + QUIT_S)
                self.say("key q: stop scheduler")
            elif data[:3] in KEYS:
                forward, turn = KEYS[data[:3]]
                self.wanted = tuple(max(low, min(high, have + more))
                                    for have, more, (low, high) in zip(self.wanted, (forward, turn), LIMITS))
                self.changes.append((now + KEY_S, self.wanted))
                data = data[2:]
            data = data[1:]

    def end(self, now: float) -> None:
        """Stop the program: the key q, or TERM before it reads keys. Both switch the motors off."""
        if self.ready is None:
            self.quit = min(self.quit, now)
        elif self.quit == math.inf:
            self.keys(b"q")

    def last_line(self) -> str:
        return self.lines[-1].split(" ", 1)[1] if self.lines else "it printed nothing"


class Simulator:
    """The Console and the body of one simulated Gorino. It starts at once: `origin` is the address of the Console."""

    def __init__(self, config: settings.Gorino, tracker: Tracker):
        self.camera, self.tracker = config.camera, tracker
        self.console = sidecar.Sidecar([], walk_delay_s=WALK_DELAY_S)
        self.console.backend, self.console.program = onboard.BACKENDS[config.target], Walker
        self.server = sidecar.serve(self.console, 0)
        self.origin = f"http://127.0.0.1:{self.server.server_address[1]}"
        self.rng = random.Random()
        self.floor: sim.Floor | None = None
        self.x = self.y = None
        self.heading_deg = self.rng.uniform(-180, 180)
        self.stopped = threading.Event()
        tracker.simulate(self.camera, True)
        self.thread = threading.Thread(target=self.walk, daemon=True)
        self.thread.start()

    def stop(self) -> None:
        """End the walk run, the Console and the body. The camera gives its own positions again."""
        self.stopped.set()
        self.console.close(CLOSE_WAIT_S)
        self.server.shutdown()
        self.server.server_close()
        self.thread.join()
        self.tracker.simulate(self.camera, False)

    def speed(self) -> tuple[float, float]:
        """The speed that the walk program shows: forward in m/s, the turn in rad/s. Zero outside the walk."""
        with self.console.lock:
            run = self.console.run
            program = run and run.program
            if program is None or not program.policy or program.quit < math.inf:     # after q, the motors stop
                return 0.0, 0.0
            forward, turn = program.speed
        return forward * sidecar.STEP / 1000, turn * sidecar.STEP / 1000

    def walk(self) -> None:
        """The body thread: move the body, and give its position to the tracker PUBLISH_S apart."""
        then, published = time.monotonic(), -math.inf
        while not self.stopped.wait(TICK_S):
            now = time.monotonic()
            seconds, then = now - then, now
            if self.floor is None and self.tracker.venue is not None:
                self.floor = sim.Floor(self.tracker.venue)
                try:
                    self.x, self.y = self.floor.random_point(self.rng)
                except sim.Unreachable:
                    pass                              # a floor plan without free floor: the robot has no position
            if self.x is None:
                continue
            self.move(*self.speed(), seconds)
            if now - published >= sim.PUBLISH_S:
                published = now
                self.tracker.record({"camera": self.camera, "fix": True, "x": round(self.x, 3), "y": round(self.y, 3),
                                     "heading_deg": round(self.heading_deg, 1), "source": "sim"}, self.tracker.clock())

    def move(self, forward_m_s: float, turn_rad_s: float, seconds: float) -> None:
        self.heading_deg = sim.wrap(self.heading_deg + math.degrees(turn_rad_s * seconds))
        x = self.x + forward_m_s * math.cos(math.radians(self.heading_deg)) * seconds
        y = self.y + forward_m_s * math.sin(math.radians(self.heading_deg)) * seconds
        if self.floor.free(self.floor.cell(x, y)):
            self.x, self.y = x, y

"""The Gorino robot: a robot that walks on two legs (Gorino M3) and has a camera in its head.

The station reaches the robot through its Onboard Web Console (onboard.py). The Console gives the pictures of the
camera, so the position of the robot comes from the locator, as for every camera of the station.
A robot that walks with the program m3 has no such Console: robomap/devices/gorino_sidecar.py runs on that robot and
answers as one (`[gorino] target = "m3"`).

The robot walks only inside a walk run of the Console. A person starts the walk run on the dashboard and ends it
there, at the robot:
  - Start walk run: the robot takes its own weight and stands in the walk.
  - End walk run: the Console cancels the run. The robot switches its motors off. It needs its stand or a person.
Inside a walk run, the station sends a speed: forward, and a turn rate. A task (walk, goto, follow) sets the speed.
Without a task, the speed is zero: the robot stands and keeps its balance. STOP and the tool stop end the task. They
do not end the walk run.

The station cancels the walk run by itself only when it lost the control of it: the Console restarted, the Console
closed the session of the station, or the answer to the start of the run did not arrive. The Console also cancels
the run when the heartbeat of the station stops, for example when the station or the network fails.

For goto and follow, the station steers with the position of the camera: it turns the robot on the spot until the
robot faces the next point of its way, then it walks forward and corrects the direction. Without a current
position, the robot stands. The station sees the walls of the floor plan only: it sees no furniture and no people.

A straight walk and a circle walk are walk tasks with one speed that also hold a heading: the heading of the robot
at the start, plus the turn rate times the time. A walk policy turns a little by itself, so the station corrects
the turn with the heading of the camera. Without a current position, the robot walks on without the correction.

A simulated Gorino (`[gorino] simulated = true`, or the switch on the dashboard) walks with the same control, but its
Onboard Console is the simulator of the station (simulated/gorino.py) on this Mac. That simulator also gives the
positions of the camera, so the station reads no pictures of the camera then.
"""
import math
import subprocess
import threading
import time
from dataclasses import dataclass

from robomap.station import onboard, settings, sim
from robomap.station.simulated.gorino import Simulator
from robomap.station.tracker import Tracker

CYCLE_S = 0.1            # the control thread makes one step this often
SILENT_S = 5.0           # the link is lost after this time without an answer of the Console
PROBE_S = 2.0            # without a walk run, the station asks the Console this often
READ_S = 0.3             # in a walk run, the station reads the state of the run this often
RETRY_S = 0.5            # the pause between two tries to end a walk run
START_WAIT_S = 30.0      # the robot stands in the walk within this time after the start, or the card shows a problem
LATE = (f"The robot does not stand in the walk {START_WAIT_S:g} s after the start. Look at the robot and at its "
        "Onboard Console, or end the walk run.")
SETTLE_WAIT_S = 30.0     # the robot confirms the end of a run within this time, or the card shows a problem
CLOSE_WAIT_S = 15.0      # the stop of the station waits this long for the end of the walk run
SPEED_GAP_S = 0.3        # the pause between two speed changes; zero speed does not wait
FORWARD_STEP_M_S = 0.02  # the steering changes the forward speed in steps of this size,
TURN_STEP_RAD_S = 0.05   # and the turn rate in steps of this size: a smaller change is not worth a request
ADOPT_WAIT_S = 10.0      # the robot takes the speed of a walk task within this time, or the task fails
WALK_MAX_S = 30.0        # the longest walk task
HAND_LEASE_S = 0.6       # a walk by hand ends this long after the newest renewal of the dashboard
STRAIGHT_MAX_M = 10.0    # the longest straight walk
RADIUS_M = (0.3, 3.0)    # the smallest and the largest radius of a circle walk
LAPS_MAX = 3.0           # the most circles of one circle walk
COURSE_MAX_S = 180.0     # the longest straight or circle walk
TRIM_GAIN = 0.3          # a straight or circle walk: the trim of its turn grows this much in rad/s per rad·s of error
FACE_DEG = 30.0          # the robot turns on the spot until it faces its next point within this angle
TURN_GAIN = 0.6          # turn rate in rad/s per rad of direction error, while the robot walks forward
REACH_M = 0.3            # the robot is at a point when it is this near
SLOW_M = 1.0             # the robot slows down this far before the last point,
SLOW_PART = 0.3          # to this part of its speed
POSE_MAX_AGE_S = 2.5     # the station steers only with a position younger than this
POSE_WAIT_S = 20.0       # a goto or follow fails after this time without a current position


class Lost(Exception):
    """The station does not control the walk run any more. The text says why."""


@dataclass
class Walk:
    """The plan of a walk task: one speed for some seconds. A held walk (straight or circle) also keeps the heading
    of the robot on its plan: the heading at `since`, plus the turn rate times the time since then."""
    forward_m_s: float
    yaw_rad_s: float
    seconds: float
    asked: float                          # time of the tool call
    hold: bool = False
    since: float | None = None            # time when the robot took the speed
    heading: float | None = None          # a held walk: the planned heading at `since`, in degrees
    trim: float = 0.0                     # a held walk: the learned correction of the turn, rad/s
    held: float | None = None             # a held walk: time of the newest correction with a fix
    lease: float | None = None            # a walk by hand: it ends at this time, unless the dashboard renews it


@dataclass
class Route:
    """The plan of a goto or follow task: the points ahead, in order."""
    path: list
    blind: float | None = None            # since when the station has no current position


@dataclass
class Run:
    """One walk run of the Console. Only the control thread reads and writes it."""
    original: bytes                       # the ID of the run
    session: str
    heartbeat_s: float
    began: float
    pulsed: float
    task: int | None = None               # the number of the task of the run, once the Console took the run
    live: onboard.Live | None = None      # the walk at the newest read, while the robot takes a new speed
    read: float = -math.inf               # time of the newest read
    start: bytes | None = None            # the ID of the newest Start, until the station knows that it is over
    sent: float = -math.inf               # time of the newest speed change
    ending: bool = False
    cancelled: bool = False               # the Console answered the cancel
    ending_since: float | None = None
    tried: float = -math.inf              # time of the newest try to end the run


class Gorino:
    kind = "gorino"
    can = ["walk", "goto", "follow"]

    def __init__(self, config: settings.Gorino, tracker: Tracker, console: onboard.Console | None = None,
                 clock=time.monotonic):
        self.name, self.camera = config.name, config.camera
        self.speed_m_s, self.turn_rad_s = config.speed_m_s, math.radians(config.turn_deg_s)
        self.clearance_m = config.clearance_m
        self.target, self.backend = config.target, onboard.BACKENDS[config.target]
        self.tracker, self.clock = tracker, clock
        self.simulated = config.simulated
        self.simulator = Simulator(config, tracker) if config.simulated else None    # the far end, on this Mac
        self.console = (onboard.Console(self.simulator.origin, clock=clock) if self.simulator
                        else console or onboard.Console(config.console, config.ca_file, clock))
        self.wake = threading.Event()             # set: the control thread makes its next step now
        self.settled = threading.Event()          # set: the station stops, and no walk run is left
        # The lock of the fleet guards these fields:
        self.wanted = False                       # a person started the walk run, and did not end it
        self.closed = False                       # the station stops
        self.state = "off"                        # off, starting, standing, walking or ending
        self.plan: Walk | Route | None = None     # the task of the robot
        self.ended: tuple[str, str] | None = None     # the end of the task, until the fleet takes it
        self.live: onboard.Live | None = None     # the walk at the newest read: the speed that the robot follows,
        #                                           its range and its step
        self.fault = "The station did not reach the Onboard Console of the robot yet."   # a problem with the Console
        self.note = ""                            # why the newest walk run did not start, or how it ended
        # The control thread only:
        self.run: Run | None = None
        self.probed = -math.inf
        self.watched = False                      # the control thread runs

    # ---- for the fleet: call these with the lock of the fleet held; they do not wait ---------------------------

    @property
    def problem(self) -> str:
        return self.fault or self.note

    def link(self) -> str:
        return "ok" if self.clock() - self.console.heard < SILENT_S else "lost"

    def start_run(self) -> None:
        self.wanted, self.note = True, ""
        self.wake.set()

    def end_run(self) -> None:
        self.wanted = False
        self.wake.set()

    def refusal(self) -> str | None:
        """Why the robot cannot start a task now. None when it can."""
        if self.state in ("standing", "walking"):
            return None
        return (f"{self.name} is not in a walk run (the walk run is {self.state}). A person starts the walk run on "
                "the dashboard, at the robot.")

    def fix(self) -> dict | None:
        """The position of the camera from the tracker, when it is current and has a heading."""
        position = self.tracker.positions().get(self.camera)
        if position is None or position["age_s"] > POSE_MAX_AGE_S or position["heading_deg"] is None:
            return None
        return position

    def pose(self) -> tuple[float, float, float] | None:
        """x, y in plan metres and the heading in degrees, when the position of the camera is current."""
        position = self.fix()
        return position and (position["x"], position["y"], position["heading_deg"])

    def where(self) -> tuple[float, float]:
        """The position from which a goto or follow starts. Raises sim.Unreachable with the reason."""
        reason = self.refusal()
        if reason:
            raise sim.Unreachable(reason)
        pose = self.pose()
        if pose is None:
            raise sim.Unreachable(f"the station has no current position of {self.name}: camera {self.camera} has no "
                                  f"position from the last {POSE_MAX_AGE_S:g} s")
        return pose[0], pose[1]

    def duration(self, metres: float) -> int:
        """About how many seconds the robot needs for a way: it also turns on the spot."""
        return math.ceil(metres / self.speed_m_s * 1.3) + 10

    def drive(self, route: list) -> None:
        self.plan = Route(list(route))
        self.wake.set()

    def walk(self, forward_m_s: float, yaw_rad_s: float, seconds: float) -> None:
        self.go(Walk(forward_m_s, yaw_rad_s, seconds, self.clock()))

    def straight(self, metres: float) -> Walk:
        """The plan of a walk of `metres` along the heading of the robot, at the speed of the settings; negative
        walks back. Call it after refusal() said None: it needs the range and the step of the robot."""
        forward = clamp(self.live, math.copysign(self.speed_m_s, metres), 0.0)[0] / 1000
        return Walk(forward, 0.0, abs(metres / forward), self.clock(), hold=True)

    def circle(self, radius_m: float, laps: float) -> Walk:
        """The plan of `laps` circles of about `radius_m`; positive laps turn to the left. Call it after refusal()
        said None."""
        forward, yaw = circle_speed(self.live, radius_m, self.speed_m_s, math.copysign(self.turn_rad_s, laps))
        return Walk(forward / 1000, yaw / 1000, abs(laps) * 2 * math.pi / abs(yaw / 1000), self.clock(), hold=True)

    def go(self, plan: Walk) -> None:
        self.plan = plan
        self.wake.set()

    def by_hand(self) -> bool:
        """True while the robot walks by hand from the dashboard."""
        return isinstance(self.plan, Walk) and self.plan.lease is not None

    def hand(self, forward_m_s: float, yaw_rad_s: float) -> None:
        """Walk by hand at this speed for HAND_LEASE_S: a new walk, or the renewal of the walk by hand. Call it
        after refusal() said None."""
        now = self.clock()
        if self.by_hand():
            self.plan.forward_m_s, self.plan.yaw_rad_s, self.plan.lease = forward_m_s, yaw_rad_s, now + HAND_LEASE_S
            self.wake.set()
        else:
            self.go(Walk(forward_m_s, yaw_rad_s, HAND_LEASE_S, now, lease=now + HAND_LEASE_S))

    def halt(self) -> None:
        """End the task: the robot stands. The walk run goes on."""
        self.plan = None
        self.wake.set()

    def tick(self) -> tuple[str, str] | None:
        ended, self.ended = self.ended, None
        return ended

    def describe(self) -> dict:
        lost = self.link() == "lost"
        page = self.console.page
        adopted = self.live and self.live.adopted
        shown = {"link": "lost" if lost else "ok",
                 "problem": self.problem or ("The station has no link to the Onboard Console of the robot." if lost else None),
                 "run": self.state, "target": self.target, "console": page.backend if page else None,
                 "speed": adopted and {"forward_m_s": adopted[0] / 1000,
                                       "turn_deg_s": round(math.degrees(adopted[1] / 1000), 1)}}
        if isinstance(self.plan, Route):
            shown["route"] = [[round(x, 2), round(y, 2)] for x, y in self.plan.path]
        return shown

    def close(self) -> None:
        """The station stops: end the walk run, and wait until the robot confirms it. A simulated robot then also stops
        its simulator. Call this without the lock."""
        self.closed = True
        self.wake.set()
        if self.watched:
            self.settled.wait(CLOSE_WAIT_S)
        if self.simulator:
            self.simulator.stop()

    # ---- the control thread ------------------------------------------------------------------------------------

    def step(self, lock) -> None:
        """One step of the control: every request to the Console about the walk run comes from here. One thread
        sends the heartbeat and the speed, so a control that hangs also stops the heartbeat, and the Console
        cancels the run."""
        with lock:
            wanted = self.wanted and not self.closed
        run = self.run
        if run is None:
            if wanted:
                self.begin(lock)
            elif self.clock() - self.probed >= PROBE_S:
                self.probe(lock)
        elif run.ending or not wanted:
            self.finish(lock, run)
        else:
            self.steer_run(lock, run)

    def probe(self, lock) -> None:
        """Without a walk run: find out whether the Console answers, and whether it is the Console that
        station.toml names."""
        self.probed = self.clock()
        try:
            fault = self.mismatch(self.console.page or self.console.load())
            if not fault and onboard.SKILL not in self.console.manual_skills():
                fault = f"The Onboard Console has no skill {onboard.SKILL}: the robot cannot walk."
        except onboard.ConsoleError as error:
            fault = f"The Onboard Console does not answer as expected: {error}"
        with lock:
            self.fault = fault

    def mismatch(self, page: onboard.Page) -> str:
        if page.backend == self.backend:
            return ""
        return (f"The Onboard Console at {self.console.origin} says {page.backend!r}, but [gorino] target = "
                f"{self.target!r} of station.toml needs {self.backend!r}. The station starts no motion.")

    def begin(self, lock) -> None:
        """Start the walk run: prepare it, submit it, and send its first Start."""
        console, now = self.console, self.clock()
        try:
            fault = self.mismatch(console.load())
            if fault:
                raise onboard.Unexpected(fault)
            prepared = console.prepare()
        except onboard.ConsoleError as error:         # no run exists: nothing to end
            with lock:
                self.wanted, self.state, self.note = False, "off", f"The walk run did not start: {error}"
            return
        run = self.run = Run(prepared.stage.original, prepared.session, prepared.heartbeat_s, now, now)
        with lock:
            self.state, self.fault = "starting", ""
        try:
            run.task = console.submit(run.session, prepared.stage.request)
            self.beat(run)
            first = console.prepare_start(run.session)
            run.start = first.original
            self.beat(run)
            console.submit_start(run.session, first.request)
        except (onboard.ConsoleError, Lost) as error:
            # The run may be on the robot. The station never sends a start again: it ends the run that it named.
            self.lose(lock, run, f"The walk run did not start: {error}")

    def beat(self, run: Run) -> None:
        """Send the heartbeat of the session when it is due."""
        if self.clock() - run.pulsed < run.heartbeat_s:
            return
        try:
            self.console.pulse(run.session)
        except onboard.Changed:
            raise
        except onboard.Refused as error:
            if error.status == 409:
                raise Lost("The Onboard Console closed the walk run of the station: the heartbeat was late, or the "
                           "run ended on the robot.") from None
            raise
        run.pulsed = self.clock()

    def steer_run(self, lock, run: Run) -> None:
        """The walk run goes on: heartbeat, the state of the run, and the speed of the task."""
        console, now = self.console, self.clock()
        fault = ""
        try:
            self.beat(run)
            if now - run.read >= READ_S:
                over, run.live, detail = console.handback(run.task)
                run.read = now
                if over:                              # the robot gave its motors back already: nothing to cancel
                    self.over(lock, ended(detail) or "The robot ended the walk run.")
                    return
            live = run.live
            with lock:
                target = self.aim(live, now, run.sent)
                self.live = live
                self.state = "starting" if live is None else "standing" if live.adopted in (None, (0, 0)) else "walking"
                if live is None and now - run.began > START_WAIT_S:
                    self.note = LATE
                elif live is not None and self.note == LATE:
                    self.note = ""
            if live:
                self.command(run, live, target, now)
        except onboard.Changed:
            self.lose(lock, run, "The Onboard Console restarted, so the station lost the control of the walk run.")
            return
        except Lost as lost:
            self.lose(lock, run, str(lost))
            return
        except onboard.ConsoleError as error:
            fault = f"The Onboard Console did not take a request of the walk run: {error}"
        with lock:
            self.fault = fault

    def aim(self, live: onboard.Live | None, now: float, sent: float) -> tuple[float, float]:
        """The speed that the task wants now: forward in m/s and the turn in rad/s. It ends the task when the task
        is over. `sent` is the time of the newest speed change. Call it with the lock."""
        plan = self.plan
        if plan is None:
            return 0.0, 0.0
        if live is None:
            self.end_plan("failed", "The robot left the walk: it takes no speed now.")
        elif isinstance(plan, Walk) and plan.lease is not None:
            if now < plan.lease:                      # a walk by hand: no adoption time and no correction
                return plan.forward_m_s, plan.yaw_rad_s
            self.end_plan("done")
        elif isinstance(plan, Walk):
            if plan.since is None and (live.adopted or (0, 0)) == clamp(live, plan.forward_m_s, plan.yaw_rad_s):
                # The read saw the speed some time after the robot took it: the robot took it when the station sent
                # it, or it walked at that speed already when the task came.
                plan.since = max(plan.asked, sent)
            if plan.since is not None and now - plan.since >= plan.seconds:
                self.end_plan("done")
            elif plan.since is None and now - plan.asked > ADOPT_WAIT_S:
                self.end_plan("failed", f"The robot did not take the speed in {ADOPT_WAIT_S:g} s.")
            else:
                return plan.forward_m_s, self.held_turn(plan, now)
        else:
            pose = self.pose()
            if pose is None:
                plan.blind = now if plan.blind is None else plan.blind
                if now - plan.blind > POSE_WAIT_S:
                    self.end_plan("failed", f"The station had no current position of {self.name} for {POSE_WAIT_S:g} s: "
                                            f"camera {self.camera} gives none. The robot stands.")
            else:
                plan.blind = None
                speed = steer(pose, plan.path, self.speed_m_s, self.turn_rad_s)
                if plan.path:
                    return speed
                self.end_plan("done")
        return 0.0, 0.0

    def held_turn(self, plan: Walk, now: float) -> float:
        """The turn rate in rad/s of a walk at its speed. A held walk corrects it with the newest fix of the camera:
        it compares the fix with the planned heading at the time of the picture, so a late fix does not look like a
        robot that turns too slowly. The correction has two parts: one grows with the heading error, and the trim
        grows with the error over time, so it learns the steady turn of the walk policy. Call it with the lock."""
        position = self.fix() if plan.hold and plan.since is not None else None
        taken = now - position["age_s"] if position else None
        if taken is None or taken < plan.since:      # no fix, or the picture is older than the walk at its speed
            plan.held = None                          # the trim does not grow over a time without a fix
            return plan.yaw_rad_s
        turned = math.degrees(plan.yaw_rad_s * (taken - plan.since))
        if plan.heading is None:                      # the first fix of the walk starts the plan of the heading
            plan.heading = position["heading_deg"] - turned
        error = math.radians(sim.wrap(plan.heading + turned - position["heading_deg"]))
        if plan.held is not None:
            plan.trim = max(-self.turn_rad_s, min(self.turn_rad_s, plan.trim + TRIM_GAIN * error * (now - plan.held)))
        plan.held = now
        correction = round((TURN_GAIN * error + plan.trim) / TURN_STEP_RAD_S) * TURN_STEP_RAD_S
        return max(-self.turn_rad_s, min(self.turn_rad_s, plan.yaw_rad_s + correction))

    def end_plan(self, state: str, note: str = "") -> None:
        self.plan, self.ended = None, (state, note)

    def command(self, run: Run, live: onboard.Live, target: tuple[float, float], now: float) -> None:
        """Send the speed when it differs from the speed that the robot follows."""
        console = self.console
        if run.start is not None:                     # one Start at a time, as the page of the Console
            try:
                if console.start_state(run.session, run.start) not in onboard.ENDED:
                    return
            except onboard.Refused as error:
                if error.status != 422:               # 422: the robot never got that Start
                    raise
            run.start, run.read = None, -math.inf     # the next step reads which speed the robot follows now
            return
        speed = clamp(live, *target)
        if speed == (live.adopted or (0, 0)):         # a robot that took no speed yet stands: it needs no zero speed
            return
        if now - run.sent < SPEED_GAP_S and speed != (0, 0):
            return
        run.sent = now
        start = console.prepare_start(run.session, live, speed)
        run.start = start.original                    # known before the submit: an answer that gets lost stays readable
        console.submit_start(run.session, start.request)

    def lose(self, lock, run: Run, why: str) -> None:
        """The station does not control the run any more: end it. The motors of the robot switch off."""
        run.ending = True
        with lock:
            self.wanted, self.state, self.live = False, "ending", None
            self.note = f"{why} The station cancels the run: the robot switches its motors off."
            if self.plan is not None:
                self.end_plan("failed", why)
        self.finish(lock, run)

    def finish(self, lock, run: Run) -> None:
        """End the walk run: cancel it at the Console, then read until the robot confirms that it gave its motors
        back. The cancel names the run, so the station sends it again until the Console answers."""
        console, now = self.console, self.clock()
        with lock:
            self.state, self.live = "ending", None
            if self.plan is not None:
                self.end_plan("failed", "The walk run ended.")
        if now - run.tried < RETRY_S:
            return
        run.tried, run.ending = now, True
        run.ending_since = now if run.ending_since is None else run.ending_since
        fault = ""
        try:
            if not run.cancelled:
                try:
                    run.task = console.cancel(run.original)
                except onboard.Refused as error:
                    if error.status != 422 or error.disposition not in onboard.NOT_ADMITTED:
                        raise
                    run.task = None                   # the Console has no task for this run
                run.cancelled = True
            if run.task is None:
                self.over(lock)
                return
            over, _, detail = console.handback(run.task)
            if over:
                self.over(lock, ended(detail))
                return
            if now - run.ending_since > SETTLE_WAIT_S:
                fault = (f"The robot did not confirm the end of the walk run in {SETTLE_WAIT_S:g} s. Look at the robot, "
                         "and at Run details in its Onboard Console.")
        except onboard.Changed:
            pass                                      # the next try reads the page of the new Console
        except onboard.Refused as error:
            if error.status != 429 and error.disposition != "PendingReconciliation":   # these two: only try again
                fault = (f"The Onboard Console did not end the walk run: {error} The station tries again. You can also "
                         "press Cancel skill in the Onboard Console.")
        except onboard.ConsoleError as error:
            fault = f"The Onboard Console did not end the walk run: {error} The station tries again."
        with lock:
            self.fault = fault

    def over(self, lock, note: str = "") -> None:
        """The walk run is over on the robot."""
        self.run = None
        with lock:
            self.wanted, self.state, self.live, self.fault = False, "off", None, ""
            self.note = note or self.note
            if self.plan is not None:
                self.end_plan("failed", note or "The walk run ended.")


def ended(detail: str) -> str:
    """The note for a walk run that the robot ended with the reason `detail`. "" without a reason."""
    return f"The robot ended the walk run: {detail}" if detail else ""


def clamp(live: onboard.Live, forward_m_s: float, yaw_rad_s: float) -> tuple[int, int]:
    """A speed in the units of the Console (mm/s, mrad/s) that the robot takes: inside its range, and a multiple
    of its step."""
    return snap(forward_m_s * 1000, live.forward, live.step[0]), snap(yaw_rad_s * 1000, live.yaw, live.step[1])


def snap(value: float, limits: tuple[int, int], step: int) -> int:
    """The multiple of `step` inside `limits` for the speed `value`: the next one towards zero, so the robot is
    never faster than the task and the settings ask. One exception: a speed below one step becomes one step,
    because a robot that must reach a point cannot stand before the point."""
    whole = round(value)
    if step > 1 and whole:
        whole = int(math.copysign(max(1, abs(whole) // step) * step, whole))
    return max(-(-limits[0] // step) * step, min(limits[1] // step * step, whole))


def circle_speed(live: onboard.Live, radius_m: float, speed_m_s: float, turn_rad_s: float) -> tuple[int, int]:
    """The speed in the units of the Console (mm/s, mrad/s) for a circle of `radius_m`, to the left for a positive
    `turn_rad_s`. The radius of a speed is forward / turn, and the robot takes only multiples of its step: the
    station takes the speed with the nearest radius, and of those the fastest. It stays at or below `speed_m_s` and
    `turn_rad_s`."""
    (forward_step, yaw_step), best = live.step, None
    fastest = snap(speed_m_s * 1000, live.forward, forward_step)
    sharpest = abs(snap(turn_rad_s * 1000, live.yaw, yaw_step))
    for forward in range(forward_step, fastest + 1, forward_step):
        exact = forward / radius_m / yaw_step                       # the turn for the radius, in steps
        for steps in (math.floor(exact), math.ceil(exact)):
            yaw = min(sharpest, max(yaw_step, steps * yaw_step))
            rank = (round(abs(forward / yaw - radius_m) / radius_m, 2), -forward)    # a miss below 0.5 % does not count
            if best is None or rank < best[0]:
                best = (rank, forward, yaw)
    return best[1], int(math.copysign(best[2], turn_rad_s))


def steer(pose: tuple[float, float, float], path: list, speed_m_s: float, turn_rad_s: float) -> tuple[float, float]:
    """The speed that takes a robot at `pose` (x, y, heading in degrees) to the first point of `path`: forward in
    m/s, and the turn in rad/s, positive to the left. Removes the points that the robot reached. With no point
    left, the speed is zero."""
    x, y, heading = pose
    while path and math.dist((x, y), path[0]) < REACH_M:
        path.pop(0)
    if not path:
        return 0.0, 0.0
    tx, ty = path[0]
    error = math.radians(sim.wrap(math.degrees(math.atan2(ty - y, tx - x)) - heading))
    if abs(error) > math.radians(FACE_DEG):
        return 0.0, math.copysign(turn_rad_s, error)
    near = math.dist((x, y), (tx, ty)) / SLOW_M if len(path) == 1 else 1.0
    forward = speed_m_s * max(SLOW_PART, min(1.0, near))
    turn = max(-turn_rad_s, min(turn_rad_s, TURN_GAIN * error))
    return (round(forward / FORWARD_STEP_M_S) * FORWARD_STEP_M_S or forward,     # a slow robot still walks
            round(turn / TURN_STEP_RAD_S) * TURN_STEP_RAD_S)


def watch(robot: Gorino, lock) -> None:
    """The control thread of the robot. `lock` guards the fields of the robot."""
    while True:
        robot.watched = True
        robot.step(lock)
        with lock:
            closed = robot.closed
        if closed and robot.run is None:
            robot.settled.set()
            return
        robot.wake.wait(CYCLE_S)
        robot.wake.clear()


def relay(robot: Gorino, tracker: Tracker, seen: str | None, ffmpeg: str = "ffmpeg") -> str | None:
    """Give the newest picture of the camera to the tracker, when it is not the picture `seen`. Returns the
    sequence of the picture. Raises onboard.ConsoleError, OSError or ValueError."""
    frame = robot.console.frame()
    if frame.sequence and frame.sequence == seen:
        return seen
    tracker.submit(robot.camera, onboard.jpeg_of(frame, ffmpeg))
    return frame.sequence


def watch_camera(robot: Gorino, tracker: Tracker, fps: float) -> None:
    """The camera thread: read the pictures of the camera from the Console, `fps` per second. A simulated robot has
    no pictures: its simulator gives the positions of the camera, so the thread ends at once."""
    if robot.simulated:
        return
    seen, shown = None, ""
    while not robot.closed:
        began = time.monotonic()
        try:
            seen, problem = relay(robot, tracker, seen), ""
        except (onboard.ConsoleError, OSError, ValueError, subprocess.SubprocessError) as error:
            problem = f"The Onboard Console gives no picture of the camera: {error}"
        if problem and problem != shown:
            tracker.set_camera(robot.camera, "lost", problem)
        elif shown and not problem and (tracker.camera_state(robot.camera) or {}).get("message") == shown:
            tracker.set_camera(robot.camera, "ready", "Pictures from the Onboard Console")    # not over a lost locator
        shown = problem
        time.sleep(max(0.05, 1 / fps - (time.monotonic() - began)))

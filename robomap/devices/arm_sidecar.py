#!/usr/bin/env python3
"""Arm side of the station. It runs on the computer of the reBot Arm B601-DM; the station (robomap/station/arm.py) starts it over ssh.

The wave is a motion that a person recorded on the teleoperation rig of the Halo (robomap/station/motion.py).
A drawing is a path of absolute joint angles that the station computes, for example the graph of y = x**2 in the
air (robomap/station/graph.py).

One JSON object per line in each direction:
  in    {"do": "ping"}                  the hub is alive; the hub sends this 2 times per second
        {"do": "learn", "hz": 50, "frames": [[J1, ..., J6 in degrees], ...]}   the wave; the hub sends it first
        {"do": "wave", "times": 2}      play the wave
        {"do": "draw", "hz": 50, "frames": [[J1, ..., J6 in degrees], ...]}    go to the first frame, play the path,
                                        and go back to the start pose
        {"do": "stop"}
  out   {"joints": [{"joint": 1, "state": "disabled", "angle_deg": 4.1, "motor_c": 31}, ...]}   2 times per second
        {"motion": "started" | "done" | "stopped" | "refused" | "failed", "why": "..."}   of a wave or a drawing
        {"problem": "..."}              the motors do not answer

This program is the last one before the motors, so the safety rules are here and not in the hub:
  - The wave plays from the pose of the arm at the start: each joint moves by the change that the recording shows.
    Only the joints that move more than 1 degree in the recording switch on. The gripper never does. The other
    joints stay off and must not move.
  - A drawing switches on J1 to J6. The arm goes from its start pose to the first frame and from the last frame
    back to the start pose at RETURN_DEG_S. Each frame of the path must be inside the angle limits: the program
    refuses the path, it does not cut it.
  - In every motion each joint stays inside LIMITS_DEG, below its top speed TOP_DEG_S and below its top acceleration
    TOP_DEG_S2. The elbow, the wrist and the tip of the gripper stay FLOOR_M above the foot of the arm, on the model
    of the arm (CHAIN). A motion lasts at most MAX_S seconds.
  - The motors are on only during the motion. Their own watchdog switches them off after 250 ms without a command,
    so a dead program or a dead computer cannot leave a motor on.
  - When the hub says stop, when the hub is silent for 2 s and when the link closes, the arm goes back to its start
    pose at RETURN_DEG_S, then the motors switch off. So a raised arm does not fall.
  - When a motor goes off, when a motor does not follow its target and when a joint that is off moves, all motors
    switch off at once.

During the motion the motors run in MIT mode (a position and a speed target, with a stiffness and a damping gain).
The factory gains of the position-speed mode are too soft to lift the arm. The gains are the ones of the rig.
After the motion each motor gets back its own mode.

The CAN bus code is the one of /usr/local/bin/rebotctl, which was tested on this arm. Python standard library only.
"""
import ctypes
import fcntl
import importlib.util
import json
import math
import os
import select
import signal
import struct
import sys
import time
from importlib.machinery import SourceFileLoader
from collections import deque

REBOTCTL = "/usr/local/bin/rebotctl"
JOINTS = (1, 2, 3, 4, 5, 6)   # the joints that a motion may move; the gripper (7) has another zero on each arm
# The limits of every motion, a wave or a drawing. The angles are inside the ranges of the vendor model.
LIMITS_DEG = {1: (-140.0, 140.0), 2: (-180.0, 2.0), 3: (-180.0, 2.0),     # J2 and J3 rest at their upper end
              4: (-75.0, 85.0), 5: (-80.0, 80.0), 6: (-80.0, 80.0)}
TOP_DEG_S = {1: 90.0, 2: 90.0, 3: 120.0, 4: 180.0, 5: 180.0, 6: 180.0}
TOP_DEG_S2 = {1: 300.0, 2: 300.0, 3: 400.0, 4: 900.0, 5: 900.0, 6: 900.0}   # the recorded wave needs 60 % at most
PUSH_STEPS = 5                # the acceleration is measured over 0.1 s, so that 0.01 degree steps in a frame do not count
# The model of the arm: Rebot_Arm_description/DM/urdf/ReBot_Arm_DM.urdf of github.com/Seeed-Projects/reBot-DevArm.
# Per joint: the origin (metres) and the fixed turn (roll, pitch, yaw) of its frame in the frame before it, and the
# sign of its turn about the z axis of its frame. The zero of each motor is the zero of the model: J2 and J3 at 0
# are the folded rest pose. The frame of the foot: x to the front of the arm, y to its left, z up.
CHAIN = (((-0.00008416, 0.0, 0.08465), (0.0, 0.0, 0.0), 1),
         ((0.020084, 0.031625, 0.05555), (-math.pi / 2, 0.0, 0.0), -1),
         ((-0.264, 0.0, 0.0), (0.0, 0.0, 0.0), 1),
         ((0.2426, -0.054, -0.001625), (0.0, 0.0, 0.0), 1),
         ((0.078308, -0.0375, -0.03), (-math.pi / 2, 0.0, 0.0), 1),
         ((0.028008, 0.0, 0.04), (0.0, math.pi / 2, 0.0), 1))
TIP_M = 0.15539               # the tip of the gripper (end_link of the model), on the z axis of the frame of J6
FLOOR_M = 0.05                # the elbow, the wrist and the tip stay this high above the foot of the arm
GAINS = {1: (45.0, 5.0), 2: (120.0, 5.0), 3: (160.0, 5.0),   # stiffness (Nm/rad) and damping (Nm s/rad) in MIT mode:
         4: (40.0, 1.5), 5: (9.0, 1.0), 6: (8.0, 1.0)}       # the gains of the rig (Roborun) for this arm
MIT, POSITION_SPEED = 1, 2    # values of the control mode register (10)
HZ = 50                       # one target each 20 ms
STEP_S = 1 / HZ
MAX_TIMES = 3
MAX_S = 40.0
ACTIVE_DEG = 1.0              # a joint that moves less than this in the recording stays off
RETURN_DEG_S = 30.0           # the way back to the start pose
FOLLOW_DEG = 8.0              # each motor must stay this near to its target
OTHER_DEG = 5.0               # no joint that is off may move more than this during the motion
SILENCE_S = 2.0               # the motion ends when the hub is silent for this time
WATCHDOG = 5000               # 250 ms, in counts of 50 microseconds
REPORT_S = 0.5
IMU_JOINTS = (1, 3)
IMU_SPAN_DEG = (30.0, 15.0)
IMU_SPEED_DEG_S = 8.0
IMU_ACCEL_DEG_S2 = 40.0
IMU_INPUT_S = .5

rebot = None                  # the module of rebotctl; main() loads it, so that the tests need no arm
closing = False               # SIGHUP or SIGTERM arrived: end the motion the soft way, then end the program


class Refusal(Exception):
    """The wave does not start. No motor was switched on."""


class Failure(Exception):
    """The wave ends early. The motors are switched off."""


def emit(**report) -> None:
    try:
        os.write(1, (json.dumps(report) + "\n").encode())
    except BlockingIOError:
        pass                  # the link is full: lose the report, do not delay the motors


class Inbox:
    """The commands of the hub from standard input, read without a wait."""

    def __init__(self):
        os.set_blocking(0, False)
        self.rest = b""
        self.heard = time.monotonic()
        self.orders = deque()

    def read(self, wait_s: float) -> list:
        """Commands that arrived, after at most wait_s. EOFError when the link is closed."""
        if self.orders:
            return [self.orders.popleft()]
        if not select.select([0], [], [], wait_s)[0]:
            return []
        chunk = os.read(0, 65536)
        if not chunk:
            raise EOFError
        self.heard = time.monotonic()
        *lines, self.rest = (self.rest + chunk).split(b"\n")
        self.orders.extend(json.loads(line) for line in lines if line.strip())
        return [self.orders.popleft()] if self.orders else []


def described(joint: int, data: bytes, scale) -> dict:
    """One motor reply as the hub shows it."""
    return {"joint": joint, "state": rebot.STATE.get(data[0] >> 4, hex(data[0] >> 4)),
            "angle_deg": round(math.degrees(rebot.position(data, scale)), 1),
            "motor_c": max(data[6], data[7])}


def report(bus, scales: dict) -> None:
    emit(joints=[described(joint, bus.feedback(joint), scales[joint]) for joint in rebot.JOINTS])


def ramp(source: list, goal: list) -> list:
    """Targets (radians) from source to goal, one per step, with a soft start and end at most RETURN_DEG_S fast."""
    far = max((abs(g - s) for s, g in zip(source, goal)), default=0.0)
    steps = max(1, math.ceil(math.pi / 2 * far / math.radians(RETURN_DEG_S) * HZ))
    return [[s + (g - s) * (.5 - .5 * math.cos(math.pi * k / steps)) for s, g in zip(source, goal)]
            for k in range(1, steps + 1)]


def rotation(roll: float, pitch: float, yaw: float) -> tuple:
    cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
    return ((cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
            (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
            (-sp, cp * sr, cp * cr))


FIXED = tuple(rotation(*turn) for _, turn, _ in CHAIN)


def pose(angles) -> tuple[list, tuple]:
    """The points of J1 to J6 and of the tip (metres, in the frame of the foot) for the angles of J1 to J6 (radians),
    and the direction in which the gripper points."""
    r, p, points = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)), (0.0, 0.0, 0.0), []
    for (origin, _, sign), fixed, angle in zip(CHAIN, FIXED, angles):
        p = tuple(p[i] + r[i][0] * origin[0] + r[i][1] * origin[1] + r[i][2] * origin[2] for i in range(3))
        c, s = math.cos(sign * angle), math.sin(sign * angle)
        f = [[sum(r[i][k] * fixed[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
        r = tuple((row[0] * c + row[1] * s, row[1] * c - row[0] * s, row[2]) for row in f)
        points.append(p)
    z = (r[0][2], r[1][2], r[2][2])
    points.append(tuple(a + TIP_M * b for a, b in zip(p, z)))
    return points, z


def extremes(column: list) -> tuple[float, float]:
    """The top speed (radians per second) and the top acceleration (radians per second squared, over PUSH_STEPS
    steps) of one joint, from its targets (radians, one per step)."""
    speed = max((abs(b - a) for a, b in zip(column, column[1:])), default=0.0) * HZ
    w = PUSH_STEPS
    push = max((abs(column[k + w] - 2 * column[k] + column[k - w]) for k in range(w, len(column) - w)), default=0.0)
    return speed, push * (HZ / w) ** 2


def limited(moving: list, rows: list) -> None:
    """Refuses targets (radians, one row per step) that turn a joint faster than TOP_DEG_S, or that speed it up or
    slow it down more than TOP_DEG_S2."""
    for k, joint in enumerate(moving):
        speed, push = extremes([row[k] for row in rows])
        if speed > math.radians(TOP_DEG_S[joint]) + 1e-9:
            raise Refusal(f"the motion turns J{joint} at {math.degrees(speed):.0f} degrees per second; "
                          f"the arm program allows {TOP_DEG_S[joint]:g}")
        if push > math.radians(TOP_DEG_S2[joint]) + 1e-9:
            raise Refusal(f"the motion speeds up J{joint} at {math.degrees(push):.0f} degrees per second squared; "
                          f"the arm program allows {TOP_DEG_S2[joint]:g}")


def clear(moving: list, plan: list, angles: dict) -> None:
    """Refuses a plan that takes the elbow, the wrist or the tip lower than FLOOR_M. The joints that do not move stay
    at `angles`."""
    q = [angles[joint] for joint in JOINTS]
    columns = [JOINTS.index(joint) for joint in moving]
    for row in plan:
        for i, value in zip(columns, row):
            q[i] = value
        low = min(point[2] for point in pose(q)[0][2:])
        if low < FLOOR_M:
            raise Refusal(f"the motion takes the arm to {low * 100:.0f} cm above its foot; "
                          f"the arm program keeps it {FLOOR_M * 100:g} cm above")


def frames_of(motion: dict, what: str) -> list:
    """The frames of a wave or a path: J1 to J6 in degrees, HZ per second. Raises Refusal."""
    frames = motion.get("frames")
    if motion.get("hz") != HZ or not isinstance(frames, list) or len(frames) < 2 or not all(
            isinstance(row, list) and len(row) == len(JOINTS) and
            all(isinstance(v, (int, float)) and math.isfinite(v) for v in row) for row in frames):
        raise Refusal(f"the {what} of the hub is not {len(JOINTS)} joint angles {HZ} times per second")
    return frames


def standing(angles: dict, moving: list) -> None:
    """Refuses a start pose with a joint that moves outside its angle limits."""
    for joint in moving:
        low, high = LIMITS_DEG[joint]
        if not low <= math.degrees(angles[joint]) <= high:
            raise Refusal(f"J{joint} is at {math.degrees(angles[joint]):.0f} degrees, outside {low:g} to {high:g}")


def planned(angles: dict, motion: dict | None, times) -> tuple[list, list]:
    """The joints that move and their targets (radians), one row per step, for a wave from `angles` (joint -> radians).
    Raises Refusal."""
    if motion is None:
        raise Refusal("the hub did not send the wave")
    if not isinstance(times, int) or not 1 <= times <= MAX_TIMES:
        raise Refusal(f"the arm program plays the wave 1 to {MAX_TIMES} times")
    frames = frames_of(motion, "wave")
    if times * len(frames) / HZ > MAX_S:
        raise Refusal(f"the wave lasts more than {MAX_S:g} s")
    first = frames[0]
    moving = [joint for i, joint in enumerate(JOINTS) if max(abs(row[i] - first[i]) for row in frames) > ACTIVE_DEG]
    if not moving:
        raise Refusal("the wave moves no joint")
    standing(angles, moving)
    columns = [JOINTS.index(joint) for joint in moving]
    rows = [[min(math.radians(LIMITS_DEG[joint][1]), max(math.radians(LIMITS_DEG[joint][0]),
                                                         angles[joint] + math.radians(row[i] - first[i])))
             for joint, i in zip(moving, columns)] for row in frames]
    limited(moving, rows)
    start = [angles[joint] for joint in moving]
    once = rows + ramp(rows[-1], start)
    clear(moving, once, angles)
    return moving, once * times


def traced(angles: dict, path: dict) -> tuple[list, list]:
    """The joints that move and their targets (radians), one row per step, for a drawing from `angles` (joint ->
    radians): the way to the first frame of the path, the path, and the way back to `angles`. Raises Refusal."""
    frames = frames_of(path, "path")
    if len(frames) / HZ > MAX_S:
        raise Refusal(f"the path lasts more than {MAX_S:g} s")
    moving = list(JOINTS)
    standing(angles, moving)
    for i, joint in enumerate(moving):
        low, high = LIMITS_DEG[joint]
        outside = [row[i] for row in frames if not low <= row[i] <= high]
        if outside:
            raise Refusal(f"the path takes J{joint} to {outside[0]:.0f} degrees, outside {low:g} to {high:g}")
    rows = [[math.radians(value) for value in row] for row in frames]
    limited(moving, rows)
    start = [angles[joint] for joint in moving]
    plan = ramp(start, rows[0])[:-1] + rows + ramp(rows[-1], start)      # the way there ends on the first frame
    clear(moving, plan, angles)
    return moving, plan


def checked(bus, ranges: dict, plan_for) -> tuple:
    """The motion that plan_for(angles) gives for the angles of the arm now, after every check that needs no motor on.
    Raises Refusal."""
    before = {joint: bus.feedback(joint) for joint in rebot.JOINTS}
    active = [f"J{joint}" for joint, data in before.items() if data[0] >> 4]
    if active:
        raise Refusal(f"a motor is on or has a fault: {', '.join(active)}")
    angles = {joint: rebot.position(data, ranges[joint][0]) for joint, data in before.items()}
    moving, plan = plan_for(angles)
    modes = {joint: bus.register(joint, 10, "I") for joint in moving}
    unknown = [f"J{joint}" for joint, mode in modes.items() if mode not in (MIT, POSITION_SPEED)]
    if unknown:
        raise Refusal(f"{', '.join(unknown)}: an unknown control mode")
    time.sleep(.05)
    for joint in moving:
        if abs(rebot.position(bus.feedback(joint), ranges[joint][0]) - angles[joint]) > math.radians(.2):
            raise Refusal(f"J{joint} moves now")
    return moving, plan, angles, before, modes


def mit(joint: int, target: float, speed: float, ranges: tuple) -> bytes:
    """One MIT command: go to `target` (radians) at `speed` (radians per second) with the gains of the joint."""
    pmax, vmax, tmax = ranges
    stiffness, damping = GAINS[joint]

    def scaled(value, low, high, bits):
        return round((min(high, max(low, value)) - low) / (high - low) * ((1 << bits) - 1))

    p, v = scaled(target, -pmax, pmax, 16), scaled(speed, -vmax, vmax, 12)
    k, d, t = scaled(stiffness, 0, 500, 12), scaled(damping, 0, 5, 12), scaled(0.0, -tmax, tmax, 12)
    return bytes((p >> 8, p & 0xFF, v >> 4, (v & 0xF) << 4 | k >> 8, k & 0xFF, d >> 4, (d & 0xF) << 4 | t >> 8, t & 0xFF))


def write_register(bus, joint: int, rid: int, value: int) -> None:
    bus.send(0x7ff, struct.pack("<BBBBI", joint, 0, 0x55, rid, value))
    if bus.register(joint, rid, "I") != value:
        raise rebot.CanError(f"J{joint}: the write of register {rid} did not verify")


def drain(bus) -> None:
    """Drop the replies that wait in the queue, so that the next replies belong to the next targets."""
    frame = rebot.Frame()
    while (code := bus.api.CAN_Read(rebot.CHANNEL, ctypes.byref(frame), None)) != 0x20:
        bus.check("read", code)


def drive_replies(bus, joints: list) -> dict:
    """The reply of each motor to its newest target. Raises CanError when one does not come."""
    replies, frame = {}, rebot.Frame()
    deadline = time.monotonic() + rebot.RX_TIMEOUT
    while len(replies) < len(joints):
        if time.monotonic() > deadline:
            missing = [f"J{joint}" for joint in joints if joint not in replies]
            raise rebot.CanError(f"{', '.join(missing)}: no matching CAN reply")
        code = bus.api.CAN_Read(rebot.CHANNEL, ctypes.byref(frame), None)
        if code == 0x20:      # nothing in the queue yet
            time.sleep(.0005)
            continue
        bus.check("read", code)
        joint, data = frame.id - 0x10, bytes(frame.data)
        if joint in joints and frame.kind == 0 and frame.length == 8 and data[0] & 0xF == joint:
            replies[joint] = data
    return replies


def imu_return(source: list, goal: list) -> list:
    """Cosine return with bounded speed AND acceleration, including very short returns."""
    far = max(abs(a - b) for a, b in zip(source, goal))
    seconds = max(math.pi * far / (2 * math.radians(IMU_SPEED_DEG_S)),
                  math.pi * math.sqrt(far / (2 * math.radians(IMU_ACCEL_DEG_S2))))
    steps = max(1, math.ceil(seconds * HZ))
    return [[a + (b - a) * (.5 - .5 * math.cos(math.pi * k / steps))
             for a, b in zip(source, goal)] for k in range(1, steps + 1)]


class ImuMotion:
    """Enable-time origin and one held two-joint session; pings never renew its input deadline."""

    def __init__(self):
        self.origin = None
        self.session = ""
        self.enabled = False
        self.state = "disabled"
        self.restored = False
        self.problem = ""

    def describe(self):
        return {"enabled": self.enabled, "state": self.state, "restored": self.restored,
                "origin_deg": [math.degrees(self.origin[j]) for j in JOINTS] if self.origin else None,
                "controlled_joints": list(IMU_JOINTS), "problem": self.problem or None}

    def reply(self, command=None, error=""):
        fields = {"imu": self.describe()}
        if command is not None:
            fields.update(imu_id=command.get("id"), imu_ok=not error, imu_error=error or None)
        emit(**fields)

    def owns(self, command):
        return self.enabled and command.get("session") == self.session

    def prepare(self, angles):
        if any(abs(angles[j] - self.origin[j]) > math.radians(.3) for j in JOINTS):
            raise Refusal("the arm moved since IMU was enabled; disable and enable again")
        standing(angles, list(IMU_JOINTS))
        start = [angles[j] for j in IMU_JOINTS]
        clear(list(IMU_JOINTS), [start], angles)
        return list(IMU_JOINTS), [start]

    def handle(self, bus, inbox, ranges, command):
        action = command.get("action")
        try:
            if action == "enable":
                session = command.get("session")
                if (not isinstance(session, str) or len(session) != 32 or
                        any(c not in "0123456789abcdef" for c in session)):
                    raise Refusal("invalid IMU session")
                if self.enabled:
                    if session != self.session:
                        raise Refusal("disable the existing IMU mode first")
                else:
                    def capture(angles):
                        standing(angles, list(IMU_JOINTS))
                        row = [angles[j] for j in IMU_JOINTS]
                        clear(list(IMU_JOINTS), [row], angles)
                        return list(IMU_JOINTS), [row]
                    _, _, angles, _, _ = checked(bus, ranges, capture)
                    self.origin, self.session = angles, session
                    self.enabled, self.restored = True, True
                    self.state, self.problem = "ready", ""
                self.reply(command)
            elif (action in ("release", "disable") and command.get("session") == self.session
                  and self.state == "disabled" and self.restored):
                self.reply(command)
            elif not self.owns(command):
                raise Refusal("IMU session is disabled or no longer owns the arm")
            elif action == "engage":
                play(bus, inbox, ranges, self.prepare, manual=self, command=command)
            elif action in ("release", "disable"):
                angles = {j: rebot.position(bus.feedback(j), ranges[j][0]) for j in JOINTS}
                restored = all(abs(angles[j] - self.origin[j]) <= math.radians(.3) for j in JOINTS)
                if not restored:
                    raise Refusal("the idle arm moved externally; original pose is not confirmed")
                self.enabled = action != "disable"
                self.state = "ready" if self.enabled else "disabled"
                self.restored, self.problem = True, ""
                self.reply(command)
            else:
                raise Refusal("hold the IMU clutch before sending targets")
        except (Refusal, rebot.CanError) as error:
            self.reply(command, str(error))

    def stop(self, problem=""):
        self.enabled = False
        self.state = "disabled"
        self.problem = problem
        self.reply()

    def finish(self, success, problem):
        self.restored = success
        self.problem = problem
        if not success:
            self.enabled = False
        self.state = ("ready" if self.enabled else "disabled") if success else "fault"
        self.reply()

    def drive(self, bus, inbox, go, seen, scales, angles, command):
        start = [self.origin[j] for j in IMU_JOINTS]
        target, goal, velocity = start[:], start[:], [0.0, 0.0]
        history = deque([target[:]] * (2 * PUSH_STEPS + 1), maxlen=2 * PUSH_STEPS + 1)
        self.state, self.restored, self.problem = "held", False, ""
        self.reply(command)
        began = last_tick = time.monotonic()
        deadline = began + IMU_INPUT_S
        why, closed, step = "", False, 0
        others = [j for j in rebot.JOINTS if j not in IMU_JOINTS]

        def read_orders():
            nonlocal closed, why
            try:
                return inbox.read(0)
            except EOFError:
                closed, why, self.enabled = True, "the link to the hub closed", False
                return []

        def end(order=None, reason=""):
            nonlocal why
            why = reason
            if order is None or order.get("action") == "disable":
                self.enabled = False
            self.state = "returning"
            self.reply(order)

        while self.state == "held":
            tick = time.monotonic()
            if tick >= deadline or tick - began >= MAX_S or tick - last_tick > .15 or closing:
                end(reason="IMU input expired" if tick >= deadline else "IMU control ended")
            for order in read_orders():
                if order.get("do") == "stop":
                    end(reason="STOP")
                elif order.get("do") == "imu":
                    action = order.get("action")
                    if not self.owns(order) or self.state != "held":
                        self.reply(order, "IMU session is no longer held")
                    elif action in ("release", "disable"):
                        end(order)
                    elif action == "sample":
                        try:
                            values = [order.get("yaw_deg"), order.get("pitch_deg")]
                            if any(isinstance(v, bool) or not isinstance(v, (int, float)) or
                                   not math.isfinite(v) or abs(v) > span
                                   for v, span in zip(values, IMU_SPAN_DEG)):
                                raise Refusal("IMU targets exceed the manual operator bounds")
                            requested = [self.origin[1] + math.radians(values[0]),
                                         self.origin[3] - math.radians(values[1])]
                            goal = [max(math.radians(LIMITS_DEG[j][0]),
                                        min(math.radians(LIMITS_DEG[j][1]), value))
                                    for j, value in zip(IMU_JOINTS, requested)]
                            live = {j: rebot.position(seen[j], scales[j]) for j in JOINTS}
                            clear(list(IMU_JOINTS), [goal], live)
                        except Refusal as error:
                            self.reply(order, str(error))
                            end(reason=str(error))
                        else:
                            deadline = tick + IMU_INPUT_S
                            self.reply(order)
                    else:
                        self.reply(order, "IMU control is busy")
                elif order.get("do") in ("wave", "draw"):
                    emit(motion="refused", why="disable IMU control before another arm motion")
            if closed and self.state == "held":
                end(reason=why)
            if self.state != "held":
                break
            last_tick = tick
            candidate, next_velocity = [], []
            for joint, q, v, wanted in zip(IMU_JOINTS, target, velocity, goal):
                acceleration = max(-math.radians(IMU_ACCEL_DEG_S2),
                                   min(math.radians(IMU_ACCEL_DEG_S2), 16 * (wanted - q) - 8 * v))
                speed = max(-math.radians(IMU_SPEED_DEG_S),
                            min(math.radians(IMU_SPEED_DEG_S), v + acceleration * STEP_S))
                limit = IMU_SPAN_DEG[IMU_JOINTS.index(joint)]
                low = max(math.radians(LIMITS_DEG[joint][0]), self.origin[joint] - math.radians(limit))
                high = min(math.radians(LIMITS_DEG[joint][1]), self.origin[joint] + math.radians(limit))
                position = max(low, min(high, q + speed * STEP_S))
                candidate.append(position)
                next_velocity.append((position - q) * HZ)
            live = {j: rebot.position(seen[j], scales[j]) for j in JOINTS}
            try:
                clear(list(IMU_JOINTS), [candidate], live)
                limited(list(IMU_JOINTS), [*history, candidate])
            except Refusal as error:
                end(reason=str(error))
                break
            go(candidate, next_velocity)
            target, velocity = candidate, next_velocity
            history.append(target)
            step += 1
            if step % 5 == 0:
                other = others[(step // 5 - 1) % len(others)]
                seen[other] = bus.feedback(other)
                if (seen[other][0] >> 4 or
                        abs(rebot.position(seen[other], scales[other]) - angles[other]) > math.radians(OTHER_DEG)):
                    raise Failure(f"J{other} changed while IMU control left it off")
            if step % 25 == 0:
                emit(joints=[described(j, seen[j], scales[j]) for j in rebot.JOINTS], imu=self.describe())
            time.sleep(max(0.0, STEP_S - (time.monotonic() - tick)))

        back = imu_return(target, start)
        live = {j: rebot.position(seen[j], scales[j]) for j in JOINTS}
        clear(list(IMU_JOINTS), back, live)
        limited(list(IMU_JOINTS), [*history, *back])
        for index, row in enumerate(back):
            tick = time.monotonic()
            after = back[index + 1] if index + 1 < len(back) else row
            go(row, [(b - a) * HZ for a, b in zip(row, after)])
            for order in read_orders():
                if order.get("do") == "stop":
                    self.enabled = False
                elif order.get("do") == "imu":
                    if order.get("session") == self.session and order.get("action") in ("release", "disable"):
                        if order["action"] == "disable":
                            self.enabled = False
                        self.reply(order)
                    else:
                        self.reply(order, "the arm is returning to its original pose")
                elif order.get("do") in ("wave", "draw"):
                    emit(motion="refused", why="the arm is returning from IMU control")
            if index % 5 == 0:
                other = others[(index // 5) % len(others)]
                seen[other] = bus.feedback(other)
                if (seen[other][0] >> 4 or
                        abs(rebot.position(seen[other], scales[other]) - angles[other]) > math.radians(OTHER_DEG)):
                    raise Failure(f"J{other} changed during IMU return")
            time.sleep(max(0.0, STEP_S - (time.monotonic() - tick)))
        return "done", why, closed


def play(bus, inbox: Inbox, ranges: dict, plan_for, manual=None, command=None) -> None:
    """Play a checked wave/drawing or a held IMU session, sharing the same motor guards."""
    try:
        moving, plan, angles, seen, modes = checked(bus, ranges, plan_for)
    except Refusal as refusal:
        if manual:
            manual.reply(command, str(refusal))
        else:
            emit(motion="refused", why=str(refusal))
        return
    scales = {joint: limits[0] for joint, limits in ranges.items()}
    start = [angles[joint] for joint in moving]
    others = [joint for joint in rebot.JOINTS if joint not in moving]
    original_watchdogs = {joint: bus.register(joint, 9, "I") for joint in moving}
    on, switched = [], []

    def go(targets: list, speeds: list) -> list:
        """Send one target to each motor. Returns the angles of the joints."""
        for joint, target, speed in zip(moving, targets, speeds):
            bus.send(joint, mit(joint, target, speed, ranges[joint]))
        replies = drive_replies(bus, moving)
        actual = []
        for joint, target in zip(moving, targets):
            data = seen[joint] = replies[joint]
            if data[0] >> 4 != 1:
                raise Failure(f"the motor of J{joint} went off: {rebot.STATE.get(data[0] >> 4, hex(data[0] >> 4))}")
            angle = rebot.position(data, scales[joint])
            if abs(angle - target) > math.radians(FOLLOW_DEG):
                raise Failure(f"J{joint} does not follow its target")
            actual.append(angle)
        return actual

    still = [0.0] * len(moving)
    ended, why, closed = "done", "", False
    try:
        for joint, angle in zip(moving, start):
            original = original_watchdogs[joint]
            bus.watchdog(joint, min(original, WATCHDOG) if original else WATCHDOG)
            if modes[joint] != MIT:
                write_register(bus, joint, 10, MIT)
                switched.append(joint)
            hold = mit(joint, angle, 0.0, ranges[joint])
            bus.send(joint, hold)
            bus.system(joint, 0xfc)               # motor on
            on.append(joint)
            bus.send(joint, hold)
            if abs(rebot.position(bus.drive_reply(joint, state=1), scales[joint]) - angle) > math.radians(.5):
                raise Failure(f"J{joint} moved when its motor went on")
        go(start, still)
        drain(bus)
        if manual:
            ended, why, closed = manual.drive(bus, inbox, go, seen, scales, angles, command)
            start = [manual.origin[j] for j in moving]
        else:
            emit(motion="started")
            step, returning, target = 0, False, start
            while step < len(plan):
                tick = time.monotonic()
                target = plan[step]
                after = plan[step + 1] if step + 1 < len(plan) else target
                go(target, [(b - a) * HZ for a, b in zip(target, after)])
                step += 1
                if not returning:
                    back = None
                    try:
                        if any(order.get("do") == "stop" for order in inbox.read(0)):
                            back = "stopped", ""
                    except EOFError:
                        back, closed = ("failed", "the link to the hub closed"), True
                    if back is None and closing:
                        back, closed = ("failed", "the arm program was asked to end"), True
                    if back is None and tick - inbox.heard > SILENCE_S:
                        back = "failed", f"the hub was silent for {SILENCE_S:g} s"
                    if back:
                        (ended, why), returning = back, True
                        plan, step = ramp(target, start), 0
                if step % 10 == 0 and others:
                    other = others[step // 10 % len(others)]
                    data = seen[other] = bus.feedback(other)
                    if abs(rebot.position(data, scales[other]) - angles[other]) > math.radians(OTHER_DEG):
                        raise Failure(f"J{other} moved during the motion")
                if step % 25 == 0:
                    emit(joints=[described(joint, seen[joint], scales[joint]) for joint in rebot.JOINTS])
                time.sleep(max(0.0, STEP_S - (time.monotonic() - tick)))
        settled = time.monotonic() + .5
        actual = go(start, still)
        while time.monotonic() < settled and max(abs(a - s) for a, s in zip(actual, start)) > math.radians(.3):
            time.sleep(STEP_S)
            actual = go(start, still)
        if manual and max(abs(a - s) for a, s in zip(actual, start)) > math.radians(.3):
            raise Failure("the arm did not return to its captured IMU origin")
    except (Failure, Refusal, rebot.CanError) as error:
        ended, why = "failed", str(error)
    finally:
        for joint in reversed(on):
            bus.system(joint, 0xfd)               # motor off
        unconfirmed = []
        for joint in on:
            try:
                bus.feedback(joint, state=0)
            except rebot.CanError:
                unconfirmed.append(f"J{joint}")
        if unconfirmed:
            # the 250 ms watchdog stays set: the motor goes off by itself when this program ends
            if manual:
                manual.finish(False, "motor off was not confirmed")
            emit(motion="failed", why=f"{', '.join(unconfirmed)}: the arm program could not confirm that the motor "
                                    "is off. Cut the motor power at the arm.")
            raise rebot.CanError(f"{', '.join(unconfirmed)} did not confirm off")
        for joint in on:
            bus.watchdog(joint, original_watchdogs[joint])
        for joint in switched:
            write_register(bus, joint, 10, modes[joint])
    if manual:
        manual.finish(ended == "done", why)
        report(bus, scales)
    else:
        emit(motion=ended, why=why)
    if closed:
        raise EOFError


def serve(bus, inbox: Inbox) -> None:
    ranges, scales, due, motion = None, None, 0.0, None
    imu = ImuMotion()
    while not closing:
        if time.monotonic() >= due:
            due = time.monotonic() + REPORT_S
            try:
                if ranges is None:                # (pmax, vmax, tmax) of each motor
                    ranges = {joint: rebot.positions(bus, joint) for joint in rebot.JOINTS}
                    scales = {joint: limits[0] for joint, limits in ranges.items()}
                report(bus, scales)
                imu.reply()
            except rebot.CanError as error:
                emit(problem=f"The motors of the arm do not answer ({error}). Is the power of the arm on?")
        for command in inbox.read(max(0.0, due - time.monotonic())):
            if command["do"] == "learn":
                motion = command
            elif command["do"] == "stop":
                imu.stop("STOP")
            elif command["do"] == "imu" and ranges is None:
                imu.reply(command, "the motors of the arm do not answer")
            elif command["do"] == "imu":
                imu.handle(bus, inbox, ranges, command)
            elif command["do"] in ("wave", "draw") and imu.enabled:
                emit(motion="refused", why="disable IMU control before another arm motion")
            elif command["do"] in ("wave", "draw") and ranges is None:
                emit(motion="refused", why="the motors of the arm do not answer")
            elif command["do"] == "wave":
                play(bus, inbox, ranges, lambda angles: planned(angles, motion, command.get("times")))
            elif command["do"] == "draw":
                play(bus, inbox, ranges, lambda angles: traced(angles, command))


def interrupted(signum, frame):
    global closing
    closing = True                                # a running wave takes the arm back to its start pose first


def main() -> int:
    global rebot
    loader = SourceFileLoader("rebotctl", REBOTCTL)
    rebot = importlib.util.module_from_spec(importlib.util.spec_from_loader("rebotctl", loader))
    loader.exec_module(rebot)
    for sig in (signal.SIGHUP, signal.SIGTERM):
        signal.signal(sig, interrupted)
    os.set_blocking(1, False)
    inbox = Inbox()
    try:
        with open("/run/lock/rebotctl.lock", "a") as lock:
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                emit(problem="Another program uses the motors of the arm now (rebotctl or a second hub).")
                return 1
            with rebot.Pcan() as bus:
                serve(bus, inbox)
    except (rebot.CanError, OSError) as error:
        emit(problem=f"The arm program stopped: {error}")
        return 1
    except (EOFError, KeyboardInterrupt):
        pass
    return 0


if __name__ == "__main__":
    sys.exit(main())

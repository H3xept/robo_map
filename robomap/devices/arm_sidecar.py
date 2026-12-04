#!/usr/bin/env python3
"""Arm side of the station. It runs on the computer of the reBot Arm B601-DM; the station (robomap/station/arm.py) starts it over ssh.

The wave is a motion that a person recorded on the teleoperation rig of the Halo (robomap/station/motion.py).

One JSON object per line in each direction:
  in    {"do": "ping"}                  the hub is alive; the hub sends this 2 times per second
        {"do": "learn", "hz": 50, "frames": [[J1, ..., J6 in degrees], ...]}   the wave; the hub sends it first
        {"do": "wave", "times": 2}      play the wave
        {"do": "stop"}
  out   {"joints": [{"joint": 1, "state": "disabled", "angle_deg": 4.1, "motor_c": 31}, ...]}   2 times per second
        {"wave": "started" | "done" | "stopped" | "refused" | "failed", "why": "..."}
        {"problem": "..."}              the motors do not answer

This program is the last one before the motors, so the safety rules are here and not in the hub:
  - The wave plays from the pose of the arm at the start: each joint moves by the change that the recording shows.
    Only the joints that move more than 1 degree in the recording switch on. The gripper never does. The other
    joints stay off and must not move.
  - Each joint stays inside fixed angles and below a fixed top speed. A wave lasts at most MAX_S seconds.
  - The motors are on only during the wave. Their own watchdog switches them off after 250 ms without a command,
    so a dead program or a dead computer cannot leave a motor on.
  - When the hub says stop, when the hub is silent for 2 s and when the link closes, the arm goes back to its start
    pose at RETURN_DEG_S, then the motors switch off. So a raised arm does not fall.
  - When a motor goes off, when a motor does not follow its target and when a joint that is off moves, all motors
    switch off at once.

During the wave the motors run in MIT mode (a position and a speed target, with a stiffness and a damping gain).
The factory gains of the position-speed mode are too soft to lift the arm. The gains are the ones of the rig.
After the wave each motor gets back its own mode.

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

REBOTCTL = "/usr/local/bin/rebotctl"
JOINTS = (1, 2, 3, 4, 5, 6)   # the joints that a wave may move; the gripper (7) has another zero on each arm
LIMITS_DEG = {1: (-140.0, 140.0), 2: (-180.0, 2.0), 3: (-180.0, 2.0),     # J2 and J3 rest at their upper end
              4: (-75.0, 85.0), 5: (-80.0, 80.0), 6: (-80.0, 80.0)}
TOP_DEG_S = {1: 90.0, 2: 90.0, 3: 120.0, 4: 180.0, 5: 180.0, 6: 180.0}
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
OTHER_DEG = 5.0               # no joint that is off may move more than this during the wave
SILENCE_S = 2.0               # the wave ends when the hub is silent for this time
WATCHDOG = 5000               # 250 ms, in counts of 50 microseconds
REPORT_S = 0.5

rebot = None                  # the module of rebotctl; main() loads it, so that the tests need no arm
closing = False               # SIGHUP or SIGTERM arrived: end the wave the soft way, then end the program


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

    def read(self, wait_s: float) -> list:
        """Commands that arrived, after at most wait_s. EOFError when the link is closed."""
        if not select.select([0], [], [], wait_s)[0]:
            return []
        chunk = os.read(0, 65536)
        if not chunk:
            raise EOFError
        self.heard = time.monotonic()
        *lines, self.rest = (self.rest + chunk).split(b"\n")
        return [json.loads(line) for line in lines if line.strip()]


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


def planned(angles: dict, motion: dict | None, times) -> tuple[list, list]:
    """The joints that move and their targets (radians), one row per step, for a wave from `angles` (joint -> radians).
    Raises Refusal."""
    if motion is None:
        raise Refusal("the hub did not send the wave")
    if not isinstance(times, int) or not 1 <= times <= MAX_TIMES:
        raise Refusal(f"the arm program plays the wave 1 to {MAX_TIMES} times")
    frames = motion.get("frames")
    if motion.get("hz") != HZ or not isinstance(frames, list) or len(frames) < 2 or not all(
            isinstance(row, list) and len(row) == len(JOINTS) and
            all(isinstance(v, (int, float)) and math.isfinite(v) for v in row) for row in frames):
        raise Refusal(f"the wave of the hub is not {len(JOINTS)} joint angles {HZ} times per second")
    if times * len(frames) / HZ > MAX_S:
        raise Refusal(f"the wave lasts more than {MAX_S:g} s")
    first = frames[0]
    moving = [joint for i, joint in enumerate(JOINTS) if max(abs(row[i] - first[i]) for row in frames) > ACTIVE_DEG]
    if not moving:
        raise Refusal("the wave moves no joint")
    for joint in moving:
        low, high = LIMITS_DEG[joint]
        if not low <= math.degrees(angles[joint]) <= high:
            raise Refusal(f"J{joint} is at {math.degrees(angles[joint]):.0f} degrees, outside {low:g} to {high:g}")
    columns = [JOINTS.index(joint) for joint in moving]
    rows = [[min(math.radians(LIMITS_DEG[joint][1]), max(math.radians(LIMITS_DEG[joint][0]),
                                                         angles[joint] + math.radians(row[i] - first[i])))
             for joint, i in zip(moving, columns)] for row in frames]
    for k, joint in enumerate(moving):
        top = max(abs(b[k] - a[k]) for a, b in zip(rows, rows[1:])) * HZ
        if top > math.radians(TOP_DEG_S[joint]) + 1e-9:
            raise Refusal(f"the wave turns J{joint} at {math.degrees(top):.0f} degrees per second; "
                          f"the arm program allows {TOP_DEG_S[joint]:g}")
    start = [angles[joint] for joint in moving]
    return moving, (rows + ramp(rows[-1], start)) * times


def checked(bus, ranges: dict, motion: dict | None, times) -> tuple:
    """The wave, after every check that needs no motor on. Raises Refusal."""
    before = {joint: bus.feedback(joint) for joint in rebot.JOINTS}
    active = [f"J{joint}" for joint, data in before.items() if data[0] >> 4]
    if active:
        raise Refusal(f"a motor is on or has a fault: {', '.join(active)}")
    angles = {joint: rebot.position(data, ranges[joint][0]) for joint, data in before.items()}
    moving, plan = planned(angles, motion, times)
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


def wave(bus, inbox: Inbox, ranges: dict, motion: dict | None, times) -> None:
    try:
        moving, plan, angles, seen, modes = checked(bus, ranges, motion, times)
    except Refusal as refusal:
        emit(wave="refused", why=str(refusal))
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
        emit(wave="started")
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
                if back:                          # the soft way: back to the start pose, then the motors go off
                    (ended, why), returning = back, True
                    plan, step = ramp(target, start), 0
            if step % 10 == 0 and others:         # one joint that is off, each 0.2 s
                other = others[step // 10 % len(others)]
                data = seen[other] = bus.feedback(other)
                if abs(rebot.position(data, scales[other]) - angles[other]) > math.radians(OTHER_DEG):
                    raise Failure(f"J{other} moved during the wave")
            if step % 25 == 0:                    # the newest reply of each motor, 2 times per second
                emit(joints=[described(joint, seen[joint], scales[joint]) for joint in rebot.JOINTS])
            time.sleep(max(0.0, STEP_S - (time.monotonic() - tick)))
        settled = time.monotonic() + .5           # stand still before the motors go off
        while time.monotonic() < settled and max(abs(a - s) for a, s in zip(go(start, still), start)) > math.radians(.3):
            time.sleep(STEP_S)
    except (Failure, rebot.CanError) as error:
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
            emit(wave="failed", why=f"{', '.join(unconfirmed)}: the arm program could not confirm that the motor "
                                    "is off. Cut the motor power at the arm.")
            raise rebot.CanError(f"{', '.join(unconfirmed)} did not confirm off")
        for joint in on:
            bus.watchdog(joint, original_watchdogs[joint])
        for joint in switched:
            write_register(bus, joint, 10, modes[joint])
    emit(wave=ended, why=why)
    if closed:
        raise EOFError


def serve(bus, inbox: Inbox) -> None:
    ranges, scales, due, motion = None, None, 0.0, None
    while not closing:
        if time.monotonic() >= due:
            due = time.monotonic() + REPORT_S
            try:
                if ranges is None:                # (pmax, vmax, tmax) of each motor
                    ranges = {joint: rebot.positions(bus, joint) for joint in rebot.JOINTS}
                    scales = {joint: limits[0] for joint, limits in ranges.items()}
                report(bus, scales)
            except rebot.CanError as error:
                emit(problem=f"The motors of the arm do not answer ({error}). Is the power of the arm on?")
        for command in inbox.read(max(0.0, due - time.monotonic())):
            if command["do"] == "learn":
                motion = command
            elif command["do"] == "wave":
                if ranges is None:
                    emit(wave="refused", why="the motors of the arm do not answer")
                else:
                    wave(bus, inbox, ranges, motion, command.get("times"))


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

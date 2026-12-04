#!/usr/bin/env python3
"""Arm side of the claw controller. It runs on the computer of the reBot Arm B601-DM; claw/hub.py starts it over ssh.

One JSON object per line in each direction:
  in    {"do": "ping"}                  the hub is alive; the hub sends this 2 times per second
        {"do": "wave", "joint": 5, "swing_deg": 20, "speed_deg_s": 30, "times": 3}
        {"do": "stop"}
  out   {"joints": [{"joint": 1, "state": "disabled", "angle_deg": 4.1, "motor_c": 31}, ...]}   2 times per second
        {"wave": "started" | "done" | "stopped" | "refused" | "failed", "why": "..."}
        {"problem": "..."}              the motors do not answer

This program is the last one before the motors, so the safety rules are here and not in the hub:
  - Only one wrist joint moves. The other 6 motors stay off.
  - The swing, the speed and the count have fixed upper limits. The joint stays 10 degrees away from its end.
  - The motor is on only during the wave. Its own watchdog switches it off after 250 ms without a command,
    so a dead program or a dead computer cannot leave the motor on.
  - The wave ends early when the hub says stop, when the hub is silent for 2 s, when the link closes, when the
    motor does not follow its target, and when another joint moves.

The CAN bus code is the one of /usr/local/bin/rebotctl, which was tested on this arm. Python standard library only.
"""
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
WAVE_JOINTS = (4, 5, 6)       # wrist joints only: a mistake of the hub cannot move the base, shoulder or elbow
MAX_SWING_DEG = 30.0          # to each side
MAX_SPEED_DEG_S = 60.0
MAX_TIMES = 5
END_DEG = 80.0                # the wrist joints turn 90 degrees to each side; the wave stays inside 80
FOLLOW_DEG = 8.0              # the motor must stay this near to its target
OTHER_DEG = 5.0               # no other joint may move more than this during the wave
SILENCE_S = 2.0               # the wave ends when the hub is silent for this time
WATCHDOG = 5000               # 250 ms, in counts of 50 microseconds
STEP_S = 0.02                 # one target each 20 ms
REPORT_S = 0.5

loader = SourceFileLoader("rebotctl", REBOTCTL)
rebot = importlib.util.module_from_spec(importlib.util.spec_from_loader("rebotctl", loader))
loader.exec_module(rebot)


class Refusal(Exception):
    """The wave does not start. No motor was switched on."""


class Failure(Exception):
    """The wave ends early. The motor is switched off."""


def emit(**report) -> None:
    try:
        os.write(1, (json.dumps(report) + "\n").encode())
    except BlockingIOError:
        pass                  # the link is full: lose the report, do not delay the motor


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


def checked(bus, scales: dict, command: dict) -> tuple:
    """The wave that the command asks for, after every check that needs no motor. Raises Refusal."""
    joint, times = int(command["joint"]), int(command["times"])
    swing, speed = float(command["swing_deg"]), float(command["speed_deg_s"])
    if joint not in WAVE_JOINTS or not 1 <= times <= MAX_TIMES:
        raise Refusal(f"the arm program waves with joint {WAVE_JOINTS}, 1 to {MAX_TIMES} times")
    if not 0 < swing <= MAX_SWING_DEG or not 0 < speed <= MAX_SPEED_DEG_S:
        raise Refusal(f"the arm program allows a swing up to {MAX_SWING_DEG:g} degrees "
                      f"and a speed up to {MAX_SPEED_DEG_S:g} degrees per second")
    if bus.register(joint, 10, "I") != 2:
        raise Refusal(f"J{joint} is not in the position-speed mode")
    before = {j: bus.feedback(j) for j in rebot.JOINTS}
    active = [f"J{j}" for j, data in before.items() if data[0] >> 4]
    if active:
        raise Refusal(f"a motor is on or has a fault: {', '.join(active)}")
    angles = {j: rebot.position(data, scales[j]) for j, data in before.items()}
    time.sleep(.05)
    start = rebot.position(bus.feedback(joint), scales[joint])
    if abs(start - angles[joint]) > math.radians(.2):
        raise Refusal(f"J{joint} moves now")
    if abs(math.degrees(start)) + swing > END_DEG:
        raise Refusal(f"J{joint} is at {math.degrees(start):.0f} degrees. A swing of {swing:g} degrees "
                      f"goes past {END_DEG:g} degrees")
    return joint, times, math.radians(swing), math.radians(speed), start, angles, before


def wave(bus, inbox: Inbox, scales: dict, command: dict) -> None:
    try:
        joint, times, swing, speed, start, angles, seen = checked(bus, scales, command)
    except Refusal as refusal:
        emit(wave="refused", why=str(refusal))
        return
    scale = scales[joint]
    others = [j for j in rebot.JOINTS if j != joint]
    period = 2 * math.pi * swing / speed          # the top speed of the swing is `speed`
    total = times * period
    original_watchdog = bus.register(joint, 9, "I")

    def go(target: float) -> float:
        """Send one target. Returns the angle of the joint."""
        bus.send(0x100 + joint, struct.pack("<ff", target, 2 * speed))
        data = seen[joint] = bus.drive_reply(joint)
        if data[0] >> 4 != 1:
            raise Failure(f"the motor of J{joint} went off: {rebot.STATE.get(data[0] >> 4, hex(data[0] >> 4))}")
        actual = rebot.position(data, scale)
        if abs(actual - target) > math.radians(FOLLOW_DEG):
            raise Failure(f"J{joint} does not follow its target")
        return actual

    ended, why = "done", ""
    try:
        bus.watchdog(joint, min(original_watchdog, WATCHDOG) if original_watchdog else WATCHDOG)
        hold = struct.pack("<ff", start, 2 * speed)
        bus.send(0x100 + joint, hold)
        bus.system(joint, 0xfc)                   # motor on
        bus.send(0x100 + joint, hold)
        if abs(rebot.position(bus.drive_reply(joint, state=1), scale) - start) > math.radians(.5):
            raise Failure(f"J{joint} moved when its motor went on")
        emit(wave="started")
        began, target, step = time.monotonic(), start, 0
        while True:
            tick = time.monotonic()
            t = tick - began
            if t >= total:
                target = start
                break
            # a sine swing that starts and ends softly: the first and the last half swing grow from zero
            soft = .5 - .5 * math.cos(math.pi * min(1.0, 2 * t / period, 2 * (total - t) / period))
            target = start + swing * soft * math.sin(2 * math.pi * t / period)
            actual = go(target)
            if any(order["do"] == "stop" for order in inbox.read(0)):
                ended, target = "stopped", actual
                break
            if tick - inbox.heard > SILENCE_S:
                raise Failure(f"the hub was silent for {SILENCE_S:g} s")
            step += 1
            if step % 10 == 0:                    # one other joint each 0.2 s
                other = others[step // 10 % len(others)]
                data = seen[other] = bus.feedback(other)
                if abs(rebot.position(data, scales[other]) - angles[other]) > math.radians(OTHER_DEG):
                    raise Failure(f"J{other} moved during the wave")
            if step % 25 == 0:                    # the newest reply of each motor, 2 times per second
                emit(joints=[described(j, seen[j], scales[j]) for j in rebot.JOINTS])
            time.sleep(max(0.0, STEP_S - (time.monotonic() - tick)))
        settled = time.monotonic() + .5           # stand still before the motor goes off
        while time.monotonic() < settled and abs(go(target) - target) > math.radians(.3):
            time.sleep(STEP_S)
    except (Failure, rebot.CanError) as error:
        ended, why = "failed", str(error)
    finally:
        bus.system(joint, 0xfd)                   # motor off
        try:
            bus.feedback(joint, state=0)
        except rebot.CanError:
            # the 250 ms watchdog stays set: the motor goes off by itself when this program ends
            emit(wave="failed", why=f"J{joint}: the arm program could not confirm that the motor is off. "
                                    "Cut the motor power at the arm.")
            raise
        bus.watchdog(joint, original_watchdog)
    emit(wave=ended, why=why)


def serve(bus, inbox: Inbox) -> None:
    scales, due = None, 0.0
    while True:
        if time.monotonic() >= due:
            due = time.monotonic() + REPORT_S
            try:
                scales = scales or {joint: rebot.positions(bus, joint)[0] for joint in rebot.JOINTS}
                report(bus, scales)
            except rebot.CanError as error:
                emit(problem=f"The motors of the arm do not answer ({error}). Is the power of the arm on?")
        for command in inbox.read(max(0.0, due - time.monotonic())):
            if command["do"] != "wave":
                continue
            if scales is None:
                emit(wave="refused", why="the motors of the arm do not answer")
            else:
                wave(bus, inbox, scales, command)


def interrupted(signum, frame):
    raise KeyboardInterrupt


def main() -> int:
    for sig in (signal.SIGHUP, signal.SIGTERM):
        signal.signal(sig, interrupted)           # the `finally` of a running wave must switch the motor off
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
        return 0


if __name__ == "__main__":
    sys.exit(main())

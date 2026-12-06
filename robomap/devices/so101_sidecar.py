#!/usr/bin/env python3
"""Arm side of the station for the Seeed Studio SO-101 arm (the SO-ARM101 follower of LeRobot).

The arm hangs on the USB cable of the Mac: its bus servo board is a serial port, such as /dev/cu.usbmodem5B790811081.
The station (robomap/station/so101.py) starts this program on the Mac:

    python3 -u -m robomap.devices.so101_sidecar --port /dev/cu.usbmodem5B790811081

The wave is a motion that a person recorded by hand on this arm (python3 -m robomap.station.so101 so101-wave).

One JSON object per line in each direction, as for the reBot arm (robomap/devices/arm_sidecar.py):
  in    {"do": "ping"}                  the hub is alive; the hub sends this 2 times per second
        {"do": "learn", "hz": 50, "frames": [[J1, ..., J6 in degrees], ...]}   the wave; the hub sends it first
        {"do": "wave", "times": 2}      play the wave
        {"do": "stop"}
  out   {"joints": [{"joint": 1, "state": "disabled", "angle_deg": 4.1, "motor_c": 31}, ...]}   2 times per second
        {"motion": "started" | "done" | "stopped" | "refused" | "failed", "why": "..."}   of a wave
        {"problem": "..."}              the servos do not answer, or report a fault

The joints: J1 base (shoulder_pan in LeRobot), J2 shoulder (shoulder_lift), J3 elbow (elbow_flex), J4 wrist flex,
J5 wrist roll, J6 gripper. Each joint is a Feetech STS3215 servo with the ID of its joint, on one bus at 1 Mbaud.
The LeRobot calibration wrote a homing offset into each servo, so the servo reports the calibrated position: 2048 is
the middle position of the calibration, and this program calls it 0 degrees. The calibration also wrote the range of
motion of each joint into the angle limit registers of its servo. That range is the range of every motion here.

This program is the last one before the motors, so the safety rules are here and not in the hub:
  - A wave goes from the pose of the arm at the start to the first frame of the recording at RETURN_DEG_S, plays the
    recording, and goes back to the start pose at RETURN_DEG_S. Each frame and the start pose must be inside the
    calibrated range of each joint, or at most SLACK_DEG outside: the rest pose sits on an end stop, and a hand can
    push a joint a little past the end that the calibration saw. Such a target goes to the end of the range. The
    program refuses a wave that goes farther; it does not cut it.
  - In every motion each joint stays below its top speed TOP_DEG_S and its top acceleration TOP_DEG_S2. A motion
    lasts at most MAX_S seconds.
  - The motors are on only during a motion. All six are on, so that gravity cannot fold a joint that does not move.
    Before a motor goes on, its goal is its present position, so it does not jump.
  - Before the motors go on, each servo must count no hidden turn (see turned()). The program clears such a count;
    when the count stays, it refuses the motion.
  - When the hub says stop, when the hub is silent for 2 s, when the link closes, and on SIGINT, SIGHUP or SIGTERM,
    the arm goes back to its start pose at RETURN_DEG_S, then the motors switch off.
  - When a servo reports a fault (angle sensor, temperature, current, overload), when a motor is hotter than HOT_C,
    and when a joint is more than FOLLOW_DEG from its target, all motors switch off at once. A voltage fault must
    last VOLTAGE_S first (see Faults). A raised arm then falls.
  - The servos have no watchdog. When this program dies during a motion (kill -9, a crash of the Mac), the motors
    stay on and hold the last target. Unplug the power of the arm to free them.

Python standard library only.
"""
import argparse
import errno
import fcntl
import math
import os
import select
import signal
import struct
import sys
import termios
import time

from robomap.devices.arm_sidecar import HZ, MAX_S, MAX_TIMES, REPORT_S, SILENCE_S, STEP_S, Failure, Inbox, Refusal, emit, extremes, ramp

JOINTS = (1, 2, 3, 4, 5, 6)   # the servo IDs; J6 is the gripper
TOP_DEG_S = {1: 120.0, 2: 120.0, 3: 120.0, 4: 180.0, 5: 180.0, 6: 180.0}
TOP_DEG_S2 = {1: 600.0, 2: 600.0, 3: 600.0, 4: 1200.0, 5: 1200.0, 6: 1200.0}
FOLLOW_DEG = 20.0             # each joint must stay this near to its target; the servos of LeRobot are soft (P = 16)
JUMP_DEG = 3.0                # no joint may move more than this when the motors go on
SLACK_DEG = 3.0               # a pose this far outside the calibrated range is at an end stop that the calibration
                              # missed by a little: the targets of the pose go to the end of the range
HOT_C = 60                    # a motor this hot ends a motion, and a motion does not start
VOLTAGE = 0x01                # the fault bit of a supply outside Min_Voltage_Limit and Max_Voltage_Limit of the servo
VOLTAGE_S = 0.1               # a voltage fault counts when it lasts this long; a single low reading ends nothing
BAUD = 1_000_000
ANSWER_S = 0.02               # the longest wait for the answers of the servos
IOSSIOSPEED = 0x80085402      # macOS: _IOW('T', 2, speed_t), a baud rate that termios has no constant for
STS3215 = 777                 # the model number of the STS3215 servo
FAULTS = {0x01: "voltage", 0x02: "angle sensor", 0x04: "temperature", 0x08: "current", 0x20: "overload"}
# Instructions and registers of the Feetech protocol of the STS series
SYNC_READ, SYNC_WRITE, BROADCAST = 0x82, 0x83, 0xFE
MODEL, LIMITS, TORQUE, GOAL, PRESENT = 3, 9, 40, 42, 56   # LIMITS: Min_Position_Limit and Max_Position_Limit
PHASE, MODE, LOCK = 18, 33, 55   # Phase bit 4: Present_Position shows the turns; Mode 0 position, 1 velocity;
                                 # Lock 1: a write to the EEPROM part of the table stays in RAM
COUNTS = 4096                 # steps of the encoder in one turn
MODE_S = 0.2                  # the time in velocity mode that clears the turns of a servo

closing = False               # SIGINT, SIGHUP or SIGTERM arrived: end the motion the soft way, then end the program


class BusError(Exception):
    """The servos did not answer, or the answer was damaged."""


def packet(ident: int, instruction: int, params: bytes = b"") -> bytes:
    """One instruction packet: FF FF, ID, length, instruction, parameters, checksum."""
    body = bytes((ident, len(params) + 2, instruction)) + params
    return b"\xff\xff" + body + bytes((~sum(body) & 0xFF,))


def answers(data: bytes) -> dict[int, tuple[int, bytes]]:
    """The status packets in `data`: servo ID -> (fault bits, parameters). Raises BusError for a damaged packet."""
    found, at = {}, data.find(b"\xff\xff")
    while 0 <= at and at + 4 <= len(data):
        end = at + 4 + data[at + 3]
        if end > len(data):
            break
        body = data[at + 2:end - 1]
        if ~sum(body) & 0xFF != data[end - 1]:
            raise BusError(f"a damaged answer of servo {body[0]}")
        found[body[0]] = body[2], bytes(body[3:])
        at = data.find(b"\xff\xff", end)
    return found


def radians_of(count: int) -> float:
    return (count - COUNTS // 2) * 2 * math.pi / COUNTS


def count_of(angle: float) -> int:
    return max(0, min(COUNTS - 1, round(angle * COUNTS / (2 * math.pi)) + COUNTS // 2))


def faults_of(bits: int) -> str:
    return ", ".join(name for bit, name in FAULTS.items() if bits & bit) or f"code {bits:#x}"


class Bus:
    """The servo bus on the serial port of the bus servo board. No other program can open the port meanwhile."""

    def __init__(self, port: str):
        self.fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            fcntl.ioctl(self.fd, termios.TIOCEXCL)
            fcntl.flock(self.fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            mode = termios.tcgetattr(self.fd)
            mode[0] = mode[1] = mode[3] = 0                       # raw bytes: no echo, no line editing
            mode[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
            mode[6][termios.VMIN] = mode[6][termios.VTIME] = 0
            if sys.platform != "darwin":
                mode[4] = mode[5] = termios.B1000000
            termios.tcsetattr(self.fd, termios.TCSANOW, mode)
            if sys.platform == "darwin":
                fcntl.ioctl(self.fd, IOSSIOSPEED, struct.pack("L", BAUD))
            termios.tcflush(self.fd, termios.TCIOFLUSH)
        except OSError:
            os.close(self.fd)
            raise

    def close(self) -> None:
        os.close(self.fd)

    def exchange(self, data: bytes, count: int, size: int) -> dict[int, tuple[int, bytes]]:
        """Send one packet, then take the answers of `count` servos with `size` parameter bytes each."""
        termios.tcflush(self.fd, termios.TCIFLUSH)
        os.write(self.fd, data)
        want, heard, deadline = count * (6 + size), b"", time.monotonic() + ANSWER_S
        while len(heard) < want:
            left = deadline - time.monotonic()
            if left <= 0 or not select.select([self.fd], [], [], left)[0]:
                break
            heard += os.read(self.fd, 1024)
        return answers(heard)

    def read(self, address: int, size: int) -> dict[int, tuple[int, bytes]]:
        """`size` bytes from `address` of each servo: joint -> (fault bits, bytes). Raises BusError."""
        found = self.exchange(packet(BROADCAST, SYNC_READ, bytes((address, size, *JOINTS))), len(JOINTS), size)
        silent = [f"J{joint}" for joint in JOINTS if len(found.get(joint, (0, b""))[1]) != size]
        if silent:
            raise BusError(f"no answer of {', '.join(silent)}")
        return found

    def write(self, address: int, values: dict[int, bytes]) -> None:
        """Write the bytes of each joint to `address` of its servo, in one packet. The servos do not answer."""
        size = len(next(iter(values.values())))
        params = bytes((address, size)) + b"".join(bytes((joint,)) + data for joint, data in values.items())
        self.exchange(packet(BROADCAST, SYNC_WRITE, params), 0, 0)


def calibrated(bus: Bus) -> dict[int, tuple[float, float]]:
    """The range (radians) of each joint, from the angle limits that the calibration wrote. Raises BusError."""
    for joint, (_, data) in bus.read(MODEL, 2).items():
        if int.from_bytes(data, "little") != STS3215:
            raise BusError(f"J{joint} is not an STS3215 servo (model {int.from_bytes(data, 'little')})")
    ranges = {}
    for joint, (_, data) in bus.read(LIMITS, 4).items():
        low, high = struct.unpack("<HH", data)
        ranges[joint] = radians_of(low), radians_of(high)
    return ranges


def sensed(bus: Bus) -> dict[int, tuple[float, int, int]]:
    """Per joint: (angle in radians, motor temperature in °C, fault bits). Raises BusError."""
    # Present_Position (2 bytes), Present_Speed (2), Present_Load (2), Present_Voltage (1), Present_Temperature (1)
    return {joint: (radians_of(data[0] | data[1] << 8), data[7], bits) for joint, (bits, data) in bus.read(PRESENT, 8).items()}


def signed(value: int) -> int:
    """A position with the turns of its servo: bit 15 is the sign, the other bits the size."""
    return -(value & 0x7FFF) if value & 0x8000 else value


def unlocked(bus: Bus, writes) -> None:
    """Make the writes (address, joint -> bytes) with Lock 1, so that nothing goes to the EEPROM, then put Lock back."""
    lock = {joint: data for joint, (_, data) in bus.read(LOCK, 1).items()}
    bus.write(LOCK, dict.fromkeys(JOINTS, b"\x01"))
    try:
        for address, values in writes:
            bus.write(address, values)
    finally:
        bus.write(LOCK, lock)


def turned(bus: Bus) -> list[int]:
    """The joints whose servo counts a whole turn that Present_Position hides. The position controller of the STS3215
    uses the count, so such a servo drives a turn away from a goal at its present position. A servo counts a turn when
    its joint goes across 0 and 4095, the end of the turn of Present_Position, while the motors are off. Bit 4 of
    Phase makes Present_Position show the count. Motors off. Raises BusError."""
    shown = {joint: data[0] | data[1] << 8 for joint, (_, data) in bus.read(PRESENT, 2).items()}
    phase = {joint: data[0] for joint, (_, data) in bus.read(PHASE, 1).items()}
    unlocked(bus, [(PHASE, {joint: bytes((bits | 0x10,)) for joint, bits in phase.items()})])
    try:
        time.sleep(STEP_S)
        counted = {joint: signed(data[0] | data[1] << 8) for joint, (_, data) in bus.read(PRESENT, 2).items()}
    finally:
        unlocked(bus, [(PHASE, {joint: bytes((bits,)) for joint, bits in phase.items()})])
    return [joint for joint in JOINTS if round((counted[joint] - shown[joint]) / COUNTS)]


def unturn(bus: Bus, joints: list[int]) -> None:
    """Clear the count of turns of the servos of `joints`: a time in velocity mode does it. Motors off."""
    unlocked(bus, [(MODE, dict.fromkeys(joints, b"\x01"))])
    try:
        time.sleep(MODE_S)
    finally:
        unlocked(bus, [(MODE, dict.fromkeys(joints, b"\x00"))])


class Faults:
    """Turns the fault bits and temperatures of sensed() into troubles for people. Each fault counts at once, except a
    voltage fault: it counts when the servo reports it for VOLTAGE_S. On a supply of 4.9 V the servos at the end of
    the bus (J5, J6) read single samples of 3.7 to 4.2 V, below their Min_Voltage_Limit of 4.0 V, also with every motor
    off; one such reading ended waves. The servos keep their motors on through a voltage fault (Unloading_Condition)."""

    def __init__(self):
        self.low: dict[int, float] = {}           # joint -> the time its voltage fault began

    def __call__(self, seen: dict) -> str:
        """The troubles in `seen`. Empty when there is none."""
        now = time.monotonic()
        for joint, (_, _, bits) in seen.items():
            if bits & VOLTAGE:
                self.low.setdefault(joint, now)
            else:
                self.low.pop(joint, None)
        counted = {joint: bits if now - self.low.get(joint, now) >= VOLTAGE_S else bits & ~VOLTAGE
                   for joint, (_, _, bits) in seen.items()}
        return "; ".join([f"J{joint} reports a fault: {faults_of(bits)}" for joint, bits in counted.items() if bits] +
                         [f"J{joint} is at {heat} °C" for joint, (_, heat, _) in seen.items() if heat >= HOT_C])


def report(seen: dict, on: bool, trouble: str = "") -> None:
    emit(joints=[{"joint": joint, "state": "enabled" if on else "disabled", "angle_deg": round(math.degrees(angle), 1),
                  "motor_c": heat} for joint, (angle, heat, _) in seen.items()],
         **({"problem": f"The arm cannot move: {trouble}."} if trouble else {}))


def limited(plan: list) -> None:
    """Refuses targets (radians, one row of J1 to J6 per step) that turn a joint faster than TOP_DEG_S, or that speed
    it up or slow it down more than TOP_DEG_S2."""
    for k, joint in enumerate(JOINTS):
        speed, push = extremes([row[k] for row in plan])
        if speed > math.radians(TOP_DEG_S[joint]) + 1e-9:
            raise Refusal(f"the wave turns J{joint} at {math.degrees(speed):.0f} degrees per second; "
                          f"the arm program allows {TOP_DEG_S[joint]:g}")
        if push > math.radians(TOP_DEG_S2[joint]) + 1e-9:
            raise Refusal(f"the wave speeds up J{joint} at {math.degrees(push):.0f} degrees per second squared; "
                          f"the arm program allows {TOP_DEG_S2[joint]:g}")


def wrapped(frames: list) -> int | None:
    """The first joint whose angle (degrees, J1 to J6 per frame) jumps between two frames: it turned across 180
    degrees, the end of the turn of its servo. The servo cannot follow such a turn."""
    for i, joint in enumerate(JOINTS):
        if any(abs(b[i] - a[i]) > 90 for a, b in zip(frames, frames[1:])):
            return joint
    return None


def planned(angles: dict, motion: dict | None, times, ranges: dict) -> tuple[list, list]:
    """The joints that move (J1 to J6) and their targets (radians), one row per step, for a wave from `angles`
    (joint -> radians) inside `ranges` (joint -> (low, high) in radians). Raises Refusal."""
    if motion is None:
        raise Refusal("the hub did not send the wave")
    if not isinstance(times, int) or not 1 <= times <= MAX_TIMES:
        raise Refusal(f"the arm program plays the wave 1 to {MAX_TIMES} times")
    frames = motion.get("frames")
    if motion.get("hz") != HZ or not isinstance(frames, list) or len(frames) < 2 or not all(
            isinstance(row, list) and len(row) == len(JOINTS) and
            all(isinstance(v, (int, float)) and math.isfinite(v) for v in row) for row in frames):
        raise Refusal(f"the wave of the hub is not {len(JOINTS)} joint angles {HZ} times per second")

    def inside(angle: float, joint: int) -> float:
        low, high = ranges[joint]
        return min(high, max(low, angle))

    for i, joint in enumerate(JOINTS):
        low, high = (math.degrees(end) for end in ranges[joint])
        if not low - SLACK_DEG <= math.degrees(angles[joint]) <= high + SLACK_DEG:
            raise Refusal(f"J{joint} is at {math.degrees(angles[joint]):.0f} degrees, outside its range {low:.0f} to "
                          f"{high:.0f}; move it into the range by hand")
        outside = [row[i] for row in frames if not low - SLACK_DEG <= row[i] <= high + SLACK_DEG]
        if outside:
            raise Refusal(f"the wave takes J{joint} to {outside[0]:.0f} degrees, outside its range {low:.0f} to {high:.0f}")
    crossing = wrapped(frames)
    if crossing:
        raise Refusal(f"the wave turns J{crossing} across the end of its turn at 180 degrees, where its angle jumps "
                      "to the other end")
    rows = [[inside(math.radians(value), joint) for joint, value in zip(JOINTS, row)] for row in frames]
    start = [inside(angles[joint], joint) for joint in JOINTS]     # the last target of the plan: play() needs it
    plan, at = [], start
    for _ in range(times):
        plan += ramp(at, rows[0])[:-1] + rows             # the way to the first frame ends on the first frame
        at = rows[-1]
    plan += ramp(at, start)
    if len(plan) / HZ > MAX_S:
        raise Refusal(f"the wave lasts more than {MAX_S:g} s")
    limited(plan)
    return list(JOINTS), plan


def counts(angles) -> dict[int, bytes]:
    return {joint: count_of(angle).to_bytes(2, "little") for joint, angle in zip(JOINTS, angles)}


def checked(bus: Bus, ranges: dict, plan_for, faults: Faults) -> tuple[list, dict]:
    """The plan that plan_for(angles) gives for the angles of the arm now, after every check that needs no motor on.
    Returns (plan, angles). Raises Refusal."""
    on = [f"J{joint}" for joint, (_, data) in bus.read(TORQUE, 1).items() if data[0]]
    if on:
        raise Refusal(f"the motors of {', '.join(on)} are on: another program drives the arm")
    before = sensed(bus)
    trouble = faults(before)
    if trouble:
        raise Refusal(trouble)
    turns = turned(bus)
    if turns:
        unturn(bus, turns)
        turns = turned(bus)
    if turns:
        raise Refusal(f"the servos of {', '.join(f'J{joint}' for joint in turns)} count a turn that the arm program "
                      "cannot clear; switch the power of the arm off and on")
    modes = [f"J{joint}" for joint, (_, data) in bus.read(MODE, 1).items() if data[0]]
    if modes:
        raise Refusal(f"the servos of {', '.join(modes)} are not in position mode")
    angles = {joint: angle for joint, (angle, _, _) in before.items()}
    _, plan = plan_for(angles)
    time.sleep(.05)
    for joint, (angle, _, _) in sensed(bus).items():
        if abs(angle - angles[joint]) > math.radians(1):
            raise Refusal(f"J{joint} moves now")
    return plan, angles


def play(bus: Bus, inbox: Inbox, ranges: dict, plan_for, faults: Faults) -> None:
    """Play the motion that plan_for(angles) gives."""
    try:
        plan, angles = checked(bus, ranges, plan_for, faults)
    except Refusal as refusal:
        emit(motion="refused", why=str(refusal))
        return
    start = plan[-1]                              # the start pose, inside the calibrated ranges
    on = False

    def go(targets: list) -> dict:
        """Send one target to each motor. Returns sensed()."""
        bus.write(GOAL, counts(targets))
        seen = sensed(bus)
        trouble = faults(seen)
        if trouble:
            raise Failure(trouble)
        for joint, target in zip(JOINTS, targets):
            if abs(seen[joint][0] - target) > math.radians(FOLLOW_DEG):
                raise Failure(f"J{joint} does not follow its target")
        return seen

    ended, why, closed = "done", "", False
    try:
        bus.write(GOAL, counts(start))            # the goal of each motor is where it stands: no jump
        bus.write(TORQUE, dict.fromkeys(JOINTS, b"\x01"))
        on = True
        time.sleep(STEP_S)
        for joint, (angle, _, _) in sensed(bus).items():  # a joint a little outside its range goes to its end
            if abs(angle - angles[joint]) > abs(start[joint - 1] - angles[joint]) + math.radians(JUMP_DEG):
                raise Failure(f"J{joint} moved when its motor went on")
        emit(motion="started")
        step, returning = 0, False
        while step < len(plan):
            tick = time.monotonic()
            target = plan[step]
            seen = go(target)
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
            if step % round(REPORT_S * HZ) == 0:
                report(seen, on=True)
            time.sleep(max(0.0, STEP_S - (time.monotonic() - tick)))
        settled = time.monotonic() + .5           # stand still before the motors go off
        while time.monotonic() < settled and max(abs(go(start)[joint][0] - angle)
                                                 for joint, angle in zip(JOINTS, start)) > math.radians(1):
            time.sleep(STEP_S)
    except (Failure, BusError) as error:
        ended, why = "failed", str(error)
    finally:
        if on:
            off = dict.fromkeys(JOINTS, b"\x00")
            for _ in range(3):                    # a damaged packet must not leave a motor on
                try:
                    bus.write(TORQUE, off)
                    if not any(data[0] for _, data in bus.read(TORQUE, 1).values()):
                        break
                except BusError:
                    pass
            else:
                emit(motion="failed", why="the arm program could not confirm that the motors are off. Unplug the power "
                                          "of the arm.")
                raise BusError("the motors did not confirm off")
    emit(motion=ended, why=why)
    if closed:
        raise EOFError


def serve(bus: Bus, inbox: Inbox) -> None:
    ranges, due, motion, faults = None, 0.0, None, Faults()
    while not closing:
        if time.monotonic() >= due:
            due = time.monotonic() + REPORT_S
            try:
                if ranges is None:
                    ranges = calibrated(bus)
                seen = sensed(bus)
                report(seen, on=False, trouble=faults(seen))
            except BusError as error:
                emit(problem=f"The servos of the arm do not answer ({error}). Is the power of the arm on?")
        for command in inbox.read(max(0.0, due - time.monotonic())):
            if command["do"] == "learn":
                motion = command
            elif command["do"] == "wave" and ranges is None:
                emit(motion="refused", why="the servos of the arm do not answer")
            elif command["do"] == "wave":
                play(bus, inbox, ranges, lambda angles: planned(angles, motion, command.get("times"), ranges), faults)


def interrupted(signum, frame):
    global closing
    closing = True                                # a running wave takes the arm back to its start pose first


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description="The arm program of the SO-101 arm: the station starts it.")
    parser.add_argument("--port", required=True, help="the serial port of the arm, such as /dev/cu.usbmodem5B790811081")
    args = parser.parse_args(argv)
    for sig in (signal.SIGINT, signal.SIGHUP, signal.SIGTERM):   # Ctrl-C of the station reaches this program too
        signal.signal(sig, interrupted)
    os.set_blocking(1, False)
    inbox = Inbox()
    try:
        bus = Bus(args.port)
    except OSError as error:
        if error.errno in (errno.EBUSY, errno.EWOULDBLOCK):     # TIOCEXCL or the lock of another program
            emit(problem=f"Another program uses {args.port} now (LeRobot, the record tool or a second station).")
        else:
            emit(problem=f"The station cannot open {args.port}: {error.strerror}. Is the USB cable of the arm in?")
        return 1
    try:
        serve(bus, inbox)
    except (BusError, OSError) as error:
        emit(problem=f"The arm program stopped: {error}")
        return 1
    except EOFError:
        pass
    finally:
        bus.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())

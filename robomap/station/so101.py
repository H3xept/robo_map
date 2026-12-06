"""The Seeed Studio SO-101 arm (the SO-ARM101 follower of LeRobot) on the USB cable of this Mac. It stands in one
place and can wave.

The wave is a motion that a person recorded by hand on this arm. The station starts robomap/devices/so101_sidecar.py
on this Mac with the serial port of the arm, and sends it the wave once. That program moves the servos and reports
the joints, with the protocol of the reBot arm (arm.py); it ends a motion by itself when it does not hear the station
for 2 s. A simulated SO-101 runs robomap/station/simulated/so101.py instead, with the same commands and reports.

Record the wave. Stop the station first: it holds the serial port of the arm.

    python3 -m robomap.station.so101 so101-wave --seconds 10

The tool only reads the servos: every motor stays off. It counts down aloud. Move the arm by hand from its rest pose,
wave, and bring it back to the rest pose before the take ends. The tool cuts the still time at the start and at the
end, prints the size of the motion, checks the take with the rules of the arm program, and asks whether the take
becomes the motion of the station. Each take also goes to data/motions/<name>-<time>.json.
"""
import argparse
import math
import sys
import time
from datetime import datetime

from robomap.devices import so101_sidecar as sidecar
from robomap.station import arm, motion, settings

SIMULATOR = [sys.executable, "-u", "-m", "robomap.station.simulated.so101"]
SOURCE = "the SO-101 arm, moved by hand"


class So101(arm.Linked):
    can = ["wave"]
    joint_names = {1: "base", 2: "shoulder", 3: "elbow", 4: "wrist flex", 5: "wrist roll", 6: "gripper"}
    far = "the arm program of the SO-101"

    def __init__(self, config: settings.So101):
        try:
            recorded = motion.load(config.wave, sidecar.JOINTS, f"python3 -m robomap.station.so101 {config.wave}")
        except ValueError as error:
            raise settings.SettingsError(f"[so101] wave = {config.wave!r}: {error}") from None
        super().__init__(config.name, config.simulated, {"hz": recorded["hz"], "frames": recorded["frames"]})
        self.port = config.port

    def program(self) -> tuple[list[str], str]:
        if self.simulated:
            return SIMULATOR, "The simulated SO-101 says"
        return ([sys.executable, "-u", "-m", "robomap.devices.so101_sidecar", "--port", self.port],
                "The arm program of the SO-101 says")


def record(port: str, seconds: float) -> tuple[list, dict]:
    """The angles (degrees) of J1 to J6, HZ times per second, during `seconds` after a count-down, and the calibrated
    range (radians) of each joint."""
    try:
        bus = sidecar.Bus(port)
    except OSError as error:
        sys.exit(f"The tool cannot open {port}: {error.strerror}. Stop the station first, and check the USB cable.")
    try:
        try:
            if any(data[0] for _, data in bus.read(sidecar.TORQUE, 1).values()):
                sys.exit("A motor of the arm is on, so nobody can move the arm by hand. Switch the power of the arm off "
                         "and on.")
            ranges = sidecar.calibrated(bus)
            for word in ("3", "2", "1"):
                motion.speak(word)
                time.sleep(1)
            motion.speak("go")
            rows, began = [], time.monotonic()
            try:
                while (elapsed := time.monotonic() - began) < seconds:
                    seen = sidecar.sensed(bus)
                    rows.append([math.degrees(seen[joint][0]) for joint in sidecar.JOINTS])
                    angles = "  ".join(f"J{joint} {angle:+6.1f}" for joint, angle in zip(sidecar.JOINTS, rows[-1]))
                    print(f"\r{elapsed:5.1f} s  {angles}  (Ctrl-C ends the take)", end="", flush=True)
                    time.sleep(max(0.0, began + len(rows) * sidecar.STEP_S - time.monotonic()))
            except KeyboardInterrupt:
                pass
        except sidecar.BusError as error:
            sys.exit(f"\nThe servos do not answer ({error}). Is the power of the arm on?")
        print()
        motion.speak("done")
        return rows, ranges
    finally:
        bus.close()


def slowed(rows: list) -> tuple[list, float]:
    """The take (degrees of J1 to J6, HZ rows per second) played evenly slower, so that no joint turns faster than
    TOP_DEG_S or speeds up more than TOP_DEG_S2 of the arm program, and the factor of the slowdown (1 = unchanged)."""
    factor = 1.0
    for k, joint in enumerate(sidecar.JOINTS):
        speed, push = sidecar.extremes([math.radians(row[k]) for row in rows])
        factor = max(factor, math.degrees(speed) / sidecar.TOP_DEG_S[joint],
                     math.sqrt(math.degrees(push) / sidecar.TOP_DEG_S2[joint]))
    if factor == 1.0:
        return rows, factor
    factor *= 1.1                                 # a margin: the resampled take has peaks of its own
    slow = []
    for n in range(round((len(rows) - 1) * factor) + 1):
        at = min(n / factor, len(rows) - 1)       # the last step ends on the last row, not past it
        i = min(int(at), len(rows) - 2)
        slow.append([a + (b - a) * (at - i) for a, b in zip(rows[i], rows[i + 1])])
    return slow, factor


def main(argv=None) -> None:
    parser = argparse.ArgumentParser(description="Record a motion of the SO-101 arm, moved by hand.")
    parser.add_argument("name", help="name of the motion, for example so101-wave")
    parser.add_argument("--seconds", type=float, default=10.0, help="length of the take (default 10)")
    parser.add_argument("--port", help="the serial port of the arm (default: port of [so101] in station.toml)")
    args = parser.parse_args(argv)
    if not settings.NAME.match(args.name):
        parser.error("the name must be 1 to 40 letters, digits, - or _")
    port = args.port
    if not port:
        configured = settings.load(None).so101
        if not configured:
            parser.error("give --port, or add [so101] with its port to station.toml")
        port = configured.port
    rows, ranges = record(port, args.seconds)
    try:
        rows = motion.trimmed(rows)
    except ValueError as error:
        sys.exit(f"The take has no motion: {error}.")
    crossing = sidecar.wrapped(rows)
    if crossing:
        sys.exit(f"J{crossing} turned across 180 degrees, the end of the turn of its servo, and the arm cannot play "
                 "that back. Record the take again without that turn.")
    rows, factor = slowed(rows)
    if factor > 1:
        print(f"The take is too fast for the arm program: the arm plays it {factor:.2f} times slower.")
    print(motion.summary(rows, joints=sidecar.JOINTS))
    take = motion.TAKES / f"{args.name}-{datetime.now():%Y%m%d-%H%M%S}.json"
    take.parent.mkdir(parents=True, exist_ok=True)
    take.write_text(motion.text(args.name, rows, joints=sidecar.JOINTS, source=SOURCE))
    print(f"The take is in {take}.")
    start = {joint: math.radians(angle) for joint, angle in zip(sidecar.JOINTS, rows[0])}
    try:
        sidecar.planned(start, {"hz": motion.HZ, "frames": rows}, 1, ranges)
    except sidecar.Refusal as refusal:
        sys.exit(f"The arm program would refuse this take: {refusal}. Record it again.")
    target = motion.MOTIONS / f"{args.name}.json"
    if input(f"Make this take the motion {target.relative_to(settings.ROOT)}? [y/N] ").strip().lower() == "y":
        target.parent.mkdir(exist_ok=True)
        target.write_text(take.read_text())
        print(f"Saved {target}.")


if __name__ == "__main__":
    main()

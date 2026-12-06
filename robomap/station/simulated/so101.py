"""A simulated SO-101 arm: the arm program (robomap/devices/so101_sidecar.py) without the servos.

When the SO-101 is simulated, the station runs `python3 -u -m robomap.station.simulated.so101` on this computer in
place of the arm program. It reads the same commands on standard input and writes the same reports on standard
output. It plans each wave with the code of the arm program and the calibrated ranges of the SO-101 of the station
(RANGES_DEG), so it refuses what that arm refuses. Then the simulated arm of simulated/arm.py plays the plan in real
time: all six joints are "enabled" and follow their targets exactly. A stop and a silent hub take the arm back to its
start pose at RETURN_DEG_S, as on the real arm.

The arm starts in REST_DEG. The program ends when the link closes.
"""
import argparse
import math
import os
import sys
import time

from robomap.devices import so101_sidecar as sidecar
from robomap.station.simulated.arm import Arm

# J1 to J6 in degrees: the folded rest pose and the calibrated ranges, as the SO-101 of the station reports them
REST_DEG = {1: -1.8, 2: -102.2, 3: 85.6, 4: 72.4, 5: -75.2, 6: -0.8}
RANGES_DEG = {1: (-104.1, 126.9), 2: (-104.4, 107.7), 3: (-106.8, 88.1), 4: (-103.0, 76.0), 5: (-180.0, 179.9),
              6: (-5.0, 136.6)}
RANGES = {joint: (math.radians(low), math.radians(high)) for joint, (low, high) in RANGES_DEG.items()}


def serve(arm: Arm, inbox: sidecar.Inbox) -> None:
    due, motion = 0.0, None
    while True:
        if time.monotonic() >= due:
            due = time.monotonic() + sidecar.REPORT_S
            arm.report()
        for command in inbox.read(max(0.0, due - time.monotonic())):
            if command["do"] == "learn":
                motion = command
            elif command["do"] == "wave":
                arm.play(inbox, lambda angles: sidecar.planned(angles, motion, command.get("times"), RANGES))


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description="A simulated SO-101 arm: the commands and reports of its arm program.")
    parser.add_argument("--speed", type=float, default=1.0, help="play the motions this many times faster (for the tests)")
    args = parser.parse_args(argv)
    os.set_blocking(1, False)
    try:
        serve(Arm(args.speed, REST_DEG), sidecar.Inbox())
    except (EOFError, BrokenPipeError, KeyboardInterrupt):
        pass
    return 0


if __name__ == "__main__":
    sys.exit(main())

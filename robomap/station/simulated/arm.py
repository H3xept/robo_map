"""A simulated reBot arm: the arm program (robomap/devices/arm_sidecar.py) without the motors.

When the arm is simulated, the station runs `python3 -u -m robomap.station.simulated.arm` on this computer in place
of the arm program over ssh. It reads the same commands on standard input and writes the same reports on standard
output. It plans each wave and each drawing with the code of the arm program, so it refuses what the real arm
refuses. Then it plays the plan in real time, HZ targets per second: the joints that move are "enabled" and follow
their targets exactly, the others stay "disabled". A stop and a silent hub take the arm back to its start pose at
RETURN_DEG_S, as on the real arm. A command that comes during a motion is lost, as on the real arm.

The arm starts in REST_DEG. The program ends when the link closes. SIGTERM ends it at once: it has no motors to bring
back first.
"""
import argparse
import math
import os
import sys
import time

from robomap.devices import arm_sidecar as sidecar

# J1 to J7 in degrees: the folded rest pose, as the real arm reports it. The recorded wave and the graphs of the
# board plan from it.
REST_DEG = {1: 0.0, 2: 0.0, 3: 0.0, 4: 0.0, 5: -6.0, 6: 0.0, 7: 0.0}
MOTOR_C = 30
REPORT_STEPS = round(sidecar.REPORT_S * sidecar.HZ)     # the joints during a motion, each this many targets


class Arm:
    """The joints of a simulated arm, in `rest` (joint -> degrees) at the start. simulated/so101.py uses it too."""

    def __init__(self, speed: float, rest: dict = REST_DEG):
        self.angles = {joint: math.radians(degrees) for joint, degrees in rest.items()}
        self.on = []                              # the joints whose motors are on
        self.step_s = sidecar.STEP_S / speed

    def report(self) -> None:
        sidecar.emit(joints=[{"joint": joint, "state": "enabled" if joint in self.on else "disabled",
                              "angle_deg": round(math.degrees(angle), 1), "motor_c": MOTOR_C}
                             for joint, angle in self.angles.items()])

    def play(self, inbox: sidecar.Inbox, plan_for) -> None:
        """Play the motion that plan_for(angles) gives, with the checks of sidecar.play() that need no motor."""
        try:
            moving, plan = plan_for(dict(self.angles))
        except sidecar.Refusal as refusal:
            sidecar.emit(motion="refused", why=str(refusal))
            return
        start = [self.angles[joint] for joint in moving]
        self.on = moving
        sidecar.emit(motion="started")
        ended, why, closed = "done", "", False
        step, returning = 0, False
        while step < len(plan):
            tick = time.monotonic()
            target = plan[step]
            self.angles.update(zip(moving, target))
            step += 1
            if not returning:
                back = None
                try:
                    if any(order.get("do") == "stop" for order in inbox.read(0)):
                        back = "stopped", ""
                except EOFError:
                    back, closed = ("failed", "the link to the hub closed"), True
                if back is None and tick - inbox.heard > sidecar.SILENCE_S:
                    back = "failed", f"the hub was silent for {sidecar.SILENCE_S:g} s"
                if back:                          # the soft way: back to the start pose
                    (ended, why), returning = back, True
                    plan, step = sidecar.ramp(target, start), 0
            if step % REPORT_STEPS == 0:
                self.report()
            time.sleep(max(0.0, self.step_s - (time.monotonic() - tick)))
        self.on = []
        sidecar.emit(motion=ended, why=why)
        if closed:
            raise EOFError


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
                arm.play(inbox, lambda angles: sidecar.planned(angles, motion, command.get("times")))
            elif command["do"] == "draw":
                arm.play(inbox, lambda angles: sidecar.traced(angles, command))


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description="A simulated reBot arm: the commands and reports of the arm program.")
    parser.add_argument("--speed", type=float, default=1.0, help="play the motions this many times faster (for the tests)")
    args = parser.parse_args(argv)
    os.set_blocking(1, False)
    try:
        serve(Arm(args.speed), sidecar.Inbox())
    except (EOFError, BrokenPipeError, KeyboardInterrupt):
        pass
    return 0


if __name__ == "__main__":
    sys.exit(main())

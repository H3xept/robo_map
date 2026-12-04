"""Run a released Gorino M3 walk policy in MuJoCo.

Viewer (macOS needs mjpython):  uv run mjpython run.py [--policy bipedal_walk]
Headless check:                 uv run python run.py --headless --duration 10
"""

import argparse
import dataclasses
import time

import mujoco
import numpy as np

from assets import ensure_assets
from m3 import POLICY_DT, Servo, WalkPolicy, World

POLICIES = ("bipedal_walk", "quadrupedal_walk")
# Teleoperation step per key press and the command bounds.
STEP = np.array([0.05, 0.05, 0.2])
LIMIT = np.array([0.5, 0.3, 1.5])
# GLFW key codes. MuJoCo's viewer binds every letter and digit, so teleop uses
# keys it leaves free: arrows, Home/End (Fn+arrows on a Mac), Page Down, Enter.
KEYS = {
    265: (0, +1), 264: (0, -1),  # Up / Down: forward speed
    268: (1, +1), 269: (1, -1),  # Home / End: lateral speed (left / right)
    263: (2, +1), 262: (2, -1),  # Left / Right: yaw rate
}
KEY_STOP, KEY_RESET = 267, 257  # Page Down, Enter


class Session:
    """Hold the robot on its stand for a moment, then hand it to the policy."""

    def __init__(self, world: World, policy: WalkPolicy, hold_s: float):
        self.world, self.policy, self.hold_s = world, policy, hold_s

    def reset(self) -> None:
        self.world.reset()

    def tick(self, command: np.ndarray) -> None:
        world = self.world
        if world.held:
            if world.data.time + 1e-9 < self.hold_s:
                world.step()
                return
            world.release()
            self.policy.reset()
        world.command(self.policy(*world.observe(), command))
        world.step()


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--policy", choices=POLICIES, default="bipedal_walk")
    parser.add_argument("--forward", type=float, default=0.1, help="initial forward speed [m/s]")
    parser.add_argument("--lateral", type=float, default=0.0, help="initial leftward speed [m/s]")
    parser.add_argument("--yaw", type=float, default=0.0, help="initial yaw rate [rad/s]")
    parser.add_argument("--hold", type=float, default=1.0, help="seconds on the stand before the policy starts")
    parser.add_argument("--headless", action="store_true", help="run without the viewer and print a trace")
    parser.add_argument("--duration", type=float, default=10.0, help="headless run length [s]")
    servo = parser.add_argument_group("servo stand-in (see m3.Servo)")
    for field in dataclasses.fields(Servo):
        servo.add_argument(f"--{field.name.replace('_', '-')}", type=float, default=field.default)
    return parser.parse_args()


def run_headless(session: Session, command: np.ndarray, duration: float) -> None:
    world = session.world
    start = None
    upright = None
    report_every = round(1.0 / POLICY_DT)
    for tick in range(round(duration / POLICY_DT)):
        session.tick(command)
        if not world.held and start is None:
            start = world.base_position[:2].copy(), world.data.time
            upright = world.observe()[1].copy()
        if (tick + 1) % report_every == 0:
            x, y, z = world.base_position
            print(f"t={world.data.time:5.2f}s  base=({x:+.3f}, {y:+.3f}, {z:.3f}) m  heading={np.degrees(world.heading):+6.1f}°")
        if upright is not None and world.observe()[1] @ upright < 0.5:
            print(f"FELL at t={world.data.time:.2f}s (base tilted more than 60° from its start posture)")
            return
    if start is not None:
        moved = world.base_position[:2] - start[0]
        elapsed = world.data.time - start[1]
        print(f"walked {np.linalg.norm(moved):.3f} m in {elapsed:.1f} s "
              f"(mean {np.linalg.norm(moved) / elapsed:.3f} m/s, command {command.tolist()})")


def run_viewer(session: Session, command: np.ndarray) -> None:
    import mujoco.viewer

    world = session.world
    pending_reset = False

    def on_key(key: int) -> None:
        nonlocal pending_reset
        if key in KEYS:
            axis, sign = KEYS[key]
            command[axis] = np.clip(command[axis] + sign * STEP[axis], -LIMIT[axis], LIMIT[axis])
        elif key == KEY_STOP:
            command[:] = 0.0
        elif key == KEY_RESET:
            pending_reset = True
        else:
            return
        print(f"command: forward {command[0]:+.2f} m/s  lateral {command[1]:+.2f} m/s  yaw {command[2]:+.2f} rad/s")

    print("Keys: Up/Down forward, Left/Right yaw, Home/End lateral, Page Down stop, Enter reset")
    with mujoco.viewer.launch_passive(world.model, world.data, key_callback=on_key) as viewer:
        viewer.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
        viewer.cam.trackbodyid = world.model.body("base_link").id
        viewer.cam.distance, viewer.cam.elevation, viewer.cam.azimuth = 1.2, -20.0, 135.0
        deadline = time.perf_counter()
        while viewer.is_running():
            if pending_reset:
                pending_reset = False
                session.reset()
            session.tick(command)
            viewer.sync()
            deadline += POLICY_DT
            delay = deadline - time.perf_counter()
            if delay > 0:
                time.sleep(delay)
            else:
                deadline = time.perf_counter()  # fell behind: do not try to catch up


def main() -> None:
    args = parse_args()
    assets = ensure_assets()
    servo = Servo(**{field.name: getattr(args, field.name) for field in dataclasses.fields(Servo)})
    policy = WalkPolicy(assets / "m3-onnx" / args.policy / "model.onnx")
    world = World(assets / "m3-mjcf" / "mjcf" / "robot.xml", servo, policy)
    session = Session(world, policy, args.hold)
    command = np.array([args.forward, args.lateral, args.yaw])
    if args.headless:
        run_headless(session, command, args.duration)
    else:
        run_viewer(session, command)


if __name__ == "__main__":
    main()

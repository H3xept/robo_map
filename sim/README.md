# Gorino M3 in MuJoCo

A local MuJoCo world with the Gorino M3 robot and its released walk policies.
The robot model and the policies come from the
[M3 Robot Models v0.1.0](https://github.com/mimicverse/onboard/releases/tag/m3-linux-v0.1.0)
release. The first run downloads them into `sim/assets/` and checks their SHA-256.

## Run

Install [uv](https://docs.astral.sh/uv/). On macOS the MuJoCo viewer needs `mjpython`, which ships with the `mujoco` package. `mjpython` cannot load the Python 3.12 that uv downloads, so install a framework build first (`brew install python@3.12`). `pyproject.toml` tells uv to prefer it.

```sh
cd sim
uv run mjpython run.py                                # bipedal walk at 0.1 m/s
uv run mjpython run.py --policy quadrupedal_walk --forward 0.2
uv run python run.py --headless --duration 10         # no window: prints the base position each second
```

The robot stands on a weld for 1 s (`--hold`). Then the policy takes over.

| Key | Effect |
|---|---|
| Up / Down | forward speed ±0.05 m/s |
| Left / Right | yaw rate ±0.2 rad/s |
| Home / End (Fn+Left / Fn+Right on a Mac) | lateral speed ±0.05 m/s |
| Page Down (Fn+Down) | stop: all commands zero |
| Enter | put the robot back on its stand |

The MuJoCo viewer binds every letter and digit, so teleoperation uses these keys only.

## How the world follows Onboard

`m3.py` copies the Onboard MuJoCo plant (`simulation/mujoco/` in
[onboard-robot-control](https://github.com/mimicverse/onboard-robot-control)):

- 5 ms physics steps with the implicit-fast integrator, one policy step every 20 ms.
- A floor plane. The robot touches the floor only, with no self-collision.
- Fixed head joints. The 23 body joints carry the policy.
- A weld holds the base until the policy starts.

The policy input follows `docs/walk-model.md` in the same repository. Each 78-value observation holds the body angular velocity, the projected gravity, the joint positions relative to HOME, the joint velocities, the previous raw actions and the command (forward m/s, left m/s, yaw rad/s). The joint target is `raw * action_scale + action_offset`. `WalkPolicy` reads the joint orders, HOME and scales from the ONNX metadata.

## Differences from the Onboard simulation

- **Servos.** Onboard simulates each servo with an identified model: the `actuator-model` package (1.3.0 at the release tag) and the scene file `actuator/parameters.json`. Neither is published. The ONNX metadata lists `joint_stiffness` 1 and `joint_damping` 0 for every joint, but both policies fall within 2.2 s with those PD gains. `m3.Servo` replaces the identified model with a PD position actuator: kp 1.2 N·m/rad, kd 0.12 N·m·s/rad, 0.5 N·m torque limit. Override the values with `--kp`, `--kd`, `--max-torque`, `--armature` and `--frictionloss`.
- **Heading drift.** The policies receive a yaw rate, not a heading, so nothing corrects the heading. With the servo stand-in, the bipedal walk at 0.1 m/s stays within 10° of its start heading for 9 s. The quadrupedal walk at 0.2 m/s curves left by about 14° per second. Steer with Left/Right.
- **Transitions.** `bipedal_to_quadrupedal` and `quadrupedal_to_bipedal` are not wired yet. They take a phase, pitch and height command from `transitions/reference.json` instead of a velocity.
- **Control stack.** Onboard runs the policies inside its Rust Robot Control, Skill Runtime and Web Console on Linux x86-64. That stack also needs the unpublished servo files. This playground calls ONNX Runtime directly.

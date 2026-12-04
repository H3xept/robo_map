"""The Gorino M3 world and its velocity walk policies.

The world follows the Onboard MuJoCo plant (mimicverse/onboard-robot-control,
simulation/mujoco): a floor plane, robot-to-floor contacts only, fixed head
joints, a weld that holds the base until the policy starts, 5 ms physics and a
20 ms policy period. The policy contract follows docs/walk-model.md there.
"""

from dataclasses import dataclass
from pathlib import Path

import mujoco
import numpy as np
import onnxruntime as ort

PHYSICS_DT = 0.005
POLICY_DT = 0.02
SUBSTEPS = round(POLICY_DT / PHYSICS_DT)
HEAD_JOINTS = ("head_pitch_joint", "head_yaw_joint", "head_roll_joint")
# The released MJCF names the elbows differently from the policies.
JOINT_ALIASES = {
    "right_elbow_joint": "right_elbow_pitch_joint",
    "left_elbow_joint": "left_elbow_pitch_joint",
}
WALK_COMMAND = "forward_m_per_s,lateral_m_per_s,yaw_rad_per_s"
WALK_OBSERVATION = "base_ang_vel,projected_gravity,joint_pos,joint_vel,actions,command"


@dataclass(frozen=True)
class Servo:
    """Position-servo stand-in for the trained actuator model.

    Onboard simulates the servos with the identified `actuator-model` package
    and the scene's `actuator/parameters.json`. Neither is published, so each
    joint here gets a PD position actuator with a torque limit instead.
    The defaults come from a headless sweep: soft, well-damped servos keep both
    walk policies upright, while kp >= 3 N·m/rad with kd <= 0.1 makes them fall.
    """

    kp: float = 1.2  # N·m/rad
    kd: float = 0.12  # N·m·s/rad
    max_torque: float = 0.5  # N·m
    armature: float = 0.003  # kg·m², reflected rotor inertia
    frictionloss: float = 0.01  # N·m


class WalkPolicy:
    """A velocity walk ONNX policy, configured from its embedded metadata."""

    def __init__(self, path: Path):
        self._session = ort.InferenceSession(str(path), providers=["CPUExecutionProvider"])
        meta = self._session.get_modelmeta().custom_metadata_map
        if meta.get("mg_command_semantics") != WALK_COMMAND:
            raise ValueError(f"{path} is not a velocity walk policy")
        if meta["observation_names"] != WALK_OBSERVATION:
            raise ValueError(f"{path} uses an unsupported observation layout")

        def vector(key: str) -> np.ndarray:
            return np.array([float(value) for value in meta[key].split(",")], dtype=np.float32)

        self.action_joints = meta["joint_names"].split(",")
        self.position_joints = meta["joint_pos_names"].split(",")
        self.velocity_joints = meta["joint_vel_names"].split(",")
        self.home = dict(zip(self.action_joints, vector("default_joint_pos").tolist()))
        self.root_position = vector("default_root_pos")
        self.root_quat = vector("default_root_quat")
        self._position_home = np.array([self.home[name] for name in self.position_joints], dtype=np.float32)
        self._scale = vector("action_scale")
        self._offset = vector("action_offset")
        self._input = self._session.get_inputs()[0].name
        self._last_action = np.zeros(len(self.action_joints), dtype=np.float32)

    def reset(self) -> None:
        """Start a new activation: the first observation carries zero actions."""
        self._last_action[:] = 0.0

    def __call__(self, angular_velocity, gravity, joint_pos, joint_vel, command) -> np.ndarray:
        """Return absolute joint targets in action order."""
        obs = np.concatenate(
            (angular_velocity, gravity, joint_pos - self._position_home, joint_vel,
             self._last_action, command),
            dtype=np.float32,
        )[None]
        raw = self._session.run(None, {self._input: obs})[0][0]
        self._last_action = raw
        return raw * self._scale + self._offset


class World:
    """One M3 robot on a flat floor, held by its stand until released."""

    def __init__(self, mjcf: Path, servo: Servo, policy: WalkPolicy):
        spec = mujoco.MjSpec.from_file(str(mjcf))
        for old, new in JOINT_ALIASES.items():
            spec.joint(old).name = new
        for name in HEAD_JOINTS:
            spec.delete(spec.joint(name))
        for geom in spec.geoms:
            if geom.contype or geom.conaffinity:
                geom.contype, geom.conaffinity = 2, 1
        self._add_floor(spec)
        spec.option.timestep = PHYSICS_DT
        spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST

        for name in policy.action_joints:
            joint = spec.joint(name)
            joint.armature = servo.armature
            joint.frictionloss = servo.frictionloss
            drive = spec.add_actuator(name=name, target=name, trntype=mujoco.mjtTrn.mjTRN_JOINT)
            drive.set_to_position(kp=servo.kp, kv=servo.kd)
            drive.forcelimited = True
            drive.forcerange = [-servo.max_torque, servo.max_torque]

        base = next(j for j in spec.joints if j.type == mujoco.mjtJoint.mjJNT_FREE)
        stand = spec.add_equality(
            type=mujoco.mjtEq.mjEQ_WELD, objtype=mujoco.mjtObj.mjOBJ_BODY,
            name1=spec.worldbody.name, name2=base.parent.name, active=True,
        )
        stand.data[:3] = 0
        stand.data[3:6] = policy.root_position
        stand.data[6:10] = policy.root_quat

        self.model = model = spec.compile()
        self.data = data = mujoco.MjData(model)
        self._stand = model.bind(stand).id
        self._base = model.jnt_bodyid[model.bind(base).id]
        root = model.jnt_qposadr[model.bind(base).id]
        data.qpos[root:root + 3] = policy.root_position
        data.qpos[root + 3:root + 7] = policy.root_quat
        for name, angle in policy.home.items():
            data.qpos[model.joint(name).qposadr[0]] = angle
            data.ctrl[model.actuator(name).id] = angle
        mujoco.mj_forward(model, data)
        self._initial_qpos = data.qpos.copy()
        self._initial_ctrl = data.ctrl.copy()

        self._actuators = np.array([model.actuator(n).id for n in policy.action_joints])
        self._positions = np.array([model.joint(n).qposadr[0] for n in policy.position_joints])
        self._velocities = np.array([model.joint(n).dofadr[0] for n in policy.velocity_joints])
        self._body_velocity = np.empty(6)
        self._gravity = model.opt.gravity / np.linalg.norm(model.opt.gravity)

    @staticmethod
    def _add_floor(spec: mujoco.MjSpec) -> None:
        spec.add_texture(
            name="grid", type=mujoco.mjtTexture.mjTEXTURE_2D, builtin=mujoco.mjtBuiltin.mjBUILTIN_CHECKER,
            rgb1=[0.22, 0.25, 0.3], rgb2=[0.17, 0.19, 0.23], width=512, height=512,
            mark=mujoco.mjtMark.mjMARK_EDGE, markrgb=[0.4, 0.45, 0.5],
        )
        material = spec.add_material(name="grid", texrepeat=[4, 4], texuniform=True, reflectance=0.1)
        material.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = "grid"
        spec.worldbody.add_geom(
            name="floor", type=mujoco.mjtGeom.mjGEOM_PLANE, size=[0, 0, 0.05],
            material="grid", contype=1, conaffinity=2,
        )
        spec.worldbody.add_light(pos=[0, 0, 2], dir=[0, 0, -1], diffuse=[0.6, 0.6, 0.6])

    @property
    def held(self) -> bool:
        return bool(self.data.eq_active[self._stand])

    def release(self) -> None:
        """Drop the stand weld so the policy carries the robot."""
        self.data.eq_active[self._stand] = False

    def reset(self) -> None:
        """Put the robot back on its stand in the HOME pose."""
        mujoco.mj_resetData(self.model, self.data)
        self.data.qpos[:] = self._initial_qpos
        self.data.ctrl[:] = self._initial_ctrl
        mujoco.mj_forward(self.model, self.data)

    def observe(self):
        """Return body angular velocity, projected gravity and joint state in policy order."""
        model, data = self.model, self.data
        mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_XBODY, self._base, self._body_velocity, 1)
        rotation = data.xmat[self._base].reshape(3, 3)
        return (
            self._body_velocity[:3],
            rotation.T @ self._gravity,
            data.qpos[self._positions],
            data.qvel[self._velocities],
        )

    def command(self, targets: np.ndarray) -> None:
        self.data.ctrl[self._actuators] = targets

    def step(self) -> None:
        """Advance one policy period, then refresh derived state for the next observation."""
        mujoco.mj_step(self.model, self.data, nstep=SUBSTEPS)
        mujoco.mj_forward(self.model, self.data)

    @property
    def base_position(self) -> np.ndarray:
        return self.data.xpos[self._base]

    @property
    def heading(self) -> float:
        forward = self.data.xmat[self._base].reshape(3, 3)[:, 0]
        return float(np.arctan2(forward[1], forward[0]))

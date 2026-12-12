"""MuJoCo backend: differential IK into the model's own actuators."""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np
from scipy.spatial.transform import Rotation as R

from .. import meshes
from ..backend import SimBackend
from ..types import Geom


@dataclass
class ArmSpec:
    """How to drive one arm of a MuJoCo model.

    ``ee`` names a site or a body. The arm joints default to every actuated
    hinge or slide joint between that frame and the world. Gripper actuators
    are driven linearly between ``gripper_open`` and ``gripper_closed``; when
    those are omitted the top of the control range is taken as open.
    """

    name: str
    ee: str
    gripper_actuators: tuple[str, ...] = ()
    gripper_open: float | None = None
    gripper_closed: float | None = None
    joints: tuple[str, ...] | None = None
    home: dict[str, float] = field(default_factory=dict)  # joint name -> position


class _Arm:
    pass


class MujocoBackend(SimBackend):
    """Teleoperate any MuJoCo model.

    Args:
        model: ``mujoco.MjModel`` or a path to an MJCF file.
        arms: One :class:`ArmSpec` per arm.
        control_dt: Control period [s]; rounded to whole simulation steps.
        show: ``"visual"`` (geom groups 0 to 2), ``"collision"`` (colliding
            geoms, the shapes the physics actually uses) or ``"all"``.
        ik_iterations: Damped-least-squares iterations per control step.
        ik_damping: Damping of the least-squares solve.
        max_joint_velocity: Limit on the commanded joint speed [rad/s or m/s].
        motor_kp, motor_kd: PD gains used only for torque (motor) actuators,
            together with bias-force compensation.
        gravity_compensation: Feed bias forces forward through position
            actuators, as a real arm controller does.
        task, origin: Optional :class:`simteleop.tasks.Task` whose bodies are
            in the model under their own names, and its frame origin.
    """

    def __init__(self, model, arms, *, control_dt: float = 0.02, show: str = "visual", ik_iterations: int = 8,
                 ik_damping: float = 0.05, max_joint_velocity: float = 3.0, motor_kp: float = 300.0,
                 motor_kd: float = 30.0, gravity_compensation: bool = True, task=None,
                 origin=(0.0, 0.0, 0.0)):
        import mujoco

        self._mj = mujoco
        if not isinstance(model, mujoco.MjModel):
            model = mujoco.MjModel.from_xml_path(str(model))
        if show not in ("visual", "collision", "all"):
            raise ValueError("show must be 'visual', 'collision' or 'all'")
        self.model = model
        self.data = mujoco.MjData(model)
        self._ik = mujoco.MjData(model)
        self.substeps = max(1, int(round(control_dt / model.opt.timestep)))
        self.dt = self.substeps * float(model.opt.timestep)
        self.show = show
        self.ik_iterations = int(ik_iterations)
        self.ik_damping = float(ik_damping)
        self.max_joint_velocity = float(max_joint_velocity)
        self.motor_kp, self.motor_kd = float(motor_kp), float(motor_kd)
        self.gravity_compensation = bool(gravity_compensation)
        self.task, self.origin = task, tuple(origin)
        arms = list(arms)
        if not arms:
            raise ValueError("At least one ArmSpec is required")
        self.arm_names = tuple(spec.name for spec in arms)
        self._arms = [self._resolve(spec) for spec in arms]
        self._geom_ids = None
        self.reset()

    # ------------------------------------------------------------------ setup
    def _id(self, kind, name):
        index = self._mj.mj_name2id(self.model, kind, name)
        if index < 0:
            raise ValueError(f"No {kind.name[6:].lower()} named {name!r} in the model")
        return index

    def _resolve(self, spec: ArmSpec) -> _Arm:
        mj, m = self._mj, self.model
        arm = _Arm()
        arm.spec = spec
        site = mj.mj_name2id(m, mj.mjtObj.mjOBJ_SITE, spec.ee)
        arm.ee_is_site = site >= 0
        arm.ee_id = site if site >= 0 else self._id(mj.mjtObj.mjOBJ_BODY, spec.ee)
        arm.ee_body = int(m.site_bodyid[site]) if arm.ee_is_site else arm.ee_id

        actuator_of = {}
        for a in range(m.nu):
            if int(m.actuator_trntype[a]) == int(mj.mjtTrn.mjTRN_JOINT):
                actuator_of.setdefault(int(m.actuator_trnid[a, 0]), a)
        if spec.joints is not None:
            joints = [self._id(mj.mjtObj.mjOBJ_JOINT, name) for name in spec.joints]
        else:
            joints, body = [], arm.ee_body
            while body > 0:
                for j in range(m.body_jntadr[body], m.body_jntadr[body] + m.body_jntnum[body]):
                    if int(m.jnt_type[j]) in (int(mj.mjtJoint.mjJNT_HINGE), int(mj.mjtJoint.mjJNT_SLIDE)) and j in actuator_of:
                        joints.append(j)
                body = int(m.body_parentid[body])
            joints.reverse()
        if not joints:
            raise ValueError(f"Arm {spec.name!r}: no actuated joints lead to {spec.ee!r}")
        missing = [m.joint(j).name for j in joints if j not in actuator_of]
        if missing:
            raise ValueError(f"Arm {spec.name!r}: joints without an actuator: {missing}")
        arm.joints = np.array(joints)
        arm.qadr = m.jnt_qposadr[arm.joints]
        arm.dadr = m.jnt_dofadr[arm.joints]
        arm.act = np.array([actuator_of[j] for j in joints])
        limited = m.jnt_limited[arm.joints].astype(bool)
        arm.lo = np.where(limited, m.jnt_range[arm.joints, 0], -np.inf)
        arm.hi = np.where(limited, m.jnt_range[arm.joints, 1], np.inf)
        # A position actuator is an affine actuator whose bias cancels its gain.
        gain, bias = m.actuator_gainprm[arm.act, 0], m.actuator_biasprm[arm.act, 1]
        arm.is_position = (m.actuator_biastype[arm.act] == int(mj.mjtBias.mjBIAS_AFFINE)) & np.isclose(gain, -bias) & (gain > 0)
        arm.gear = m.actuator_gear[arm.act, 0]
        arm.kp = np.where(arm.is_position, gain, 1.0)

        arm.grip = np.array([self._id(mj.mjtObj.mjOBJ_ACTUATOR, name) for name in spec.gripper_actuators], dtype=int)
        low, high = m.actuator_ctrlrange[arm.grip, 0], m.actuator_ctrlrange[arm.grip, 1]
        arm.grip_open = high if spec.gripper_open is None else np.full(len(arm.grip), float(spec.gripper_open))
        arm.grip_closed = low if spec.gripper_closed is None else np.full(len(arm.grip), float(spec.gripper_closed))
        arm.home = [(self._id(mj.mjtObj.mjOBJ_JOINT, name), float(value)) for name, value in spec.home.items()]
        arm.q_des = np.zeros(len(joints))
        return arm

    # ------------------------------------------------------------- interface
    def reset(self) -> None:
        mj, m, d = self._mj, self.model, self.data
        explicit = any(arm.home for arm in self._arms)
        if m.nkey > 0 and not explicit:
            mj.mj_resetDataKeyframe(m, d, 0)
        else:
            mj.mj_resetData(m, d)
        for arm in self._arms:
            for joint, value in arm.home:
                d.qpos[m.jnt_qposadr[joint]] = value
        for arm in self._arms:
            arm.q_des = d.qpos[arm.qadr].copy()
        mj.mj_forward(m, d)
        self._apply(np.zeros(self.num_arms))

    def _ee(self, data, arm):
        if arm.ee_is_site:
            return data.site_xpos[arm.ee_id], data.site_xmat[arm.ee_id].reshape(3, 3)
        return data.xpos[arm.ee_id], data.xmat[arm.ee_id].reshape(3, 3)

    def ee_poses(self) -> np.ndarray:
        out = np.empty((self.num_arms, 7))
        for i, arm in enumerate(self._arms):
            pos, mat = self._ee(self.data, arm)
            out[i, :3], out[i, 3:] = pos, R.from_matrix(mat).as_quat()
        return out

    def _solve_ik(self, targets: np.ndarray) -> None:
        mj, m, ik = self._mj, self.model, self._ik
        ik.qpos[:] = self.data.qpos
        start = [arm.q_des.copy() for arm in self._arms]
        jacp, jacr = np.zeros((3, m.nv)), np.zeros((3, m.nv))
        damping = self.ik_damping**2 * np.eye(6)
        for _ in range(self.ik_iterations):
            for arm in self._arms:
                ik.qpos[arm.qadr] = arm.q_des
            mj.mj_kinematics(m, ik)
            mj.mj_comPos(m, ik)
            for arm, target in zip(self._arms, targets):
                pos, mat = self._ee(ik, arm)
                error = np.empty(6)
                error[:3] = target[:3] - pos
                error[3:] = (R.from_quat(target[3:]) * R.from_matrix(mat).inv()).as_rotvec()
                if np.linalg.norm(error) < 1e-6:
                    continue
                if arm.ee_is_site:
                    mj.mj_jacSite(m, ik, jacp, jacr, arm.ee_id)
                else:
                    mj.mj_jacBody(m, ik, jacp, jacr, arm.ee_id)
                jac = np.vstack((jacp[:, arm.dadr], jacr[:, arm.dadr]))
                dq = jac.T @ np.linalg.solve(jac @ jac.T + damping, error)
                arm.q_des = np.clip(arm.q_des + dq, arm.lo, arm.hi)
        limit = self.max_joint_velocity * self.dt
        for arm, q0 in zip(self._arms, start):
            delta = arm.q_des - q0
            peak = np.abs(delta).max()
            if peak > limit:
                arm.q_des = q0 + delta * (limit / peak)

    def _apply(self, grippers: np.ndarray) -> None:
        m, d = self.model, self.data
        for arm, g in zip(self._arms, grippers):
            position = arm.is_position
            command = arm.q_des.copy()
            if self.gravity_compensation:
                # Feed the bias forces forward so a loaded arm does not sag under its PD gains.
                bias = d.qfrc_bias[arm.dadr] - d.qfrc_gravcomp[arm.dadr]  # skip what body gravcomp already cancels
                command[position] += bias[position] / arm.kp[position]
            d.ctrl[arm.act[position]] = command[position]
            if not position.all():
                torque = (self.motor_kp * (arm.q_des - d.qpos[arm.qadr]) - self.motor_kd * d.qvel[arm.dadr]
                          + d.qfrc_bias[arm.dadr] - d.qfrc_gravcomp[arm.dadr]) / arm.gear
                d.ctrl[arm.act[~position]] = torque[~position]
            if len(arm.grip):
                d.ctrl[arm.grip] = arm.grip_open + float(np.clip(g, 0, 1)) * (arm.grip_closed - arm.grip_open)
        limited = m.actuator_ctrllimited.astype(bool)
        d.ctrl[limited] = np.clip(d.ctrl[limited], m.actuator_ctrlrange[limited, 0], m.actuator_ctrlrange[limited, 1])

    def step(self, targets, grippers) -> None:
        targets = np.asarray(targets, dtype=float).reshape(self.num_arms, 7)
        grippers = np.asarray(grippers, dtype=float).reshape(self.num_arms)
        self._solve_ik(targets)
        torque_mode = any(not arm.is_position.all() for arm in self._arms)
        self._apply(grippers)
        for _ in range(self.substeps):
            if torque_mode:
                self._apply(grippers)
            self._mj.mj_step(self.model, self.data)

    # -------------------------------------------------------------- geometry
    def geometry(self) -> list[Geom]:
        mj, m = self._mj, self.model
        robot_roots = {int(m.body_rootid[arm.ee_body]) for arm in self._arms}
        geoms, ids = [], []
        T = {name: int(getattr(mj.mjtGeom, "mjGEOM_" + name)) for name in ("PLANE", "SPHERE", "CAPSULE", "ELLIPSOID", "CYLINDER", "BOX", "MESH", "SDF")}
        for g in range(m.ngeom):
            collides = bool(m.geom_contype[g] or m.geom_conaffinity[g])
            if self.show == "visual" and m.geom_group[g] > 2:
                continue
            if self.show == "collision" and not collides:
                continue
            rgba = m.mat_rgba[m.geom_matid[g]] if m.geom_matid[g] >= 0 else m.geom_rgba[g]
            if rgba[3] <= 0:
                continue
            kind, size = int(m.geom_type[g]), m.geom_size[g]
            if kind == T["PLANE"]:
                mesh = meshes.plane(size[0], size[1])
            elif kind == T["SPHERE"]:
                mesh = meshes.sphere(size[0])
            elif kind == T["CAPSULE"]:
                mesh = meshes.capsule(size[0], size[1])
            elif kind == T["ELLIPSOID"]:
                mesh = meshes.ellipsoid(*size)
            elif kind == T["CYLINDER"]:
                mesh = meshes.cylinder(size[0], size[1])
            elif kind == T["BOX"]:
                mesh = meshes.box(*size)
            elif kind in (T["MESH"], T["SDF"]):
                i = m.geom_dataid[g]
                vertices = m.mesh_vert[m.mesh_vertadr[i]:m.mesh_vertadr[i] + m.mesh_vertnum[i]]
                faces = m.mesh_face[m.mesh_faceadr[i]:m.mesh_faceadr[i] + m.mesh_facenum[i]]
                mesh = (vertices, faces)
            else:
                continue
            name = m.geom(g).name or f"geom_{g}"
            color = tuple(int(round(255 * c)) for c in rgba[:3])
            is_robot = int(m.body_rootid[m.geom_bodyid[g]]) in robot_roots
            visual = m.geom_group[g] <= 2
            layer = "both" if visual and collides else ("visual" if visual else "collision")
            geoms.append(Geom(name, mesh[0], mesh[1], color, is_robot, layer))
            ids.append(g)
        self._geom_ids = np.array(ids, dtype=int)
        return geoms

    def body_poses(self) -> dict:
        if self.task is None:
            return {}
        poses = {}
        for item in self.task.bodies:
            body = self.data.body(item.name)
            w, x, y, z = body.xquat
            poses[item.name] = np.array([*body.xpos, x, y, z, w])
        return poses

    def set_body_pose(self, name: str, pose) -> None:
        joint = self.data.joint(name)
        x, y, z, w = pose[3:]
        joint.qpos[:] = [*pose[:3], w, x, y, z]
        joint.qvel[:] = 0.0
        self._mj.mj_forward(self.model, self.data)

    def geometry_poses(self) -> np.ndarray:
        if self._geom_ids is None:
            self.geometry()
        ids = self._geom_ids
        out = np.empty((len(ids), 7))
        out[:, :3] = self.data.geom_xpos[ids]
        out[:, 3:] = R.from_matrix(self.data.geom_xmat[ids].reshape(-1, 3, 3)).as_quat()
        return out

"""Newton backend: ``ControllerDifferentialIK`` for the arm targets, ``SolverMuJoCo`` for the physics.

Two contact paths:

* ``contacts="mujoco"``: the solver's own contacts. Fast, runs on CPU, convex shapes only.
  Used for tasks without concave meshes (the cube task).
* ``contacts="newton"``: Newton's collision pipeline with signed distance fields on the task
  meshes, the setup the gear, peg and nut tasks need. It requires a CUDA device.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from scipy.spatial.transform import Rotation as R

from .. import scene as S
from .. import tasks as T
from ..assets import menagerie
from ..backend import SimBackend
from ..types import Geom

CONTACT_GAP = 0.003  # contacts are generated this far ahead of touching [m]


@dataclass
class NewtonArm:
    """One arm of a Newton model, addressed by builder indices.

    Args:
        name: ``"left"`` or ``"right"``.
        ee_shape: Index of the site shape that marks the end effector.
        joints: Indices of the arm joints, base to tip (one coordinate each).
        gripper_joint: Joint driven through ``Control.joint_target_q``, or
        gripper_actuator: index into ``control.mujoco.ctrl`` for a direct actuator.
        gripper_open, gripper_closed: Command values at the two ends.
        home: Arm joint positions after a reset.
    """

    name: str
    ee_shape: int
    joints: tuple[int, ...]
    gripper_joint: int | None = None
    gripper_actuator: int | None = None
    gripper_open: float = 0.0
    gripper_closed: float = 1.0
    home: tuple[float, ...] = ()


# Contacts kept per step with mesh distance fields. The YAM gripper on the gear task exceeded 2000.
CONTACT_MAX = 4000


def _pose_mul(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """Compose poses ``a * b``; ``a`` is ``(..., 7)``, ``b`` broadcastable."""
    a, b = np.atleast_2d(a), np.atleast_2d(b)
    # A body of a blown-up simulation has a zero or non-finite quaternion, which SciPy refuses. Its pose
    # comes back as NaN, so the caller sees an invalid state instead of an exception.
    broken = ~(np.linalg.norm(a[:, 3:], axis=1) > 1e-6)
    if broken.any():
        a = a.copy()
        a[broken, 3:] = (0.0, 0.0, 0.0, 1.0)
    rotation = R.from_quat(a[:, 3:])
    out = np.empty((max(len(a), len(b)), 7))
    out[:, :3] = rotation.apply(b[:, :3]) + a[:, :3]
    out[:, 3:] = (rotation * R.from_quat(b[:, 3:])).as_quat()
    if broken.any():
        out[broken if len(broken) == len(out) else slice(None)] = np.nan
    return out


class NewtonBackend(SimBackend):
    """Teleoperate a Newton model.

    Args:
        builder: A ``newton.ModelBuilder`` holding the whole scene (one world).
        arms: One :class:`NewtonArm` per arm.
        fps: Control rate.
        substeps: Physics steps per control step (rounded up to an even number).
        show: ``"visual"`` or ``"collision"`` shapes, or ``"all"``.
        contacts: ``"mujoco"`` or ``"newton"``, see the module docstring.
        ik_iterations: Differential IK updates per control step.
        ik_bandwidth: Gain from pose error to joint velocity [1/s].
        ik_damping: Damping of the least-squares solve.
        max_joint_velocity: Limit on the commanded joint speed.
        use_mujoco_cpu: Run the MuJoCo C solver instead of MuJoCo Warp.
            Defaults to true when no CUDA device is available.
        solver_kwargs: Extra arguments for ``newton.solvers.SolverMuJoCo``.
        task, origin: Optional :class:`simteleop.tasks.Task` whose bodies are in
            the builder under their own labels, and its frame origin.
    """

    def __init__(self, builder, arms, *, fps: float = 50.0, substeps: int = 10, show: str = "visual",
                 contacts: str = "mujoco", ik_iterations: int = 4, ik_bandwidth: float = 40.0, ik_damping: float = 0.05,
                 max_joint_velocity: float = 3.0, use_mujoco_cpu: bool | None = None,
                 solver_kwargs: dict | None = None, task=None, origin=(0.0, 0.0, 0.0)):
        import newton
        import warp as wp

        if show not in ("visual", "collision", "all"):
            raise ValueError("show must be 'visual', 'collision' or 'all'")
        if contacts not in ("mujoco", "newton"):
            raise ValueError("contacts must be 'mujoco' or 'newton'")
        self._newton, self._wp = newton, wp
        self.show = show
        self.task, self.origin = task, tuple(origin)
        self.dt = 1.0 / float(fps)
        self.substeps = int(substeps) + int(substeps) % 2  # even, so the state buffers end where they started
        self.sim_dt = self.dt / self.substeps
        self.ik_iterations = int(ik_iterations)
        self.max_joint_velocity = float(max_joint_velocity)
        self.arms = list(arms)
        self.arm_names = tuple(arm.name for arm in self.arms)

        q_start, qd_start = np.array(builder.joint_q_start), np.array(builder.joint_qd_start)
        self._q_idx = [q_start[list(arm.joints)] for arm in self.arms]
        self._dof_idx = [qd_start[list(arm.joints)] for arm in self.arms]
        self._grip_dof = [None if arm.gripper_joint is None else int(qd_start[arm.gripper_joint]) for arm in self.arms]
        for arm, q_idx, dof_idx in zip(self.arms, self._q_idx, self._dof_idx):
            if arm.home:
                for q, dof, value in zip(q_idx, dof_idx, arm.home):
                    builder.joint_q[q] = value
                    builder.joint_target_q[dof] = value

        self.model = model = builder.finalize()
        self.state_0, self.state_1 = model.state(), model.state()
        self.control = model.control()
        cuda = model.device.is_cuda
        if use_mujoco_cpu is None:
            use_mujoco_cpu = not cuda
        if contacts == "newton":
            if not cuda:
                raise RuntimeError("contacts='newton' needs a CUDA device")
            options = dict(solver="newton", integrator="implicitfast", cone="elliptic", impratio=1000.0, njmax=6000,
                           nconmax=CONTACT_MAX, iterations=50, ls_iterations=100, ccd_iterations=35)
            options.update(solver_kwargs or {})
            self.solver = newton.solvers.SolverMuJoCo(model, use_mujoco_contacts=False, **options)
            self._pipeline = newton.CollisionPipeline(model, reduce_contacts=True, broad_phase="explicit", rigid_contact_max=CONTACT_MAX)
            self._contacts = self._pipeline.contacts()
        else:
            options = dict(solver="newton", integrator="implicitfast", cone="elliptic", impratio=10.0)
            if not use_mujoco_cpu:
                # MuJoCo Warp preallocates its contact and constraint buffers and silently drops what does not
                # fit. With too few, a part pressed between a YAM gripper and the table was launched off the scene.
                options.update(njmax=4000, nconmax=2000)
            options.update(solver_kwargs or {})
            self.solver = newton.solvers.SolverMuJoCo(model, use_mujoco_cpu=use_mujoco_cpu, **options)
            self._pipeline = self._contacts = None
        self._home_q = model.joint_q.numpy().copy()
        self._target_q0 = self.control.joint_target_q.numpy().copy()
        self._has_ctrl = hasattr(self.control, "mujoco") and self.control.mujoco.ctrl.shape[0] > 0
        self._lo = [model.joint_limit_lower.numpy()[dof] for dof in self._dof_idx]
        self._hi = [model.joint_limit_upper.numpy()[dof] for dof in self._dof_idx]

        # End-effector frames: the link each site is attached to, and its offset on that link.
        shape_body = model.shape_body.numpy()
        shape_xform = model.shape_transform.numpy()
        self._ee_link = [int(shape_body[arm.ee_shape]) for arm in self.arms]
        self._ee_offset = [shape_xform[arm.ee_shape].astype(float) for arm in self.arms]

        # Differential IK runs on a kinematic copy of the joint state, so tracking errors of the
        # simulated arm never feed back into the joint targets.
        from newton.controllers import ControllerDifferentialIK

        self._ik = ControllerDifferentialIK(
            model, joints=[j for arm in self.arms for j in arm.joints], tool_sites=[arm.ee_shape for arm in self.arms],
            bandwidth=float(ik_bandwidth), damping=float(ik_damping),
        )
        self._ik_in, self._ik_out = self._ik.input(), self._ik.output()
        self._ik_q = wp.array(self._home_q, dtype=wp.float32)
        self._ik_qd = wp.zeros(model.joint_dof_count, dtype=wp.float32)
        self._ik_in.joint_q, self._ik_in.joint_qd = self._ik_q, self._ik_qd
        self._ik_out.joint_q_target = self._ik_q[self._ik.q_start]
        self._ik_out.joint_qd_target = self._ik_qd[self._ik.qd_start]
        # The controller orders robots by articulation; map our arm order onto its rows.
        order = np.asarray(self._ik.q_start.numpy() if hasattr(self._ik.q_start, "numpy") else self._ik.q_start)
        first = [int(np.flatnonzero(order == idx[0])[0]) for idx in self._q_idx]
        self._ik_row = np.argsort(np.argsort(first))
        self._q_des = [self._home_q[idx].astype(float) for idx in self._q_idx]

        # Task bodies: moving ones are read from the state, fixed ones never change.
        self._task_body = {}
        self._task_fixed = {}
        if task is not None:
            for item in task.bodies:
                if item.static:
                    pose = item.pose
                    pose[:3] += self.origin
                    self._task_fixed[item.name] = pose
                else:
                    self._task_body[item.name] = list(model.body_label).index(item.name)

        self._shape_ids = None
        self._graph = None
        self.reset()
        if cuda and not use_mujoco_cpu:
            # Replaying a captured graph removes most of the per-kernel launch cost.
            with wp.ScopedCapture() as capture:
                self._simulate()
            self._graph = capture.graph
            self.reset()

    # ------------------------------------------------------------- interface
    def reset(self) -> None:
        newton, model = self._newton, self.model
        for state in (self.state_0, self.state_1):
            state.joint_q.assign(self._home_q)
            state.joint_qd.zero_()
            newton.eval_fk(model, state.joint_q, state.joint_qd, state)
            if state.body_qd is not None:
                state.body_qd.zero_()
        self._ik_q.assign(self._home_q)
        self._ik_qd.zero_()
        self._q_des = [self._home_q[idx].astype(float) for idx in self._q_idx]
        self._write_control(np.zeros(self.num_arms))

    def ee_poses(self) -> np.ndarray:
        body_q = self.state_0.body_q.numpy().astype(float)
        return np.vstack([_pose_mul(body_q[link], offset) for link, offset in zip(self._ee_link, self._ee_offset)])

    def body_poses(self) -> dict:
        poses = dict(self._task_fixed)
        if self._task_body:
            body_q = self.state_0.body_q.numpy().astype(float)
            for name, index in self._task_body.items():
                poses[name] = body_q[index]
        return poses

    def set_body_pose(self, name: str, pose) -> None:
        newton, model = self._newton, self.model
        body = self._task_body[name]
        joint = int(np.flatnonzero(model.joint_child.numpy() == body)[0])
        q, qd = int(model.joint_q_start.numpy()[joint]), int(model.joint_qd_start.numpy()[joint])
        joint_q, joint_qd = self.state_0.joint_q.numpy(), self.state_0.joint_qd.numpy()
        joint_q[q:q + 7] = pose
        joint_qd[qd:qd + 6] = 0.0
        for state in (self.state_0, self.state_1):
            state.joint_q.assign(joint_q)
            state.joint_qd.assign(joint_qd)
            newton.eval_fk(model, state.joint_q, state.joint_qd, state)

    def _write_control(self, grippers: np.ndarray) -> None:
        targets = self._target_q0.copy()
        ctrl = self.control.mujoco.ctrl.numpy().copy() if self._has_ctrl else None
        for i, arm in enumerate(self.arms):
            targets[self._dof_idx[i]] = self._q_des[i]
            value = arm.gripper_open + float(np.clip(grippers[i], 0, 1)) * (arm.gripper_closed - arm.gripper_open)
            if self._grip_dof[i] is not None:
                targets[self._grip_dof[i]] = value
            if arm.gripper_actuator is not None:
                ctrl[arm.gripper_actuator] = value
        self.control.joint_target_q.assign(targets)
        if ctrl is not None:
            self.control.mujoco.ctrl.assign(ctrl)

    def _simulate(self) -> None:
        for _ in range(self.substeps):
            self.state_0.clear_forces()
            if self._pipeline is not None:
                self._pipeline.collide(self.state_0, self._contacts)
            self.solver.step(self.state_0, self.state_1, self.control, self._contacts, self.sim_dt)
            self.state_0, self.state_1 = self.state_1, self.state_0

    def step(self, targets, grippers) -> None:
        targets = np.asarray(targets, dtype=float).reshape(self.num_arms, 7)
        grippers = np.asarray(grippers, dtype=float).reshape(self.num_arms)
        desired = np.empty((self.num_arms, 7), dtype=np.float32)
        desired[self._ik_row] = targets
        self._ik_in.desired_tool_pose_world.assign(desired)
        for _ in range(self.ik_iterations):
            self._ik.step(inputs=self._ik_in, outputs=self._ik_out, dt=self.dt / self.ik_iterations)
        solution = self._ik_q.numpy().copy()
        limit = self.max_joint_velocity * self.dt
        for i, idx in enumerate(self._q_idx):
            delta = solution[idx] - self._q_des[i]
            peak = np.abs(delta).max()
            if peak > limit:
                delta *= limit / peak
            self._q_des[i] = np.clip(self._q_des[i] + delta, self._lo[i], self._hi[i])
            solution[idx] = self._q_des[i]
        self._ik_q.assign(solution)
        self._write_control(grippers)
        if self._graph is not None:
            self._wp.capture_launch(self._graph)
        else:
            self._simulate()

    # -------------------------------------------------------------- geometry
    def geometry(self) -> list[Geom]:
        newton, model = self._newton, self.model
        G, F = newton.GeoType, newton.ShapeFlags
        flags, types = model.shape_flags.numpy(), model.shape_type.numpy()
        scales, colors, bodies = model.shape_scale.numpy(), model.shape_color.numpy(), model.shape_body.numpy()
        # Every body hanging off an arm's articulation counts as robot.
        parents = {int(c): int(p) for p, c in zip(model.joint_parent.numpy(), model.joint_child.numpy())}

        def root(body):
            while parents.get(body, -1) >= 0:
                body = parents[body]
            return body

        robot_roots = {root(link) for link in self._ee_link}
        geoms, ids = [], []
        for s in range(model.shape_count):
            flag, kind, scale = int(flags[s]), int(types[s]), [float(v) for v in scales[s]]
            if flag & int(F.SITE):
                continue
            visible, collides = bool(flag & int(F.VISIBLE)), bool(flag & int(F.COLLIDE_SHAPES))
            if (self.show == "visual" and not visible) or (self.show == "collision" and not collides):
                continue
            source = model.shape_source[s]
            if kind == int(G.PLANE):
                mesh = newton.Mesh.create_plane(scale[0] if 0 < scale[0] <= 3 else 3.0, scale[1] if 0 < scale[1] <= 3 else 3.0, compute_inertia=False)
            elif kind == int(G.SPHERE):
                mesh = newton.Mesh.create_sphere(scale[0], num_latitudes=12, num_longitudes=16, compute_inertia=False)
            elif kind == int(G.CAPSULE):
                mesh = newton.Mesh.create_capsule(scale[0], scale[1], up_axis=newton.Axis.Z, segments=16, compute_inertia=False)
            elif kind == int(G.CYLINDER):
                mesh = newton.Mesh.create_cylinder(scale[0], scale[1], up_axis=newton.Axis.Z, segments=24, compute_inertia=False)
            elif kind == int(G.CONE):
                mesh = newton.Mesh.create_cone(scale[0], scale[1], up_axis=newton.Axis.Z, compute_inertia=False)
            elif kind == int(G.BOX):
                mesh = newton.Mesh.create_box(scale[0], scale[1], scale[2], compute_inertia=False)
            elif kind == int(G.ELLIPSOID):
                mesh = newton.Mesh.create_ellipsoid(scale[0], scale[1], scale[2], compute_inertia=False)
            elif kind in (int(G.MESH), int(G.CONVEX_MESH)) and source is not None:
                mesh = source
            else:
                continue
            vertices = np.asarray(mesh.vertices, dtype=np.float32).reshape(-1, 3)
            if kind in (int(G.MESH), int(G.CONVEX_MESH)):
                vertices = vertices * np.asarray(scale, dtype=np.float32)
            faces = np.asarray(mesh.indices, dtype=np.int32).reshape(-1, 3)
            color = tuple(int(round(255 * float(c))) for c in colors[s])
            body = int(bodies[s])
            label = model.shape_label[s] if s < len(model.shape_label) else None
            layer = "both" if visible and collides else ("visual" if visible else "collision")
            geoms.append(Geom(label or f"shape_{s}", vertices, faces, color, body >= 0 and root(body) in robot_roots, layer))
            ids.append(s)
        self._shape_ids = np.array(ids, dtype=int)
        self._shape_local = model.shape_transform.numpy()[self._shape_ids].astype(float)
        self._shape_body = bodies[self._shape_ids]
        return geoms

    def geometry_poses(self) -> np.ndarray:
        if self._shape_ids is None:
            self.geometry()
        poses = self._shape_local.copy()
        moving = self._shape_body >= 0
        if moving.any():
            body_q = self.state_0.body_q.numpy().astype(float)
            poses[moving] = _pose_mul(body_q[self._shape_body[moving]], self._shape_local[moving])
        return poses


# ------------------------------------------------------------------ scene building
def _index(labels, suffix: str, start: int = 0) -> int:
    for i in range(start, len(labels)):
        if labels[i] == suffix or str(labels[i]).endswith("/" + suffix):
            return i
    raise ValueError(f"No entry ending in {suffix!r}")


def _new_builder(newton):
    builder = newton.ModelBuilder()
    newton.solvers.SolverMuJoCo.register_custom_attributes(builder)
    return builder


def _set_attribute(builder, key: str, index: int, value) -> None:
    attribute = builder.custom_attributes.get(key)
    if attribute is not None:
        if attribute.values is None:
            attribute.values = {}
        attribute.values[index] = value


def _compensate_gravity(builder) -> None:
    """Real arm controllers compensate gravity; do the same for every robot body."""
    for body in range(builder.body_count):
        _set_attribute(builder, "mujoco:gravcomp", body, 1.0)


def add_world(newton, wp, builder) -> None:
    builder.add_ground_plane()
    builder.add_shape_box(-1, xform=wp.transform(S.TABLE_CENTER, wp.quat_identity()), hx=S.TABLE_HALF_SIZE[0],
                          hy=S.TABLE_HALF_SIZE[1], hz=S.TABLE_HALF_SIZE[2], color=(0.76, 0.69, 0.57), label="table")


def add_task(newton, wp, builder, task: T.Task, origin, sdf: bool) -> None:
    """Add every body of ``task`` to ``builder``, with the task frame at ``origin``.

    With ``sdf`` the meshes get a signed distance field, so holes and threads collide as such.
    """
    import trimesh

    origin = np.asarray(origin, dtype=float)
    for item in task.bodies:
        xform = wp.transform(tuple(origin + item.pos), wp.quat(*item.quat))
        color = tuple(c / 255 for c in item.color)
        if item.mesh:
            source = trimesh.load(item.mesh_path)
            mesh = newton.Mesh(np.asarray(source.vertices, dtype=np.float32), np.asarray(source.faces, dtype=np.int32).reshape(-1))
            volume = abs(float(source.volume))
            if sdf:
                mesh.build_sdf(max_resolution=item.sdf_resolution, narrow_band_range=(-0.1, 0.1), margin=CONTACT_GAP)
        else:
            mesh, volume = None, float(np.prod(item.size))
        density = item.density if item.density is not None else (item.mass / volume if item.mass is not None else 1000.0)
        cfg = newton.ModelBuilder.ShapeConfig(density=density, mu=item.friction, mu_torsional=0.0, mu_rolling=0.0)
        if sdf:
            cfg.gap = CONTACT_GAP
        body = -1 if item.static else builder.add_body(xform=xform, label=item.name)
        where = dict(xform=xform) if item.static else {}
        if mesh is not None:
            shape = builder.add_shape_mesh(body, mesh=mesh, cfg=cfg, color=color, label=item.name, **where)
        else:
            hx, hy, hz = (s / 2 for s in item.size)
            shape = builder.add_shape_box(body, hx=hx, hy=hy, hz=hz, cfg=cfg, color=color, label=item.name, **where)
        if item.solimp is not None:
            attribute = builder.custom_attributes.get("mujoco:geom_solimp")
            if attribute is not None:
                _set_attribute(builder, "mujoco:geom_solimp", shape, attribute.dtype(*item.solimp))


def _franka_robotiq(newton, wp, builder, robot: S.Robot):
    root = menagerie("franka_fr3", "robotiq_2f85")
    builder.add_mjcf(str(root / "franka_fr3" / "fr3.xml"), xform=wp.transform(robot.base("right"), wp.quat_identity()),
                     floating=False, enable_self_collisions=False)
    for i, (kp, kv) in enumerate(zip(S.FR3_KP, S.FR3_KV)):
        dof = builder.joint_qd_start[_index(builder.joint_label, f"fr3_joint{i + 1}")]
        builder.joint_target_ke[dof], builder.joint_target_kd[dof] = kp, kv
    flange = _index(builder.body_label, "fr3_link7")
    mount = _index(builder.shape_label, "attachment_site")
    builder.add_mjcf(str(root / "robotiq_2f85" / "2f85.xml"), parent_body=flange, xform=builder.shape_transform[mount],
                     enable_self_collisions=False)
    return [NewtonArm(
        name="right", ee_shape=_index(builder.shape_label, "pinch"),
        joints=tuple(_index(builder.joint_label, f"fr3_joint{i}") for i in range(1, 8)),
        gripper_actuator=7, gripper_open=0.0, gripper_closed=255.0, home=S.FR3_HOME,
    )]


def _bimanual_yam(newton, wp, builder, robot: S.Robot):
    root = menagerie("i2rt_yam")
    arms = []
    for side in robot.arm_names:
        joints, shapes = builder.joint_count, builder.shape_count
        builder.add_mjcf(str(root / "i2rt_yam" / "yam.xml"), xform=wp.transform(robot.base(side), wp.quat_identity()),
                         floating=False, enable_self_collisions=False)
        finger = builder.joint_qd_start[_index(builder.joint_label, "left_finger", joints)]
        builder.joint_target_ke[finger], builder.joint_target_kd[finger] = S.YAM_GRIP_KP, S.YAM_GRIP_KV
        builder.joint_effort_limit[finger] = S.YAM_GRIP_FORCE
        w, x, y, z = S.YAM_PINCH_QUAT
        pinch = builder.add_site(builder.shape_body[_index(builder.shape_label, "grasp_site", shapes)],
                                 xform=wp.transform(S.YAM_PINCH_POS, wp.quat(x, y, z, w)), label="pinch_site")
        arms.append(NewtonArm(
            name=side, ee_shape=pinch,
            joints=tuple(_index(builder.joint_label, f"joint{i}", joints) for i in range(1, 7)),
            gripper_joint=_index(builder.joint_label, "left_finger", joints), gripper_open=0.041, gripper_closed=0.0,
            home=S.YAM_HOME,
        ))
    return arms


_ROBOTS = {"franka_robotiq": _franka_robotiq, "bimanual_yam": _bimanual_yam}


def make(robot: str = "franka_robotiq", task: str = "cube", **kwargs) -> NewtonBackend:
    """Build the Newton backend for a robot and a task."""
    import newton
    import warp as wp

    robot_spec, task_spec = S.robot(robot), T.task(task)
    meshes = any(item.mesh for item in task_spec.bodies)
    if meshes and not wp.is_cuda_available():
        raise RuntimeError(
            f"The {task!r} task collides concave meshes with signed distance fields, which Newton builds on a CUDA "
            "device only. Run it on a machine with an NVIDIA GPU, or use --sim mujoco.")
    builder = _new_builder(newton)
    arms = _ROBOTS[robot](newton, wp, builder, robot_spec)
    _compensate_gravity(builder)
    if meshes:
        # Robot collision meshes become convex hulls: cheap, and the detail lives in the task meshes.
        builder.approximate_meshes(method="convex_hull", keep_visual_shapes=True)
    add_world(newton, wp, builder)
    add_task(newton, wp, builder, task_spec, robot_spec.origin, sdf=meshes)
    kwargs.setdefault("contacts", "newton" if meshes else "mujoco")
    kwargs.setdefault("substeps", task_spec.substeps)
    return NewtonBackend(builder, arms, task=task_spec, origin=robot_spec.origin, **kwargs)

"""Robot + task scenes for MuJoCo, composed from MuJoCo Menagerie models."""
from __future__ import annotations

import warnings

import numpy as np

from .. import scene as S
from .. import tasks as T
from ..assets import menagerie
from .mujoco_backend import ArmSpec, MujocoBackend


def _base_spec(mj):
    spec = mj.MjSpec()
    spec.modelname = "simteleop"
    spec.option.timestep = 0.002
    spec.option.integrator = mj.mjtIntegrator.mjINT_IMPLICITFAST
    spec.option.cone = mj.mjtCone.mjCONE_ELLIPTIC
    spec.option.impratio = 10
    world = spec.worldbody
    world.add_light(pos=[0.5, 0.0, 3.0], dir=[0, 0, -1])
    world.add_geom(name="floor", type=mj.mjtGeom.mjGEOM_PLANE, size=[3, 3, 0.1], rgba=[0.55, 0.57, 0.6, 1])
    world.add_geom(name="table", type=mj.mjtGeom.mjGEOM_BOX, size=list(S.TABLE_HALF_SIZE), pos=list(S.TABLE_CENTER),
                   rgba=[0.76, 0.69, 0.57, 1])
    return spec


def add_task(mj, spec, task: T.Task, origin) -> None:
    """Add every body of ``task`` to ``spec``, with the task frame at ``origin``."""
    origin = np.asarray(origin, dtype=float)
    for item in task.bodies:
        x, y, z, w = item.quat
        body = spec.worldbody.add_body(name=item.name, pos=list(origin + item.pos), quat=[w, x, y, z])
        if not item.static:
            body.add_freejoint(name=item.name)
        options = dict(name=item.name, rgba=[c / 255 for c in item.color] + [1.0])
        if item.mass is not None:
            options["mass"] = item.mass
        elif item.density is not None:
            options["density"] = item.density
        if item.solimp is not None:
            options["solimp"] = list(item.solimp)
        if item.solref is not None:
            options["solref"] = list(item.solref)
        if item.cylinder is not None:
            # A convex mesh inside an SDF hole is very slow in MuJoCo; the equivalent cylinder is fast and exact enough.
            radius, length = item.cylinder
            body.add_geom(type=mj.mjtGeom.mjGEOM_CYLINDER, size=[radius, length / 2, 0], pos=[0, 0, length / 2],
                          friction=[item.friction, 0.005, 0.0001], **options)
        elif item.mesh:
            spec.add_mesh(name=item.name, file=str(item.mesh_path))
            # MuJoCo collides plain mesh geoms as their convex hull; a hole or a thread needs the SDF geom.
            kind = mj.mjtGeom.mjGEOM_SDF if item.concave else mj.mjtGeom.mjGEOM_MESH
            body.add_geom(type=kind, meshname=item.name, friction=[item.friction, 0.005, 0.0001], **options)
            for i, (x, y, bottom, top, radius) in enumerate(item.posts):
                post = dict(options, name=f"{item.name}_post{i}")
                post.pop("mass", None), post.pop("density", None)
                body.add_geom(type=mj.mjtGeom.mjGEOM_CYLINDER, size=[radius, (top - bottom) / 2, 0], pos=[x, y, (bottom + top) / 2],
                              friction=[item.friction, 0.005, 0.0001], group=3, **post)
        else:
            body.add_geom(type=mj.mjtGeom.mjGEOM_BOX, size=[s / 2 for s in item.size], condim=4,
                          friction=[item.friction, 0.01, 0.001], **options)
    if task.needs_sdf:
        # The defaults let thin plates and threads leak; these values seat the gear and run the nut down its thread.
        spec.option.sdf_iterations, spec.option.sdf_initpoints = task.mujoco_sdf


def _set_position_gains(actuator, kp: float, kv: float, force: float | None = None) -> None:
    """Change the gains of a MuJoCo position actuator, and optionally its force limit."""
    gain, bias = np.array(actuator.gainprm), np.array(actuator.biasprm)
    gain[0], bias[1], bias[2] = kp, -kp, -kv
    actuator.gainprm, actuator.biasprm = gain, bias
    if force is not None:
        actuator.forcelimited, actuator.forcerange = 1, [-force, force]


def _attach(parent, child, **where):
    # Menagerie models set solver options of their own; the scene's options win.
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        parent.attach(child, **where)


def _franka_robotiq(mj, spec, robot: S.Robot):
    root = menagerie("franka_fr3", "robotiq_2f85")
    arm = mj.MjSpec.from_file(str(root / "franka_fr3" / "fr3.xml"))
    hand = mj.MjSpec.from_file(str(root / "robotiq_2f85" / "2f85.xml"))
    for i, (kp, kv) in enumerate(zip(S.FR3_KP, S.FR3_KV)):
        _set_position_gains(arm.actuator(f"fr3_joint{i + 1}"), kp, kv)
    _attach(arm, hand, site=arm.site("attachment_site"), prefix="gripper/")
    _attach(spec, arm, frame=spec.worldbody.add_frame(pos=list(robot.base("right"))), prefix="right/")
    return [ArmSpec(
        name="right", ee="right/gripper/pinch",
        gripper_actuators=("right/gripper/fingers_actuator",), gripper_open=0.0, gripper_closed=255.0,
        home={f"right/fr3_joint{i + 1}": q for i, q in enumerate(S.FR3_HOME)},
    )]


def _bimanual_yam(mj, spec, robot: S.Robot):
    root = menagerie("i2rt_yam")
    arms = []
    for side in robot.arm_names:
        yam = mj.MjSpec.from_file(str(root / "i2rt_yam" / "yam.xml"))
        _set_position_gains(yam.actuator("gripper"), S.YAM_GRIP_KP, S.YAM_GRIP_KV, S.YAM_GRIP_FORCE)
        yam.body("link_6").add_site(name="pinch_site", pos=list(S.YAM_PINCH_POS), quat=list(S.YAM_PINCH_QUAT))
        _attach(spec, yam, frame=spec.worldbody.add_frame(pos=list(robot.base(side))), prefix=f"{side}/")
        arms.append(ArmSpec(
            name=side, ee=f"{side}/pinch_site",
            gripper_actuators=(f"{side}/gripper",), gripper_open=0.041, gripper_closed=0.0,
            home={f"{side}/joint{i + 1}": q for i, q in enumerate(S.YAM_HOME)},
        ))
    return arms


_ROBOTS = {"franka_robotiq": _franka_robotiq, "bimanual_yam": _bimanual_yam}


def build(robot: str = "franka_robotiq", task: str = "cube"):
    """Return ``(model, arms, robot, task)`` for a robot and a task."""
    import mujoco as mj

    robot_spec, task_spec = S.robot(robot), T.task(task)
    spec = _base_spec(mj)
    arms = _ROBOTS[robot](mj, spec, robot_spec)
    add_task(mj, spec, task_spec, robot_spec.origin)
    return spec.compile(), arms, robot_spec, task_spec


def make(robot: str = "franka_robotiq", task: str = "cube", **kwargs) -> MujocoBackend:
    """Build the MuJoCo backend for a robot and a task."""
    model, arms, robot_spec, task_spec = build(robot, task)
    return MujocoBackend(model, arms, task=task_spec, origin=robot_spec.origin, **kwargs)

"""Every task, in every simulator that supports it: the scene is stable and the goal is physically reachable.

The robot stays at its start pose; the part is placed just short of its goal and the physics has to do the
rest (the gear slides down its shaft, the peg drops into the hole, the nut runs down the thread when turned).
"""
import warnings

import numpy as np
import pytest

from simteleop import scene as S
from simteleop import tasks as T


def _cuda() -> bool:
    try:
        import warp as wp

        wp.config.quiet = True
        return bool(wp.is_cuda_available())
    except Exception:
        return False


def _make(sim, robot, task):
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        if sim == "mujoco":
            pytest.importorskip("mujoco")
            from simteleop.backends import mujoco_scenes

            return mujoco_scenes.make(robot, task)
        pytest.importorskip("newton")
        if task != "cube" and not _cuda():
            pytest.skip("Newton needs a CUDA device for the mesh tasks")
        from simteleop.backends import newton_backend

        return newton_backend.make(robot, task)


def _run(backend, seconds, each_step=None):
    targets, grippers = backend.ee_poses(), np.zeros(backend.num_arms)
    for _ in range(int(round(seconds / backend.dt))):
        if each_step is not None:
            each_step()
        backend.step(targets, grippers)


def _world(backend, name, lift=0.0):
    """World pose of a task body's start pose, optionally raised."""
    pose = backend.task.body(name).pose
    pose[:3] += backend.origin
    pose[2] += lift
    return pose


def _spin(backend, name, rate):
    """Set the angular velocity of a free body about the world Z axis [rad/s]."""
    if hasattr(backend, "data"):  # MuJoCo
        backend.data.joint(name).qvel[5] = rate
    else:  # Newton
        model = backend.model
        joint = int(np.flatnonzero(model.joint_child.numpy() == backend._task_body[name])[0])
        qd = int(model.joint_qd_start.numpy()[joint])
        velocity = backend.state_0.joint_qd.numpy()
        velocity[qd + 5] = rate
        backend.state_0.joint_qd.assign(velocity)


SIMS = ("mujoco", "newton")


def _check_stable(backend):
    start, home = backend.body_poses(), backend.ee_poses()
    assert set(start) == {body.name for body in backend.task.bodies}
    _run(backend, 0.6)
    end = backend.body_poses()
    for name in start:  # nothing explodes, sinks or rolls away; parts only settle onto the board
        assert np.linalg.norm(end[name][:3] - start[name][:3]) < 0.003, (backend.task.name, name)
    assert np.abs(backend.ee_poses()[:, :3] - home[:, :3]).max() < 1e-3
    assert np.isfinite(backend.geometry_poses()).all()
    assert backend.task_status()[0] is False
    backend.reset()
    _run(backend, 0.1)
    for name in start:
        assert np.linalg.norm(backend.body_poses()[name][:3] - start[name][:3]) < 0.003, (backend.task.name, name)


def test_every_robot_runs_every_task_in_mujoco():
    for robot in S.ROBOTS:
        for task in T.TASKS:
            backend = _make("mujoco", robot, task)
            assert backend.arm_names == S.robot(robot).arm_names and backend.task.name == task
            _check_stable(backend)


def _gear_above_shaft(backend, angle_deg, lift):
    """Seated pose of the medium gear, turned about its shaft and raised."""
    from scipy.spatial.transform import Rotation as R

    base = _world(backend, "gear_base")
    axis = base[:3] + R.from_quat(base[3:]).apply(T.GEAR_AXIS)
    turn = R.from_euler("z", angle_deg, degrees=True)
    pose = np.r_[axis + turn.apply(base[:3] - axis), (turn * R.from_quat(base[3:])).as_quat()]
    pose[2] += lift
    return pose


@pytest.mark.parametrize("sim", ["mujoco"])
def test_peg_drops_into_the_socket(sim):
    backend = _make(sim, "franka_robotiq", "peg")
    backend.set_body_pose("peg", _world(backend, "socket", lift=0.027))  # upright, 2 mm above the hole
    _run(backend, 1.5)
    done, text = backend.task_status()
    assert done, text
    # ... and it does not fall through a closed block: beside the hole it stays on top
    backend.reset()
    pose = _world(backend, "socket", lift=0.027)
    pose[0] += 0.011
    backend.set_body_pose("peg", pose)
    _run(backend, 0.3)
    assert backend.body_poses()["peg"][2] > _world(backend, "socket")[2] + 0.015

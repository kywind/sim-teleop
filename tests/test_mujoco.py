import warnings

import numpy as np
import pytest
from scipy.spatial.transform import Rotation as R

mujoco = pytest.importorskip("mujoco")

from simteleop import TeleopLoop  # noqa: E402
from simteleop.assets import menagerie  # noqa: E402
from simteleop.backends.mujoco_backend import ArmSpec, MujocoBackend  # noqa: E402

TOY = """
<mujoco>
  <option timestep="0.002" integrator="implicitfast"/>
  <default><joint armature="0.1" damping="1"/></default>
  <worldbody>
    <geom name="floor" type="plane" size="1 1 .1"/>
    <body name="l1" pos="0 0 .1"><joint name="j1" axis="0 0 1"/><geom type="capsule" fromto="0 0 0 .3 0 0" size=".02"/>
      <body name="l2" pos=".3 0 0"><joint name="j2" axis="0 1 0" range="-2 2"/><geom type="capsule" fromto="0 0 0 .3 0 0" size=".02"/>
        <body name="l3" pos=".3 0 0"><joint name="j3" axis="0 1 0" range="-2 2"/><geom type="box" size=".05 .02 .02" pos=".05 0 0"/>
          <site name="tip" pos=".1 0 0"/>
        </body>
      </body>
    </body>
  </worldbody>
  <actuator>{actuators}</actuator>
</mujoco>
"""


def _scene(name, **kwargs):
    menagerie()  # the models ship with the package
    from simteleop.backends import mujoco_scenes

    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        return mujoco_scenes.make(name, **kwargs)


@pytest.mark.parametrize("name,axis,arms", [("franka_robotiq", "x", 1)])
def test_reference_scene_grasps_and_lifts_a_cube(name, axis, arms):
    backend = _scene(name)
    assert backend.num_arms == arms
    home = backend.ee_poses()
    grippers = np.zeros(arms)

    def run(targets, steps):
        for _ in range(steps):
            backend.step(targets, grippers)

    run(home, 50)
    assert np.abs(backend.ee_poses()[:, :3] - home[:, :3]).max() < 1e-3  # holds its pose
    cube = backend.data.body("cube_red").xpos.copy()
    targets = backend.ee_poses()
    targets[0, :3] = cube + [0, 0, 0.15]
    targets[0, 3:] = R.from_euler(axis, 180, degrees=True).as_quat()  # tool pointing down
    run(targets, 150)
    targets[0, 2] = cube[2]
    run(targets, 100)
    assert np.linalg.norm(backend.ee_poses()[0, :3] - targets[0, :3]) < 3e-3
    grippers[0] = 1.0
    run(targets, 60)
    targets[0, 2] = cube[2] + 0.2
    run(targets, 150)
    assert backend.data.body("cube_red").xpos[2] > cube[2] + 0.15
    if arms == 2:  # the other arm stayed put
        assert np.abs(backend.ee_poses()[1, :3] - home[1, :3]).max() < 2e-3
    backend.reset()
    np.testing.assert_allclose(backend.data.body("cube_red").xpos, cube, atol=1e-3)
    np.testing.assert_allclose(backend.ee_poses(), home, atol=1e-3)

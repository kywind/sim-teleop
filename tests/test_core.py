import numpy as np
from scipy.spatial.transform import Rotation as R

from simteleop import Clutch, DeviceState, TeleopLoop


def pose(xyz, rot=None):
    return np.concatenate((xyz, (rot or R.identity()).as_quat()))


def test_clutch_requires_release_then_moves_relative():
    clutch = Clutch()
    ee = pose([0.5, 0.0, 0.5], R.from_euler("z", 90, degrees=True))
    hand = pose([1.0, 2.0, 3.0])
    assert clutch.update(hand, lambda: ee) is None  # grip held at start: ignored
    assert clutch.update(None, lambda: ee) is None  # released
    first = clutch.update(hand, lambda: ee)
    np.testing.assert_allclose(first, ee, atol=1e-9)  # engaging never jumps
    turn = R.from_euler("x", 30, degrees=True)
    moved = clutch.update(pose([1.1, 2.0, 2.9], turn), lambda: ee)
    np.testing.assert_allclose(moved[:3], [0.6, 0.0, 0.4], atol=1e-9)
    expected = turn * R.from_quat(ee[3:])  # hand rotation applied in the world frame
    assert (R.from_quat(moved[3:]) * expected.inv()).magnitude() < 1e-9


class ScriptedDevice:
    def __init__(self, script):
        self.script = list(script)
        self.started = self.resets = 0

    def start(self, arm_names, ee_poses):
        self.started += 1
        self.arm_names = arm_names

    def read(self):
        return self.script.pop(0)

    def on_reset(self, ee_poses):
        self.resets += 1

    def close(self):
        pass


class Recorder:
    def __init__(self):
        self.scenes, self.updates = [], []

    def set_scene(self, geoms):
        self.scenes.append(geoms)

    def update(self, poses):
        self.updates.append(np.array(poses))


def test_loop_bimanual_relative_and_reset(fake_backend):
    backend = fake_backend(("left", "right"))
    idle = DeviceState()
    hold = lambda x: DeviceState(pose=pose([x, 0, 0]), engaged=True, gripper=0.7)
    script = [
        [idle, idle],
        [hold(0.0), idle],
        [hold(0.1), idle],  # only the left arm moves
        [hold(0.1), DeviceState(reset=True)],
        [hold(0.3), idle],  # still gripping after the reset: must be ignored
    ]
    device, viewer = ScriptedDevice(script), Recorder()
    loop = TeleopLoop(backend, device, [viewer], verbose=False)
    loop.start()
    start = backend.ee_poses()
    for _ in range(3):
        loop.tick()
    np.testing.assert_allclose(backend.poses[0, :3], start[0, :3] + [0.1, 0, 0], atol=1e-9)
    np.testing.assert_allclose(backend.poses[1], start[1], atol=1e-9)
    assert backend.grippers.tolist() == [0.7, 0.0]
    loop.tick()
    assert backend.resets == 2 and device.resets == 1
    loop.tick()
    np.testing.assert_allclose(backend.poses, start, atol=1e-9)
    assert len(viewer.scenes) == 1 and len(viewer.scenes[0]) == 2

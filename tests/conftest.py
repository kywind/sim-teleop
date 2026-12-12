import numpy as np
import pytest

from simteleop import Geom, SimBackend


class FakeBackend(SimBackend):
    """Kinematic stand-in: the end effectors jump straight to their targets."""

    dt = 0.01

    def __init__(self, arm_names=("right",)):
        self.arm_names = tuple(arm_names)
        self.resets = 0
        self.blow_up = False
        self.reset()
        self.resets = 0  # count only resets requested by the loop

    def reset(self):
        self.resets += 1
        self.poses = np.tile([0.5, 0.0, 0.5, 0.0, 0.0, 0.0, 1.0], (self.num_arms, 1))
        self.poses[:, 1] = np.linspace(0.3, -0.3, self.num_arms) if self.num_arms > 1 else 0.0
        self.grippers = np.zeros(self.num_arms)

    def ee_poses(self):
        return self.poses.copy()

    def step(self, targets, grippers):
        self.poses = np.array(targets, dtype=float)
        self.grippers = np.array(grippers, dtype=float)

    def geometry(self):
        tri = np.array([[0, 0, 0], [1, 0, 0], [0, 1, 0]])
        return [Geom(f"ee_{name}", tri, [[0, 1, 2]], (10, 20, 30), True) for name in self.arm_names]

    def geometry_poses(self):
        poses = self.poses.copy()
        if self.blow_up:
            poses[0, 0] = np.nan
        return poses


@pytest.fixture
def fake_backend():
    return FakeBackend


"""The smallest possible backend: a floating gripper with no physics.

    python examples/minimal_backend.py

Use it as a template when you connect a new simulator. Every method below is
part of the ``SimBackend`` contract; replace the bodies with calls into your
simulator. Open http://localhost:8080 and drag the gizmo.
"""
import numpy as np
from scipy.spatial.transform import Rotation as R

from simteleop import Geom, SimBackend, TeleopLoop, meshes
from simteleop.devices.gizmo import GizmoDevice
from simteleop.viewers import ViserViewer


class FloatingGripper(SimBackend):
    dt = 1 / 50                 # one call to step() advances this much time
    arm_names = ("right",)      # use ("left", "right") for two arms

    def __init__(self):
        self.reset()

    def reset(self):
        """Put everything back where it started."""
        self.pose = np.array([0.4, 0.0, 0.4, 0.0, 0.0, 0.0, 1.0])  # x y z qx qy qz qw
        self.opening = 0.08

    def ee_poses(self):
        """Where each end effector is now: one row per arm."""
        return self.pose[None].copy()

    def step(self, targets, grippers):
        """Move towards the targets. A real backend runs IK and steps its physics here."""
        target = np.asarray(targets, dtype=float)[0]
        self.pose[:3] += 0.25 * (target[:3] - self.pose[:3])
        current = R.from_quat(self.pose[3:])
        error = R.from_quat(target[3:]) * current.inv()
        self.pose[3:] = (R.from_rotvec(0.25 * error.as_rotvec()) * current).as_quat()
        self.opening = 0.08 * (1.0 - float(grippers[0]))  # 0 is open, 1 is closed

    def geometry(self):
        """What to draw. Shapes are in their own local frames and never change."""
        return [
            Geom("floor", *meshes.plane(1.0, 1.0), color=(150, 155, 165)),
            Geom("palm", *meshes.box(0.02, 0.06, 0.01), color=(80, 140, 220), is_robot=True),
            Geom("finger_a", *meshes.box(0.01, 0.005, 0.03), color=(40, 40, 40), is_robot=True),
            Geom("finger_b", *meshes.box(0.01, 0.005, 0.03), color=(40, 40, 40), is_robot=True),
        ]

    def geometry_poses(self):
        """Where each shape is now, in the same order as geometry()."""
        rotation = R.from_quat(self.pose[3:])
        poses = np.tile([0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0], (4, 1))
        poses[1] = self.pose
        for row, side in ((2, 1.0), (3, -1.0)):
            offset = [0.0, side * (self.opening / 2 + 0.005), 0.04]
            poses[row, :3] = self.pose[:3] + rotation.apply(offset)
            poses[row, 3:] = self.pose[3:]
        return poses


def main(max_steps=None, port=8080):
    backend = FloatingGripper()
    viewer = ViserViewer(port=port)
    device = GizmoDevice(viewer)
    try:
        TeleopLoop(backend, device, [viewer]).run(max_steps=max_steps)
    finally:
        device.close()
        viewer.close()
    return backend


if __name__ == "__main__":
    main()

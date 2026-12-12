"""Teleoperate your own MuJoCo model from Python.

    python examples/custom_mujoco_robot.py

This loads one YAM arm from its stock Menagerie scene. Swap in your own MJCF
path, end-effector name and gripper actuator. Open http://localhost:8080.
"""
from simteleop import TeleopLoop
from simteleop.assets import menagerie
from simteleop.backends.mujoco_backend import ArmSpec, MujocoBackend
from simteleop.devices.gizmo import GizmoDevice
from simteleop.viewers import ViserViewer


def main(max_steps=None, port=8080):
    model = menagerie("i2rt_yam") / "i2rt_yam" / "scene.xml"  # any MJCF file works here
    arm = ArmSpec(
        name="right",
        ee="grasp_site",                  # a site or body on the last link
        gripper_actuators=("gripper",),   # leave empty for an arm without a gripper
        gripper_open=0.041,               # actuator control value when open
        gripper_closed=0.0,               # ... and when closed
    )
    backend = MujocoBackend(model, [arm])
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

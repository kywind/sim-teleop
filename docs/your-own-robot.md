# Your own robot

Any MuJoCo model (MJCF) with an actuated arm can be teleoperated, either from the command line or from Python.

## Model requirements

* An end-effector frame: a site or a body on the last link. The hand controllers move this frame.
* Actuators on the arm joints. Position actuators are preferred. With torque (motor) actuators, the backend runs its own PD loop with gravity compensation.
* Optionally, a gripper actuator with a single control value.

The arm joints are detected automatically. They are the actuated hinge and slide joints between the end-effector frame and the world.

## Command line

The following command runs a single YAM arm from its original scene file, controlled with the Quest. Replace the path and names as needed. Omitting `--device quest` selects the mouse interface, which is convenient for checking a model.

```bash
uv run simteleop --sim mujoco --device quest \
    --model simteleop/assets/mujoco_menagerie/i2rt_yam/scene.xml \
    --ee grasp_site \
    --gripper-actuator gripper
```

In this model `grasp_site` lies on the wrist axis, 44 mm beside the fingertip pads, so a small part centred on it is not between the fingers. The built-in `bimanual_yam` robot uses a tool point between the pads instead, defined as `YAM_PINCH_POS` in `simteleop/scene.py`.

| Option | Meaning |
|---|---|
| `--model` | path to the MJCF file |
| `--ee` | name of the end-effector site or body; give it twice for two arms, left first |
| `--gripper-actuator` | name of the gripper actuator; give it once per arm |
| `--gripper-open`, `--gripper-closed` | control values for the open and closed gripper; by default the upper end of the control range is open |

If the gripper opens when it should close, swap the two values, for example `--gripper-open 0 --gripper-closed 255`.

If the model defines a keyframe, the first keyframe is used as the initial pose. Otherwise the arm starts at its zero configuration, which is often singular. Adding a `home` keyframe to the model is recommended.

## Python

`examples/custom_mujoco_robot.py` contains the same setup as a script:

```python
from simteleop import TeleopLoop
from simteleop.backends.mujoco_backend import ArmSpec, MujocoBackend
from simteleop.devices.gizmo import GizmoDevice
from simteleop.viewers import ViserViewer

arm = ArmSpec(
    name="right",
    ee="grasp_site",                  # a site or body on the last link
    gripper_actuators=("gripper",),   # leave empty for an arm without a gripper
    gripper_open=0.041,               # actuator control value when open
    gripper_closed=0.0,               # ... and when closed
)
backend = MujocoBackend("path/to/robot.xml", [arm])
viewer = ViserViewer(port=8080)
TeleopLoop(backend, GizmoDevice(viewer), [viewer]).run()
```

For two arms, pass two `ArmSpec` objects named `"left"` and `"right"`.

| Class | Option | Default | Meaning |
|---|---|---|---|
| `ArmSpec` | `joints` | detected | arm joint names, from base to tip |
| `ArmSpec` | `home` | first keyframe | initial pose as `{joint name: position}` |
| `MujocoBackend` | `control_dt` | 0.02 | control period in seconds |
| `MujocoBackend` | `show` | `"visual"` | `"visual"`, `"collision"` or `"all"` |
| `MujocoBackend` | `max_joint_velocity` | 3.0 | limit on the commanded joint speed (rad/s) |
| `MujocoBackend` | `gravity_compensation` | `True` | add gravity feedforward to the position commands |
| `TeleopLoop` | `scale` | 1.0 | ratio of robot motion to hand motion |

The script above uses the mouse interface. To use the Quest, replace the device and viewer:

```python
from simteleop.devices.webxr import WebXRBridge

bridge = WebXRBridge(port=8090)            # acts as both device and viewer
TeleopLoop(backend, bridge, [bridge]).run()
```

## Newton models

`simteleop/backends/newton_backend.py` accepts a `newton.ModelBuilder` and a list of `NewtonArm` objects. The functions `_franka_robotiq` and `_bimanual_yam` in that file show how to import an MJCF and select the arm joints, and `add_task` shows how objects are added.

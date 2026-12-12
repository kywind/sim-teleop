# Adding a simulator

A simulator is connected through a single class. The devices, the clutch, the control loop and the viewers work with any class that implements this interface.

## Interface

```python
class SimBackend:
    dt: float                        # seconds advanced by one step()
    arm_names: tuple[str, ...]       # ("right",) or ("left", "right")

    def reset(self): ...             # restore the initial state
    def ee_poses(self): ...          # (num_arms, 7) current end-effector poses
    def step(self, targets, grippers): ...
    def geometry(self): ...          # list[Geom]: shapes in their local frames
    def geometry_poses(self): ...    # (N, 7): current world pose of each shape
```

Conventions:

* A pose is `[x, y, z, qx, qy, qz, qw]` in the world frame, with +Z up and lengths in metres. Note the quaternion order; some simulators store `w` first.
* `targets` contains one pose per arm. `grippers` contains one value per arm, from 0 (open) to 1 (closed).
* `geometry()` is called once after `reset()`. `geometry_poses()` is called every step and must return the shapes in the same order.

## Example

`examples/minimal_backend.py` implements the interface without any physics: a floating gripper that moves towards its target.

```bash
python examples/minimal_backend.py
```

The file is about sixty lines and can be used as a template.

## Implementation order

The methods can be implemented and checked one at a time. The mouse interface (`--device gizmo`) is the quickest way to check each step in a browser; the headset can be used once all four work.

1. `geometry()` and `geometry_poses()`. Export each shape as a triangle mesh in its local frame and return its world pose every step. `simteleop.meshes` provides boxes, spheres, capsules, cylinders and planes. Expected result: the scene is displayed correctly and is static.
2. `ee_poses()`. Return the tool frame of each arm. Expected result: the target gizmo appears at the gripper.
3. `step()`. Convert the targets into joint commands and advance the physics by `dt`. Expected result: the arm follows the target and comes to rest on it.
4. `reset()`. Expected result: "Reset scene" restores the robot and all objects.

Recommendations for `step()`, based on the existing backends:

* Use the simulator's own Cartesian controller if it has one. Newton provides a differential IK controller. The MuJoCo backend uses a short damped least-squares loop.
* Run the IK on a kinematic copy of the joint state and not on the simulated joints. Otherwise the tracking error of the simulated arm feeds back into the command, and the arm sags or oscillates.
* Use differential IK in preference to a global IK solver. Near joint limits a global solver can switch to a different joint configuration, which causes large arm motions.
* Limit the commanded joint speed so that a step change of the target produces a smooth motion.
* Compensate gravity, as a real arm controller does. Without it a loaded arm settles below its target.

## Tasks

Tasks are simulator-independent lists of bodies defined in `simteleop/tasks.py` (see [Tasks](tasks.md)). To support them, a backend needs:

* A function that creates each `Body` in the simulator at `robot.origin + body.pos`. `add_task` in `backends/mujoco_scenes.py` is an example of about forty lines. Bodies marked `concave` need a collider that preserves holes and threads, typically a signed distance field.
* The attributes `task` and `origin`, and a method `body_poses()` that returns the world pose of each task body by name. The control loop uses these to report progress and completion.
* Optionally `set_body_pose(name, pose)`, which the task tests use to position parts.

## Command line

Add a function `make(robot, task, **kwargs)` that returns the backend. Then add a branch for it in `make_backend` and add its name to `SIMS`, both in `simteleop/cli.py`.

## Tests

`tests/test_mujoco.py` and `tests/test_tasks.py` contain the tests that the existing backends pass: holding the initial pose, grasping and lifting a cube, resetting, and completing the physical part of each task. `tests/conftest.py` contains a simulator-free backend for testing devices.

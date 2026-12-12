# Robots and simulators

## Scene layout

Each session consists of a table 0.75 m high, a robot mounted on it, and a task placed in front of the robot. All simulators build the scene from the same definitions in `simteleop/scene.py` and `simteleop/tasks.py`. Differences observed between simulators are therefore due to the physics and not to the layout.

| | `franka_robotiq` | `bimanual_yam` |
|---|---|---|
| Robot | Franka FR3, 7 joints | two I2RT YAM arms, 6 joints each |
| Gripper | Robotiq 2F-85 | YAM parallel gripper |
| Arm names | `right` | `left`, `right` |
| Initial pose | gripper pointing down | grippers pointing forward |
| Task origin | 0.50 m in front of the base | 0.36 m in front of the bases, centred between the arms |
| Controllers | right | left and right |

The world frame has +Z up and +X pointing forward from the robot base. Lengths are in metres. The tasks are described in [Tasks](tasks.md).

## Visual and collision shapes

```bash
uv run simteleop --device quest --show visual       # default
uv run simteleop --device quest --show collision
```

| Visual | Collision |
|---|---|
| ![visual](images/franka_robotiq.jpg) | ![collision](images/collision.jpg) |

`--show visual` displays the visual meshes of the robot. `--show collision` displays the shapes used for contact computation. The collision view is the appropriate one for examining contacts, since visual and collision geometry do not coincide exactly. It also contains about a tenth of the geometry, so a headset draws it faster. In the headset, Y on the left controller switches between the two views.

## Gains and contact settings

The Franka's joint gains are set in `simteleop/scene.py` (`FR3_KP`, `FR3_KV`). They are the joint-space equivalent, at the home pose, of a hybrid joint and Cartesian impedance controller as run on a real FR3, and are about a tenth of the position gains in the Menagerie model. With these gains the tool lags a fast target by about 1 cm and settles to within 1 to 2 mm.

The YAM finger drive uses a gain of 1000 N/m, a damping of 300 N s/m and a limit of 50 N per pad (`YAM_GRIP_KP`, `YAM_GRIP_KV`, `YAM_GRIP_FORCE`). The gain of 100 N/m in `yam.xml` holds a 12 mm part with about 0.6 N, which is not enough to carry it. The chosen values squeeze the task parts with 7 to 12 N. A stiffer or less damped drive closes faster and penetrates a part by several millimetres when the gripper snaps shut.

The gears weigh 6 to 18 g. MuJoCo's default contact softness scales with the mass of the bodies in contact, so the gear task sets a stiffer contact impedance on the gears and their base. In MuJoCo the three shafts of the base also collide as cylinders, in addition to the mesh. The two mounted gears also use extra contact damping, which keeps the light small gear from rattling on its shaft under the stiff contact.

The nut and bolt use a contact time constant of 12 ms in MuJoCo instead of the default 20 ms. With the default the nut sinks one thread under its own weight and a push can slip it further down. Below about 8 ms the thread no longer catches when the nut is turned.

## Simulators

| | MuJoCo | Newton |
|---|---|---|
| Option | `--sim mujoco` | `--sim newton` |
| Robots | both | both |
| Tasks | all | all; `gear`, `peg` and `nut` require an NVIDIA GPU |
| Physics | MuJoCo | Newton with its MuJoCo solver |
| Concave contacts | SDF geoms | Newton collision pipeline with mesh SDFs |
| Arm controller | damped least-squares IK driving the model's actuators | Newton `ControllerDifferentialIK` |
| Control rate | 50 Hz | 50 Hz |
| Status | tested | tested |

MuJoCo runs on CPU and is the default.

Newton uses the GPU when Warp detects a CUDA device, and in that case replays a captured graph of the physics step. Without a GPU it runs the cube task on CPU and reports an error for the tasks that need mesh SDFs. The Warp build that uv installs is described in [Tasks](tasks.md).

## Comparing simulators

Some behaviours that are useful to compare between simulators:

* Grasp stability. In our tests the YAM gripper in Newton holds a cube when lifted at 5 cm/s but drops it when the target jumps by 20 cm in one step. In MuJoCo the cube is held in both cases.
* Gear meshing. See [Tasks](tasks.md) for how each simulator handles a gear lowered with its teeth misaligned.
* Thread engagement. See [Tasks](tasks.md) for how far the nut settles on the bolt before the thread supports it.
* Tracking lag between the target and the gripper during fast motions.

## Architecture

```
device.read() -> Clutch -> backend.step(targets, grippers) -> viewers.update(poses)
```

* A device reads the operator's input. Quest controllers provide hand poses. The mouse interface provides end-effector targets directly.
* The clutch converts hand poses into end-effector targets. When a grip is pressed, the current hand pose is associated with the current gripper pose, and subsequent hand motion is applied relative to it. Pressing the grip therefore does not move the robot.
* A backend wraps one simulator. It tracks the targets with inverse kinematics and advances the physics.
* A viewer displays the result in the headset, in a browser tab, or both (`--device quest --monitor`).

Two behaviours of the control loop should be noted:

* After a reset, or when controller data stops arriving, the grip has to be released once before the arm follows the hand again.
* If the simulation state contains invalid values, the loop pauses and stops updating the viewers until the scene is reset.

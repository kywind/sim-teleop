# Tasks

A task defines the objects on the table and a goal. Tasks are independent of the robot, and any `--robot` can be combined with any `--task`.

```bash
uv run simteleop --device quest --robot franka_robotiq --task gear
uv run --extra newton simteleop --device quest --robot bimanual_yam --task nut --sim newton
```

| Task | Objects | Goal | Completion criterion |
|---|---|---|---|
| `cube` (default) | two 4 cm cubes of 50 g | stack the red cube on the blue cube | red cube centred on the blue cube within 15 mm and one cube height above it |
| `gear` | gear base with three shafts; large and small gears mounted; medium gear on the board | place the medium gear on the middle shaft | gear axis within 2.5 mm of the shaft, within 1 mm of the seated height, tilt below 2 degrees |
| `peg` | 12 mm x 50 mm steel peg and a socket with a 13 mm hole | insert the peg into the socket | peg within 1.5 mm of the hole axis, inserted at least 22 mm, tilt below 3 degrees |
| `nut` | M16 nut and an upright M16 bolt | place the nut on the bolt and screw it down two turns | nut on the bolt axis and 4 mm (two turns) below the height at which the thread first supports it |

| `gear` | `peg` | `nut` |
|---|---|---|
| ![gear](images/task_gear.jpg) | ![peg](images/task_peg.jpg) | ![nut](images/task_nut.jpg) |

The terminal prints `Task complete` when the criterion is met. With `--monitor`, or with the mouse interface, the browser panel also shows the current progress, for example `nut 0.3 mm off the bolt axis, 1.4 of 2 turns on`.

The gear, peg and nut tasks model a physical bench setup: a 300 mm optical breadboard with a NIST-style gear kit, a 3D-printed peg socket, and a commercial M16 bolt and nut. Masses are measured values. The layout, friction coefficients and meshes were taken from a real-to-sim project, so that a simulated session can be compared with the same task on the physical parts.

## Simulator support

| | `cube` | `gear` | `peg` | `nut` |
|---|---|---|---|---|
| MuJoCo | yes | yes | yes | yes |
| Newton | yes (CPU or GPU) | GPU only | GPU only | GPU only |

The gear bore, the socket hole and the threads are concave. A simulator that replaces meshes by their convex hulls would fill them in, so these tasks use signed distance fields (SDF) for contact:

* MuJoCo: the task meshes use the SDF geom type. The simulation runs on CPU and takes 4 to 15 ms of computation per 20 ms control step for these tasks.
* Newton: the Newton collision pipeline is used with mesh SDFs, which Newton builds only on a CUDA device. On an RTX 4090 a control step takes 5 to 8 ms.

Warp's default build needs an NVIDIA driver with CUDA 13 (580 or newer). `uv sync --extra newton` therefore installs Warp's CUDA 12 build on Linux x86_64, which also runs on older drivers. With pip, install that build by hand from https://github.com/NVIDIA/warp/releases if Warp reports an insufficient driver version.

## Differences between simulators

The following differences were observed while implementing the tasks.

| | MuJoCo | Newton |
|---|---|---|
| Gear teeth | The medium gear slides onto its shaft at any rotation angle. The teeth of the neighbouring gears do not block it. | The gear seats only at angles where its teeth fit between those of the neighbours. Otherwise it rests on top of them. |
| Nut placed on the bolt | Settles about one thread pitch lower before the thread supports it. | Stops where the thread begins. |
| Turning the nut | The nut advances along the thread, slightly slower than the pitch implies. | The nut advances along the thread. |
| Peg geometry | Collided as a plain cylinder without chamfers, because a mesh inside an SDF hole is very slow in MuJoCo. | Collided as the chamfered mesh. |
| Fast drops | No problem observed. | A 10 g gear dropped from 12 mm passed through the 5 mm base plate at some rotation angles. |

## Task definition

Tasks are defined in `simteleop/tasks.py`. A task is a list of bodies given in the task frame. The origin of the task frame is on the table top in front of the robot, with +X pointing away from the robot and +Z up.

```python
peg = Task(
    "peg", "12 mm steel peg, 50 mm long, lying on the board next to a socket with a 13 mm hole",
    "stand the peg up and insert it into the socket",
    bodies=(
        Body("breadboard", (0.0375, 0.0, 0.00635), size=(0.3, 0.3, 0.0127), static=True),
        Body("socket", (0.025, -0.0125, 0.0157), mesh="peg/socket_12mm_imperial_cad.stl", static=True, concave=True),
        Body("peg", (0.025, 0.0595, 0.0187), quat, mesh="peg/rgocg12_50_c05.stl", density=7850.0, cylinder=(0.006, 0.05)),
    ),
    check=_check_peg,
)
```

| `Body` field | Meaning |
|---|---|
| `pos`, `quat` | initial pose in the task frame (xyzw quaternion) |
| `size` or `mesh` | full extents of a box, or a mesh file under `simteleop/assets/tasks/` |
| `static` | the body is fixed to the world |
| `mass` or `density` | required for moving bodies |
| `friction` | sliding friction coefficient |
| `concave` | the mesh has a hole or thread that must be preserved; an SDF is used for contact |
| `sdf_resolution` | number of voxels along the longest side of the SDF (512 for the threads) |
| `cylinder` | an equivalent cylinder that a simulator may use for contact instead of the mesh |

`check(poses)` receives the current pose of each body by name, in the task frame, and returns `(done, progress text)`.

The position of the task frame is a property of the robot and is defined in `simteleop/scene.py`: 0.5 m in front of the Franka, and 0.36 m in front of the two YAM arms, centred between them.

## Adding a task

1. Place any meshes under `simteleop/assets/tasks/<name>/`, in metres, and record their origin.
2. Add a `Task` to `simteleop/tasks.py` and to the `TASKS` dictionary at the end of the file.
3. Run it with `uv run simteleop --task <name>`. The MuJoCo and Newton backends build the task from this description without further changes.
4. Add a test following `tests/test_tasks.py`.

In Python, `backend.body_poses()` returns the world pose of each task body, `backend.set_body_pose(name, pose)` moves a body, and `backend.task_status()` evaluates the completion criterion.

## Limitations

The tests position each part close to its goal and verify that the physics completes the motion: the gear slides down its shaft, the peg drops into the hole, and the nut advances along the thread when turned and remains in place otherwise. Grasping a gear, a peg or a nut with the simulated grippers has not been tested, either by teleoperation or by script. The friction values were tuned for a different gripper, so they may need adjustment for the Robotiq and YAM fingers.

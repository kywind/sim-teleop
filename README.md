# simteleop

simteleop is a tool for teleoperating simulated robot arms with Meta Quest controllers. It supports several physics simulators through one interface, so the same task can be carried out in each simulator and the results compared.

The operator wears the headset and sees the scene either in VR or in passthrough, with the simulated robot placed in the room. The headset runs a web page in the Quest Browser, and no app is installed on it. A mouse-based interface is provided for use without a headset.

| Franka FR3 with Robotiq 2F-85 | Two I2RT YAM arms |
|---|---|
| ![Franka scene](docs/images/franka_robotiq.jpg) | ![YAM scene](docs/images/bimanual_yam.jpg) |

## Features

* Teleoperation of one or two arms with Quest controllers, with clutching.
* VR and passthrough display in the headset.
* Two robots: a Franka FR3 with a Robotiq 2F-85 gripper, and a pair of I2RT YAM arms.
* Four tasks: cube stacking, gear assembly, peg insertion and nut threading. Any task can be combined with either robot.
* MuJoCo and Newton backends.
* Robot models, task meshes and the headset page are included in the repository. Nothing is downloaded at run time.

## Installation

Installation uses [uv](https://docs.astral.sh/uv/), which also provides Python.

```bash
git clone <this repo> && cd sim-teleop
uv sync                                 # MuJoCo and the viewer
uv sync --extra newton                  # adds Newton (optional, Python 3.11 or newer)
```

Commands are run with `uv run`. With Newton installed, write `uv run --extra newton`, so that uv keeps Newton in the environment.

Teleoperation with a Quest also requires `adb` on the computer and developer mode on the headset. See [Connecting a Meta Quest](docs/quest.md).

## Usage

Connect the headset by USB and start the simulation:

```bash
uv run simteleop --device quest --show collision
```

The program forwards port 8090 to the headset with `adb` and opens the page in the Quest Browser. Put on the headset and select ENTER VR or ENTER SEE-THROUGH. Hold the right grip to move the arm, and squeeze the trigger to close the gripper. [Getting started](docs/getting-started.md) describes a first session step by step.

Without a headset, omit `--device quest` and open `http://localhost:8080` in a desktop browser. The arm is then controlled by dragging a target with the mouse. See [Without a headset](docs/no-headset.md).

## Options

| Option | Values | Default |
|---|---|---|
| `--device` | `quest`: Quest controllers, scene shown in the headset. `gizmo`: mouse, scene shown in a browser tab. | `gizmo` |
| `--robot` | `franka_robotiq`, `bimanual_yam` | `franka_robotiq` |
| `--task` | `cube`, `gear`, `peg`, `nut` | `cube` |
| `--sim` | `mujoco`, `newton` | `mujoco` |
| `--show` | `visual`, `collision`, `all` | `visual` |
| `--monitor` | with `--device quest`, also serve the browser view | off |
| `--no-open` | with `--device quest`, do not forward the port or open the page on the headset | off |
| `--scale` | ratio of robot motion to hand motion | 1.0 |

The tasks:

| Task | Goal |
|---|---|
| `cube` | stack the red cube on the blue cube |
| `gear` | place the medium gear on its shaft, between two mounted gears |
| `peg` | insert a 12 mm peg into its socket |
| `nut` | place an M16 nut on a bolt and screw it down two turns |

| `gear` | `peg` | `nut` |
|---|---|---|
| ![gear](docs/images/task_gear.jpg) | ![peg](docs/images/task_peg.jpg) | ![nut](docs/images/task_nut.jpg) |

Simulator support:

| Simulator | Robots | Tasks | Notes |
|---|---|---|---|
| MuJoCo | both | all | runs on CPU |
| Newton | both | all | `gear`, `peg` and `nut` require an NVIDIA GPU |

Examples:

```bash
uv run simteleop --device quest --robot bimanual_yam
uv run simteleop --device quest --task peg
uv run --extra newton simteleop --device quest --task nut --sim newton
uv run simteleop --device quest --task gear --monitor
```

`--show collision` displays the collision shapes used by the physics instead of the visual meshes. In the headset, Y on the left controller switches between the two at any time, and `--show` selects the first view. Run `uv run simteleop --help` for the full list of options.

## Documentation

* [Getting started](docs/getting-started.md): a first session with the headset.
* [Connecting a Meta Quest](docs/quest.md): headset setup, controls and troubleshooting.
* [Tasks](docs/tasks.md): task definitions, completion criteria and differences between simulators.
* [Robots and simulators](docs/scenes-and-simulators.md): scene layout, display options and backend details.
* [Your own robot](docs/your-own-robot.md): using a custom MuJoCo model.
* [Adding a simulator](docs/adding-a-simulator.md): the backend interface.
* [Without a headset](docs/no-headset.md): the mouse interface.

## Status

Covered by automated tests:

* The clutch and the teleoperation loop, with a stand-in simulator.
* The data exchange between the headset page and the program, with simulated controller input.
* Every robot and task combination builds, remains stable and resets in MuJoCo.
* The Franka grasps and lifts a cube in MuJoCo.
* The peg drops into its socket in MuJoCo when the test positions it above the hole.

Checked during development with a script, without a test in the suite:

* Every combination of simulator, robot and task (16 in total) on an RTX 4090: the scene stays still when idle and resets, the arms follow a target, the task physics works (the red cube stays on the blue one, the gear seats on its shaft, the peg drops into its socket, the nut advances when turned), and the gripper grasps and lifts the task's part.
* Each combination starts from the command line and runs at 50 Hz.
* The headset page and the browser view load and display the scene in desktop Chrome.
* The two scripts in `examples/` run.

Not yet verified:

* Operation on a physical headset.
* Completing the gear, peg or nut task by teleoperation.

To run the tests, which take a few seconds: `uv run pytest`.

## Third-party material

The repository includes robot models from MuJoCo Menagerie, task meshes, and three.js. Sources and licenses are listed in [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).

| Content | Location |
|---|---|
| Robot models | `simteleop/assets/mujoco_menagerie/` |
| Task meshes | `simteleop/assets/tasks/` |
| three.js | `simteleop/devices/webxr/vendor/` |

## License

The code is released under the MIT License. Bundled third-party material keeps its own license. The gear meshes in `simteleop/assets/tasks/gear/` are derived from NVIDIA IndustRealKit and are under the NVIDIA License, which permits research and evaluation use only.

# Getting started

This guide covers a first teleoperation session with a Meta Quest: installing the package, connecting the headset, and stacking two cubes. For use without a headset, see [Without a headset](no-headset.md).

## Requirements

* A Meta Quest with both controllers and a USB-C data cable. Development was done with a Quest 3S.
* A computer with Python 3.10 or newer. The MuJoCo backend does not need a GPU.
* `adb` on the computer (Ubuntu: `sudo apt install android-tools-adb`; macOS: `brew install android-platform-tools`).

No app is installed on the headset. It opens a web page served by this package.

## 1. Install

```bash
git clone <this repo> && cd sim-teleop
uv sync
```

## 2. Prepare the headset

This step is needed once per headset. Enable developer mode, connect the headset by USB, and accept the USB debugging prompt shown inside it. The details are in [Connecting a Meta Quest](quest.md). The headset is ready when it appears in the device list:

```bash
adb devices
# List of devices attached
# 1WMHH000X00000    device
```

## 3. Start the simulation

```bash
uv run simteleop --device quest --show collision
```

This starts the Franka robot with the cube task. With the headset connected by USB, the program also forwards port 8090 to it (`adb reverse`) and opens the page in the Quest Browser. If the cable is unplugged or the headset restarts, start the program again.

## 4. Open the scene in the headset

Put on the headset. The Quest Browser shows the page `http://localhost:8090`; if it does not, open that address manually. Two buttons appear at the bottom of the page:

| Button | Display |
|---|---|
| ENTER VR | the simulated scene only |
| ENTER SEE-THROUGH | the room as seen by the headset cameras, with the simulated robot and table placed in it |

The robot base is placed 0.4 m in front of the operator. To move the scene, hold the left grip and move the left hand.

## 5. Move the arm

1. Hold the right grip. The gripper follows the hand, starting from its current position.
2. Release the grip to stop. Move the hand to a comfortable position and grip again to continue. Large motions are made in several strokes this way.
3. While holding the grip, squeeze the trigger to close the gripper. Release the trigger to open it.

## 6. Stack the cubes

The goal of the cube task is to place the red cube on the blue cube.

1. Position the gripper above the red cube and lower it until the fingers are on either side of the cube.
2. Squeeze the trigger and lift.
3. Move the cube above the blue cube, lower it until it rests on top, and release the trigger.

The terminal prints `Task complete` when the goal is reached. Press X on the left controller to reset the scene. After a reset, release the grip once before moving again.

## 7. Two arms

Stop the program with Ctrl+C and start the bimanual robot:

```bash
uv run simteleop --robot bimanual_yam --device quest --show collision
```

Reload the page in the headset. Each controller drives the arm on its side. Because the left grip now controls the left arm, the scene is moved by holding the left stick down instead.

## 8. Other tasks

```bash
uv run simteleop --task peg --device quest --show collision
```

The `gear`, `peg` and `nut` tasks are selected the same way. Each is described in [Tasks](tasks.md).

## 9. Other simulators

```bash
uv sync --extra newton
uv run --extra newton simteleop --sim newton --device quest --show collision
```

The scene and controls are the same; Newton computes the physics. The first start is slower because Newton compiles its kernels. In Newton the cube task runs on CPU, and the gear, peg and nut tasks require an NVIDIA GPU. See [Robots and simulators](scenes-and-simulators.md) for details.

## Additional options

* `--monitor` also serves the scene to a desktop browser at `http://localhost:8080`. The page shows task progress and a reset button.
* Y on the left controller switches between the visual meshes and the collision shapes.
* `--scale 0.5` makes the robot move half as far as the hand, which helps with fine positioning.

## Troubleshooting

Headset and connection problems are covered in [Connecting a Meta Quest](quest.md). Problems with the simulation:

| Symptom | Action |
|---|---|
| `No module named 'mujoco'` (or `viser`, `newton`) | Run `uv sync` again, or `uv sync --extra newton` for Newton, and start the program with `uv run`. |
| The arm stops short of the hand | The target is out of reach or beyond a joint limit. Release the grip, reposition the hand and grip again. |
| The terminal prints "Invalid simulation state: paused" | The simulation became unstable. Reset the scene with X on the left controller. |
| The update rate printed in the terminal is well below the target | The computer cannot run the simulation in real time. Close other programs. |

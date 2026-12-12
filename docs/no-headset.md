# Without a headset

simteleop is designed for Meta Quest controllers (see [Getting started](getting-started.md)). When no headset is available, the arm can be controlled with a mouse instead. A browser tab shows the scene, and the operator drags a target for each gripper. This interface is slower than a hand controller, but it only requires a browser, which makes it useful for checking a scene or working on a remote machine.

## 1. Install

```bash
git clone <this repo> && cd sim-teleop
uv sync
```

## 2. Start the simulation

```bash
uv run simteleop
```

The terminal prints the address of the viewer:

```
[simteleop] Viewer: http://localhost:8080
```

Every ten seconds the program reports its update rate, for example `49.8 updates/s (target 50)`. A rate well below the target means the computer cannot run the simulation in real time.

## 3. Open the viewer

Open `http://localhost:8080` in a browser. The page shows a Franka arm on a table with a red and a blue cube.

If the simulation runs on another machine, forward the port first:

```bash
ssh -L 8080:localhost:8080 <user>@<host>
```

Camera controls:

| Mouse | Camera |
|---|---|
| left drag | orbit |
| right drag | pan |
| scroll | zoom |

## 4. Move the arm

A gizmo with arrows and rings is shown at the gripper. It is the target that the arm follows.

| Drag | Effect on the target |
|---|---|
| an arrow | translation along that axis |
| a square between two arrows | translation in that plane |
| a ring | rotation about that axis |

The commanded joint speed is limited, so a large jump of the target results in a smooth motion. If the target is out of reach, the arm moves as close as it can.

## 5. Stack the cubes

The goal of the cube task is to place the red cube on the blue cube. The panel at the top right of the page shows the progress, for example `red cube 240 mm off the blue one, +0 mm up`.

1. Drag the gizmo until the gripper is above the red cube.
2. Lower it until the fingers are on either side of the cube.
3. In the panel, open "Grippers" and move the slider from 0 (open) to 1 (closed).
4. Raise the gizmo, move the cube above the blue cube, and lower it until it rests on top.
5. Move the slider back to 0. The panel shows `DONE` and the terminal prints `Task complete`.

The "Reset scene" button in the panel restores the robot and the cubes.

## 6. Two arms

```bash
uv run simteleop --robot bimanual_yam
```

The page shows two gizmos and two sliders, named `left` and `right`. The YAM grippers point forward at the start. To grasp from above, rotate the target with a ring first.

## 7. Other tasks

```bash
uv run simteleop --task peg
```

The `gear`, `peg` and `nut` tasks are selected the same way. Each is described in [Tasks](tasks.md).

## 8. Other simulators

```bash
uv sync --extra newton
uv run --extra newton simteleop --sim newton
```

The scene and controls are the same; Newton computes the physics. The first start is slower because Newton compiles its kernels. In Newton the cube task runs on CPU, and the gear, peg and nut tasks require an NVIDIA GPU. See [Robots and simulators](scenes-and-simulators.md) for details.

## Troubleshooting

| Symptom | Action |
|---|---|
| `No module named 'mujoco'` (or `viser`, `newton`) | Run `uv sync` again, or `uv sync --extra newton` for Newton, and start the program with `uv run`. |
| The browser cannot connect | Check that the program is still running and that the port matches. On a remote machine, forward the port. |
| The page reports that WebGL is unavailable | The browser has no working graphics acceleration. Restart the browser or use another one. |
| Port 8080 is in use | Choose another port: `uv run simteleop --port 8081`. |
| The arm stops short of the target | The target is out of reach or beyond a joint limit. Move it closer. |
| The terminal prints "Invalid simulation state: paused" | The simulation became unstable. Press "Reset scene". |
| The update rate is well below the target | The computer cannot run the simulation in real time. Close other programs or use `--show collision`. |

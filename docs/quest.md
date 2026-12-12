# Connecting a Meta Quest

This page describes how to set up the headset, the two display modes, the controls, and common connection problems. For a step-by-step first session, see [Getting started](getting-started.md).

With `--device quest`, the headset shows the scene through a WebXR page opened in the Quest Browser. No app is installed on the headset. The page and its JavaScript are served by this package, so the headset does not need internet access.

## One-time setup

1. Install `adb` on the computer that runs the simulator.
   Ubuntu: `sudo apt install android-tools-adb`. macOS: `brew install android-platform-tools`.
2. Enable developer mode on the headset. In the Meta Horizon phone app, select Devices, choose the headset, then Headset settings, then Developer mode. Meta requires a developer organization on the account, which is free to create: https://developer.oculus.com/manage/organizations/create/
3. Connect the headset to the computer with a USB-C data cable and put it on. Accept the "Allow USB debugging" prompt and select "Always allow from this computer".
4. Check the connection:

   ```bash
   adb devices
   # List of devices attached
   # 1WMHH000X00000    device
   ```

   A status of `unauthorized` or `no permissions` means the prompt in the headset has not been accepted.

## Starting a session

```bash
uv run simteleop --robot bimanual_yam --task peg --device quest --show collision
```

On start, the program runs `adb reverse tcp:8090 tcp:8090`, which forwards port 8090 from the headset to the computer over the cable, and opens `http://localhost:8090` in the Quest Browser. Each start opens a new browser tab. An immersive session cannot be started automatically, so the display mode still has to be selected on the page.

With `--no-open`, or when the automatic step fails, do it manually:

```bash
adb reverse tcp:8090 tcp:8090
```

Then open `http://localhost:8090` in the Quest Browser.

Notes:

* The address must be `localhost`, not the IP address of the computer. WebXR is only available on secure origins, and `localhost` is treated as one.
* The port forward is removed when the cable is unplugged or the headset restarts. Restart the program, or run `adb reverse` again.
* `--show collision` starts the session with the collision shapes instead of the visual meshes. They contain about a tenth of the geometry, which keeps the headset responsive. Y on the left controller switches between the two during a session.
* `--monitor` also serves the scene to a desktop browser at `http://localhost:8080`.
* If the simulator runs on a different machine from the one the headset is connected to, forward the port to the connected machine first (`ssh -L 8090:localhost:8090 <simulation host>`) and run `adb reverse` there.

## Display modes

The page offers two buttons:

| Button | Display |
|---|---|
| ENTER VR | the simulated scene only |
| ENTER SEE-THROUGH | camera passthrough of the room, with the simulated scene placed in it |

In see-through mode the simulated floor is hidden.

When a session starts, the robot base is placed 0.4 m in front of the operator. The scene can be moved with the controls below.

## Controls

| Action | One arm | Two arms |
|---|---|---|
| Move an arm | hold the right grip | hold the grip on the same side |
| Reposition the hand | release the grip, move, grip again | same |
| Close the gripper | right trigger, while holding the grip | trigger on the same side, while holding the grip |
| Reset the scene | left X | left X |
| Move the scene | hold the left grip and move the hand | hold the left stick down and move the hand |
| Switch between visual meshes and collision shapes | left Y | left Y |

An arm follows the hand only while the grip is held. Motion is relative: when the grip is pressed, the arm continues from its current pose. After a reset, or after moving the scene, the grip has to be released once before the arm responds again.

## Troubleshooting

| Symptom | Likely cause |
|---|---|
| `adb devices` lists no device | The cable does not carry data, or developer mode is off. |
| The VR button reads "VR NOT SUPPORTED" | The page was opened by IP address instead of `localhost`, or in a browser other than the Quest Browser. |
| The see-through button is disabled | The headset or browser does not support passthrough for web pages. |
| The page shows "Simulation disconnected" | The port forward was removed, or the simulator has stopped. |
| The arm does not respond after a reset | Expected. Release the grip once and press it again. |
| The display stutters | Press left Y to draw the collision shapes, which are much lighter than the visual meshes. |

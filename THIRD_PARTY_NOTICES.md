# Third-party notices

This repository bundles the following third-party material so that it works from a fresh clone. Each keeps its own license, shipped next to it.

| What | Where | Source | License |
|---|---|---|---|
| Franka FR3 model | `simteleop/assets/mujoco_menagerie/franka_fr3/` | MuJoCo Menagerie, commit `526cc49` | Apache-2.0 (`LICENSE` in the folder) |
| Robotiq 2F-85 model | `simteleop/assets/mujoco_menagerie/robotiq_2f85/` | MuJoCo Menagerie, commit `526cc49` | BSD-2-Clause (`LICENSE` in the folder) |
| I2RT YAM model | `simteleop/assets/mujoco_menagerie/i2rt_yam/` | MuJoCo Menagerie, commit `526cc49` | MIT (`LICENSE` in the folder) |
| Gear base and gears for the `gear` task | `simteleop/assets/tasks/gear/` | simplified from NVIDIA IndustRealKit, https://github.com/NVlabs/industrealkit, commit `0c91cb5` | NVIDIA License: research or evaluation use only (`LICENSE` in the folder) |
| three.js r170 (`three.module.js`, `VRButton.js`) | `simteleop/devices/webxr/vendor/` | https://github.com/mrdoob/three.js | MIT (`LICENSE` in the folder) |

The gear meshes are simplified derivatives of the IndustRealKit meshes and remain under the NVIDIA License. Everything else in the table is unmodified.

The peg, socket, nut and bolt meshes in `simteleop/assets/tasks/` are original to this project; `simteleop/assets/tasks/README.md` records how each was made.

Not bundled: MuJoCo, Newton and viser are installed by the user under their own licenses.

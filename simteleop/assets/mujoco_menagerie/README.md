# Bundled robot models

Unmodified copies of three folders from MuJoCo Menagerie
(https://github.com/google-deepmind/mujoco_menagerie), commit `526cc49` (2026-12-03):

| Folder | Robot | License |
|---|---|---|
| `franka_fr3/` | Franka Research 3 | see `franka_fr3/LICENSE` (Apache-2.0) |
| `robotiq_2f85/` | Robotiq 2F-85 gripper | see `robotiq_2f85/LICENSE` (BSD-2-Clause) |
| `i2rt_yam/` | I2RT YAM arm | see `i2rt_yam/LICENSE` (MIT) |

`simteleop` composes them into its scenes at load time and never edits these files.

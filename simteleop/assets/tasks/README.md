# Task meshes

Collision meshes for the gear, peg and nut tasks. They describe one real bench setup, so that a simulated session can be compared with the same task on the real parts. Units are metres.

| Folder | File | What it is | Origin | License |
|---|---|---|---|---|
| `gear/` | `gear_base_imperial.stl` | base plate with three shafts, imperial mounting holes | simplified from NVIDIA IndustRealKit (see `gear/SOURCE.json`) | NVIDIA License, `gear/LICENSE` |
| `gear/` | `gear_large.stl`, `gear_medium.stl`, `gear_small.stl` | the three gears, with bores and chamfers | simplified from NVIDIA IndustRealKit | NVIDIA License, `gear/LICENSE` |
| `peg/` | `socket_12mm_imperial_cad.stl` | printed socket, 13 mm bore, 34 mm block on a 65 mm flange | own CAD (`peg/source.json`) | MIT, as the repository |
| `peg/` | `rgocg12_50_c05.stl` | steel rod, 12 mm x 50 mm, C0.5 chamfers | generated from catalog dimensions (`peg/rgocg12_50_c05.json`) | MIT, as the repository |
| `nut/` | `bolt_m16_accu_K48_ch45_top12_collision.stl` | M16 x 2 bolt thread with a 45 degree tip chamfer | procedural helical sweep of the thread profile of the purchased part | MIT, as the repository |
| `nut/` | `nut_m16_accu_K48_cs45_open17_collision.stl` | M16 x 2 hex nut, 17 mm chamfered mouths | procedural helical sweep of the thread profile of the purchased part | MIT, as the repository |

The gear files are derivative works of IndustRealKit and stay under the NVIDIA License: they may be used for research or evaluation only, not commercially. `gear/validation.json` records how far the simplified meshes deviate from the kit meshes (under 0.05 mm).

The poses, masses and friction values that go with these meshes are in `simteleop/tasks.py`.

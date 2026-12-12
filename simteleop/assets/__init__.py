"""Locate the robot models bundled with this package.

``mujoco_menagerie/`` holds unmodified copies of three robot folders from
MuJoCo Menagerie (https://github.com/google-deepmind/mujoco_menagerie), each
with its own LICENSE file. Set ``SIMTELEOP_MENAGERIE`` to use another checkout,
for example a newer one.
"""
from __future__ import annotations

import os
from pathlib import Path

ROBOT_DIRS = ("franka_fr3", "robotiq_2f85", "i2rt_yam")
BUNDLED = Path(__file__).parent / "mujoco_menagerie"


def menagerie(*robots: str) -> Path:
    """Return a Menagerie root that contains every directory in ``robots``."""
    robots = robots or ROBOT_DIRS
    override = os.environ.get("SIMTELEOP_MENAGERIE")
    root = Path(override).expanduser() if override else BUNDLED
    missing = [r for r in robots if not (root / r).is_dir()]
    if missing:
        raise FileNotFoundError(f"{root} has no {', '.join(missing)}")
    return root

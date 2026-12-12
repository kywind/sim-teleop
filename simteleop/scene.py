"""The world every simulator builds: a table, a robot, and a task.

* A **robot** (this file) says which arms stand where, and where on the table
  its tasks go.
* A **task** (``simteleop/tasks.py``) lists the objects to manipulate, in a
  frame whose origin is the robot's ``task_origin`` on the table top.

Any robot can be combined with any task. Lengths in metres, +Z up.
"""
from __future__ import annotations

from dataclasses import dataclass

TABLE_HEIGHT = 0.75
TABLE_HALF_SIZE = (0.55, 0.70, TABLE_HEIGHT / 2)
TABLE_CENTER = (0.40, 0.0, TABLE_HEIGHT / 2)

# Menagerie "home" keyframes.
FR3_HOME = (0.0, 0.0, 0.0, -1.57079, 0.0, 1.57079, -0.7853)
YAM_HOME = (0.0, 1.047, 1.047, 0.0, 0.0, 0.0)

# Joint gains of the Franka [N m/rad], [N m s/rad]. They are the joint-space equivalent, at the home pose, of a
# hybrid joint and Cartesian impedance controller as run on a real FR3: Kq = (80, 60, 100, 50, 70, 50, 20) N m/rad
# with Kx = 800 N/m and 30 N m/rad at the tool. The model's own position gains are about ten times stiffer.
FR3_KP = (355.0, 350.0, 375.0, 285.0, 155.0, 140.0, 50.0)
FR3_KV = (25.0, 28.0, 26.0, 23.0, 11.0, 10.0, 4.0)

# Finger drive of the YAM gripper: gain [N/m], damping [N s/m] and force limit [N] (50 N per pad). The gain
# of 100 N/m in yam.xml holds a 12 mm part with 0.6 N, too little to carry it. These values squeeze the task
# parts with 7 to 12 N and close at about 0.1 m/s; a faster drive digs millimetres into a part when it snaps shut.
YAM_GRIP_KP, YAM_GRIP_KV, YAM_GRIP_FORCE = 1000.0, 300.0, 100.0

# Tool point of the YAM gripper, between its fingertip pads: position on ``link_6`` and orientation
# (w, x, y, z). The model's own ``grasp_site`` has this orientation but lies on the wrist axis, 44 mm
# beside the pads, so a part centred on it is not between the fingers.
YAM_PINCH_POS = (0.0, -0.044, 0.1297)
YAM_PINCH_QUAT = (0.7071067811865476, 0.0, 0.0, -0.7071067811865476)


@dataclass(frozen=True)
class Robot:
    name: str
    description: str
    bases: dict  # arm name -> (x, y) of its base on the table top
    task_origin: tuple[float, float]  # (x, y) of the task frame on the table top
    base_height: float = 0.0  # height of the base frame above the table top, for models whose base extends below their origin

    @property
    def arm_names(self) -> tuple[str, ...]:
        return tuple(self.bases)

    def base(self, arm: str) -> tuple[float, float, float]:
        x, y = self.bases[arm]
        return (x, y, TABLE_HEIGHT + self.base_height)

    @property
    def origin(self) -> tuple[float, float, float]:
        """World position of the task frame."""
        return (self.task_origin[0], self.task_origin[1], TABLE_HEIGHT)


ROBOTS = {
    "franka_robotiq": Robot(
        "franka_robotiq", "one Franka FR3 with a Robotiq 2F-85 gripper",
        bases={"right": (0.0, 0.0)}, task_origin=(0.50, 0.0),
    ),
    "bimanual_yam": Robot(
        "bimanual_yam", "two I2RT YAM arms side by side",
        bases={"left": (0.0, 0.30), "right": (0.0, -0.30)}, task_origin=(0.36, 0.0),
        base_height=0.010,  # the YAM base plate reaches 10 mm below the model origin
    ),
}


def robot(name: str) -> Robot:
    if name not in ROBOTS:
        raise ValueError(f"Unknown robot {name!r}; choose from {tuple(ROBOTS)}")
    return ROBOTS[name]

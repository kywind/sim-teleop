"""Simulator-agnostic teleoperation.

Conventions used everywhere in this package:

* World frame: +Z up, metres.
* Pose: ``[x, y, z, qx, qy, qz, qw]`` (xyzw quaternion), float64.
* Gripper command: ``0.0`` fully open, ``1.0`` fully closed.
* A scene has one arm (``("right",)``) or two (``("left", "right")``). Every
  per-arm quantity is an array whose first axis follows ``backend.arm_names``.
"""
from .types import DeviceState, Geom, hands_for
from .backend import SimBackend
from .clutch import Clutch
from . import meshes
from .loop import TeleopLoop

__all__ = ["DeviceState", "Geom", "SimBackend", "Clutch", "TeleopLoop", "hands_for", "meshes"]
__version__ = "0.1.0"

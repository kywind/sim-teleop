from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np


@dataclass
class Geom:
    """One rigid piece of scene geometry, expressed in its own local frame."""

    name: str
    vertices: np.ndarray  # (V, 3) float32
    faces: np.ndarray  # (F, 3) int32
    color: tuple[int, int, int] = (177, 181, 175)
    is_robot: bool = False
    layer: str = "both"  # "visual", "collision" or "both": the display this geom belongs to

    def __post_init__(self):
        self.vertices = np.ascontiguousarray(self.vertices, dtype=np.float32).reshape(-1, 3)
        self.faces = np.ascontiguousarray(self.faces, dtype=np.int32).reshape(-1, 3)
        self.color = tuple(int(c) for c in self.color)


@dataclass
class DeviceState:
    """One reading from an input device, for one arm.

    ``absolute`` devices (a drag gizmo) give the end-effector target directly.
    Relative devices (a hand controller) give the controller pose in a frame
    whose axes are aligned with the simulation world; the loop turns it into a
    target with a :class:`~simteleop.clutch.Clutch` while ``engaged`` is true.
    """

    pose: np.ndarray | None = None  # (7,) xyzw
    gripper: float = 0.0  # 0 open .. 1 closed
    engaged: bool = False
    absolute: bool = False
    reset: bool = False  # the operator asked for a scene reset
    connected: bool = True  # False when the device stream is stale
    info: dict = field(default_factory=dict)


def hands_for(arm_names) -> list[str]:
    """Which hand controller drives each arm.

    A single arm is driven by the right hand. Two arms named ``left`` and
    ``right`` map to the matching hands; any other pair maps in order.
    """
    names = [str(n) for n in arm_names]
    if len(names) == 1:
        return [names[0] if names[0] in ("left", "right") else "right"]
    if len(names) == 2:
        return names if set(names) == {"left", "right"} else ["left", "right"]
    raise ValueError(f"Hand controllers drive one or two arms, got {len(names)}")

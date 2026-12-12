from __future__ import annotations

from typing import Callable

import numpy as np
from scipy.spatial.transform import Rotation as R


class Clutch:
    """Turn a hand-controller pose stream into end-effector targets.

    On every engagement the clutch records the controller pose and the actual
    end-effector pose, then applies the controller's motion since that moment
    to the end effector. Releasing and re-gripping therefore never makes the
    robot jump, and the anchor is always the simulated pose.

    After :meth:`reset` (scene reset, stale stream) the operator has to release
    the grip once before motion resumes.
    """

    def __init__(self, scale: float = 1.0):
        self.scale = float(scale)
        self._origin = None
        self._need_release = True

    def reset(self) -> None:
        self._origin = None
        self._need_release = True

    @property
    def active(self) -> bool:
        return self._origin is not None

    def update(self, device_pose: np.ndarray | None, ee_pose: Callable[[], np.ndarray]) -> np.ndarray | None:
        """Return a new target, or ``None`` to keep holding the previous one.

        Pass ``device_pose=None`` whenever the grip is not held.
        """
        if device_pose is None:
            self._origin = None
            self._need_release = False
            return None
        if self._need_release:
            return None
        device_pose = np.asarray(device_pose, dtype=float)
        if self._origin is None:
            self._origin = (device_pose.copy(), np.asarray(ee_pose(), dtype=float).copy())
        d0, p0 = self._origin
        target = np.empty(7)
        target[:3] = p0[:3] + self.scale * (device_pose[:3] - d0[:3])
        target[3:] = (R.from_quat(device_pose[3:]) * R.from_quat(d0[3:]).inv() * R.from_quat(p0[3:])).as_quat()
        return target

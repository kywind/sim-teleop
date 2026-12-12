from __future__ import annotations

import numpy as np

from ..types import DeviceState


class GizmoDevice:
    """Drag one transform gizmo per arm in the viser viewer; sliders close the grippers."""

    def __init__(self, viewer, gizmo_scale: float = 0.12):
        self.server = viewer.server
        self.gizmo_scale = gizmo_scale
        self._handles, self._sliders, self._gui = [], [], []

    @staticmethod
    def _set(handle, pose) -> None:
        handle.position = tuple(float(v) for v in pose[:3])
        handle.wxyz = tuple(float(pose[i]) for i in (6, 3, 4, 5))

    def start(self, arm_names, ee_poses) -> None:
        folder = self.server.gui.add_folder("Grippers")
        self._gui.append(folder)
        for name, pose in zip(arm_names, ee_poses):
            handle = self.server.scene.add_transform_controls(f"/targets/{name}", scale=self.gizmo_scale, depth_test=False)
            self._set(handle, pose)
            self._handles.append(handle)
            with folder:
                self._sliders.append(self.server.gui.add_slider(f"{name} (0 open, 1 closed)", min=0.0, max=1.0, step=0.01, initial_value=0.0))

    def read(self) -> list[DeviceState]:
        states = []
        for handle, slider in zip(self._handles, self._sliders):
            w, x, y, z = handle.wxyz
            pose = np.array([*handle.position, x, y, z, w], dtype=float)
            states.append(DeviceState(pose=pose, gripper=float(slider.value), engaged=True, absolute=True))
        return states

    def on_reset(self, ee_poses) -> None:
        for handle, slider, pose in zip(self._handles, self._sliders, ee_poses):
            self._set(handle, pose)
            slider.value = 0.0

    def close(self) -> None:
        for handle in [*self._handles, *self._sliders, *self._gui]:
            handle.remove()
        self._handles, self._sliders, self._gui = [], [], []

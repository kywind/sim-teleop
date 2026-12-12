from __future__ import annotations

import time

import numpy as np

from .backend import SimBackend
from .clutch import Clutch


def _valid_poses(poses: np.ndarray) -> bool:
    return bool(np.isfinite(poses).all() and (np.linalg.norm(poses[:, 3:], axis=1) > 0.5).all())


class TeleopLoop:
    """Device -> targets -> simulator -> viewers, paced to real time.

    ``device`` has ``start(arm_names, ee_poses)``, ``read()`` returning one
    :class:`~simteleop.types.DeviceState` per arm, ``on_reset(ee_poses)`` and
    ``close()``. ``viewers`` is any number of objects with ``set_scene(geoms)``
    and ``update(poses)``; a viewer may also expose ``consume_reset()``.
    """

    def __init__(self, backend: SimBackend, device, viewers=(), *, scale: float = 1.0, verbose: bool = True):
        self.backend = backend
        self.device = device
        self.viewers = list(viewers)
        self.clutches = [Clutch(scale=scale) for _ in range(backend.num_arms)]
        self.verbose = verbose
        self.targets = None
        self.grippers = np.zeros(backend.num_arms)
        self.faulted = False
        self.steps = 0
        self.done = False
        self.status = ""

    def _log(self, message: str) -> None:
        if self.verbose:
            print(f"[simteleop] {message}", flush=True)

    def _anchor(self, first: bool = False) -> None:
        poses = np.asarray(self.backend.ee_poses(), dtype=float).reshape(self.backend.num_arms, 7)
        self.targets = poses.copy()
        self.grippers = np.zeros(self.backend.num_arms)
        for clutch in self.clutches:
            clutch.reset()
        self.faulted = False
        if first:
            self.device.start(tuple(self.backend.arm_names), poses)
        else:
            self.device.on_reset(poses)

    def start(self) -> None:
        self.backend.reset()
        geoms = self.backend.geometry()
        poses = self.backend.geometry_poses()
        for viewer in self.viewers:
            viewer.set_scene(geoms)
            viewer.update(poses)
        self._anchor(first=True)
        if self.backend.task is not None:
            self._log(f"Task: {self.backend.task.goal}.")

    def reset(self) -> None:
        self.backend.reset()
        self._anchor()
        poses = self.backend.geometry_poses()
        for viewer in self.viewers:
            viewer.update(poses)
        self._log("Scene reset. Release and re-grip to resume.")

    def tick(self) -> None:
        states = self.device.read()
        if len(states) != self.backend.num_arms:
            raise RuntimeError(f"Device returned {len(states)} states for {self.backend.num_arms} arms")
        reset = any(state.reset for state in states)
        for viewer in self.viewers:
            consume = getattr(viewer, "consume_reset", None)
            if consume is not None and consume():
                reset = True
        if reset:
            self.reset()
            return
        if self.faulted:
            return
        for arm, (state, clutch) in enumerate(zip(states, self.clutches)):
            if not state.connected:
                clutch.reset()
            elif state.absolute:
                if state.pose is not None:
                    self.targets[arm] = np.asarray(state.pose, dtype=float)
                    self.grippers[arm] = float(np.clip(state.gripper, 0.0, 1.0))
            else:
                held = state.pose if state.engaged else None
                target = clutch.update(held, lambda arm=arm: self.backend.ee_poses()[arm])
                if target is not None:
                    self.targets[arm] = target
                    self.grippers[arm] = float(np.clip(state.gripper, 0.0, 1.0))
        self.backend.step(self.targets, self.grippers)
        self.steps += 1
        poses = self.backend.geometry_poses()
        if not _valid_poses(poses):
            # Never push a blown-up state to a headset; wait for an explicit reset.
            self.faulted = True
            for clutch in self.clutches:
                clutch.reset()
            self._log("Invalid simulation state: paused. Reset the scene to recover.")
            return
        for viewer in self.viewers:
            viewer.update(poses)
        if self.steps % 10 == 0:
            self._report_task()

    def _report_task(self) -> None:
        done, status = self.backend.task_status()
        if done and not self.done:
            self._log(f"Task complete: {self.backend.task.goal}.")
        self.done = done
        if status != self.status:
            self.status = status
            text = ("DONE: " if done else "") + status
            for viewer in self.viewers:
                show = getattr(viewer, "set_status", None)
                if show is not None:
                    show(text)

    def run(self, max_steps: int | None = None, realtime: bool = True) -> None:
        self.start()
        dt = float(self.backend.dt)
        report, frames = time.monotonic(), 0
        try:
            while max_steps is None or self.steps < max_steps:
                started = time.monotonic()
                self.tick()
                frames += 1
                if realtime:
                    time.sleep(max(0.0, dt - (time.monotonic() - started)))
                elif self.faulted:
                    break
                if time.monotonic() - report >= 10.0:
                    self._log(f"{frames / (time.monotonic() - report):.1f} updates/s (target {1.0 / dt:.0f})")
                    report, frames = time.monotonic(), 0
        except KeyboardInterrupt:
            pass

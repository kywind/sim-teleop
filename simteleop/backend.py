from __future__ import annotations

from abc import ABC, abstractmethod

import numpy as np

from .types import Geom


class SimBackend(ABC):
    """The whole contract between a simulator and the teleoperation stack.

    A backend owns one scene with one or two arms. It tracks Cartesian
    end-effector targets with whatever controller suits the simulator
    (differential IK into position actuators, an IK solver, an
    operational-space action term, ...).
    """

    #: Control period in seconds. ``step`` advances the simulation by this much.
    dt: float = 1.0 / 60.0
    #: One name per arm: ``("right",)`` or ``("left", "right")``.
    arm_names: tuple[str, ...] = ("right",)

    @property
    def num_arms(self) -> int:
        return len(self.arm_names)

    #: The task in the scene (a :class:`simteleop.tasks.Task`), if any, and its frame origin in the world.
    task = None
    origin = (0.0, 0.0, 0.0)

    def body_poses(self) -> dict:
        """World pose ``(7,)`` of every task body, keyed by its name."""
        return {}

    def set_body_pose(self, name: str, pose) -> None:
        """Move a free task body to a world pose ``(7,)`` and stop it. Optional; used for scripted setups."""
        raise NotImplementedError

    def task_status(self) -> tuple[bool, str]:
        """``(done, progress text)`` from the task's own check; ``(False, "")`` without a task."""
        if self.task is None:
            return False, ""
        origin = np.asarray(self.origin, dtype=float)
        poses = {}
        for name, pose in self.body_poses().items():
            pose = np.array(pose, dtype=float)
            pose[:3] -= origin
            poses[name] = pose
        return self.task.check(poses)

    @abstractmethod
    def reset(self) -> None:
        """Restore the initial scene and robot state."""

    @abstractmethod
    def ee_poses(self) -> np.ndarray:
        """Current end-effector poses, ``(num_arms, 7)`` xyzw, world frame."""

    @abstractmethod
    def step(self, targets: np.ndarray, grippers: np.ndarray) -> None:
        """Advance one control period.

        Args:
            targets: ``(num_arms, 7)`` end-effector targets.
            grippers: ``(num_arms,)`` commands, 0 open to 1 closed.
        """

    @abstractmethod
    def geometry(self) -> list[Geom]:
        """Scene geometry in local frames. Call after ``reset``; the list is static."""

    @abstractmethod
    def geometry_poses(self) -> np.ndarray:
        """World pose of every geom, ``(N, 7)`` xyzw, same order as ``geometry``."""

    def close(self) -> None:
        """Release simulator resources."""

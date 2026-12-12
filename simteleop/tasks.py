"""Manipulation tasks, described once for every simulator.

A task is a list of :class:`Body` objects in the task frame: origin on the
table top at the robot's ``task_origin``, axes parallel to the world, +X away
from the robot. Backends turn the list into their own scene; nothing here
depends on a simulator.

The gear, peg and nut tasks reproduce a real bench setup (an optical
breadboard with a NIST-style gear base, a 12 mm peg socket and an M16 bolt).
Their meshes are in ``simteleop/assets/tasks/``; they are concave where it
matters (bore, hole, thread), so backends collide them with signed distance
fields instead of convex hulls.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable

import numpy as np
from scipy.spatial.transform import Rotation as R

ASSETS = Path(__file__).parent / "assets" / "tasks"
IDENTITY = (0.0, 0.0, 0.0, 1.0)


@dataclass(frozen=True)
class Body:
    """One object of a task.

    Args:
        name: Unique name; backends expose its pose under this name.
        pos, quat: Pose in the task frame (xyzw quaternion).
        size: Full extents of a box, when ``mesh`` is empty.
        mesh: Mesh file relative to ``simteleop/assets/tasks``.
        static: Fixed to the world.
        mass, density: Give one of them for a moving body [kg], [kg/m^3].
        friction: Sliding friction coefficient.
        concave: The mesh has holes or threads that matter; collide it with a
            signed distance field. Convex meshes can leave this off.
        sdf_resolution: Voxels along the longest side of that field.
        solimp: MuJoCo contact impedance override, for stiff contacts.
        solref: MuJoCo contact time constant and damping ratio override, for stiff contacts.
        posts: Cylinders ``(x, y, bottom, top, radius)`` along the body's Z axis that collide in
            addition to a static mesh. A shaft inside a bore is a thin overlap that mesh distance
            fields can miss; a cylinder there is found reliably.
        cylinder: ``(radius, length)`` of an equivalent cylinder standing on
            the body origin along +Z. Simulators whose mesh contacts are slow
            or leaky may collide this instead of the mesh.
    """

    name: str
    pos: tuple[float, float, float]
    quat: tuple[float, float, float, float] = IDENTITY
    size: tuple[float, float, float] | None = None
    mesh: str = ""
    static: bool = False
    mass: float | None = None
    density: float | None = None
    friction: float = 0.35
    color: tuple[int, int, int] = (177, 181, 175)
    concave: bool = False
    sdf_resolution: int = 256
    solimp: tuple[float, ...] | None = None
    cylinder: tuple[float, float] | None = None
    posts: tuple[tuple[float, float, float, float, float], ...] = ()
    solref: tuple[float, float] | None = None

    @property
    def mesh_path(self) -> Path:
        return ASSETS / self.mesh

    @property
    def pose(self) -> np.ndarray:
        return np.array([*self.pos, *self.quat], dtype=float)


@dataclass(frozen=True)
class Task:
    name: str
    description: str
    goal: str
    bodies: tuple[Body, ...]
    #: ``check(poses) -> (done, progress text)``; ``poses`` maps body names to task-frame poses.
    check: Callable[[dict], tuple[bool, str]] = field(default=lambda poses: (False, ""), repr=False)
    #: Physics steps per control step this task needs (thread contacts want more).
    substeps: int = 10
    #: MuJoCo ``(sdf_iterations, sdf_initpoints)``: more is more faithful and slower.
    mujoco_sdf: tuple[int, int] = (20, 60)

    @property
    def needs_sdf(self) -> bool:
        return any(body.concave for body in self.bodies)

    def body(self, name: str) -> Body:
        return next(body for body in self.bodies if body.name == name)


# ----------------------------------------------------------------------- helpers
def _tilt_deg(quat_a, quat_b) -> float:
    """Angle between the local Z axes of two orientations."""
    za, zb = R.from_quat(quat_a).apply([0, 0, 1]), R.from_quat(quat_b).apply([0, 0, 1])
    return float(np.degrees(np.arccos(np.clip(za @ zb, -1.0, 1.0))))


def _in_frame(pose, frame) -> np.ndarray:
    """Position of ``pose`` expressed in the frame ``frame``."""
    return R.from_quat(frame[3:]).inv().apply(np.asarray(pose[:3]) - np.asarray(frame[:3]))


BOARD_COLOR = (40, 40, 42)
FIXTURE_COLOR = (95, 120, 150)
PART_COLOR = (235, 90, 30)
BRASS = (200, 150, 40)


def _board(x: float) -> Body:
    """Optical breadboard, 300 x 300 x 12.7 mm."""
    return Body("breadboard", (x, 0.0, 0.00635), size=(0.3, 0.3, 0.0127), static=True, color=BOARD_COLOR)


# -------------------------------------------------------------------------- cube
CUBE = 0.04


def _check_cube(poses):
    red, blue = poses["cube_red"], poses["cube_blue"]
    offset = red[:3] - blue[:3]
    stacked = np.linalg.norm(offset[:2]) < 0.015 and abs(offset[2] - CUBE) < 0.005
    return bool(stacked), f"red cube {np.linalg.norm(offset[:2]) * 1000:.0f} mm off the blue one, {offset[2] * 1000:+.0f} mm up"


cube = Task(
    "cube", "two 4 cm cubes of 50 g", "stack the red cube on the blue cube",
    bodies=(
        Body("cube_red", (0.0, 0.12, CUBE / 2), size=(CUBE,) * 3, mass=0.05, friction=1.0, color=(214, 62, 52)),
        Body("cube_blue", (0.0, -0.12, CUBE / 2), size=(CUBE,) * 3, mass=0.05, friction=1.0, color=(52, 110, 214)),
    ),
    check=_check_cube,
)

# -------------------------------------------------------------------------- gear
_GEAR_QUAT = tuple(R.from_euler("z", -90, degrees=True).as_quat())
_GEAR_BASE = (0.0625, -0.05, 0.0127)
GEAR_AXIS = (0.02025, 0.0, 0.0)
# The three shafts of the gear base in its own frame: 9.5 mm across, from the plate to the start of the chamfer.
_GEAR_SHAFTS = tuple((x, 0.0, 0.005, 0.024, 0.00476) for x in (-0.0303, 0.02025, 0.05075))
# The gears weigh 6 to 18 g. MuJoCo's default contact softness scales with mass, which lets a few newtons push
# such a part millimetres into its shaft; this impedance keeps the contact stiff.
_GEAR_SOLIMP = (0.99, 0.999, 0.001, 0.5, 2.0)
# The stiff impedance alone makes the 6 g small gear rattle on its shaft at up to 9 mm/s when nothing touches it.
# Extra contact damping on the two mounted gears calms that. MuJoCo averages it with the other body's value, so the
# medium gear's own contact with the base, and how it seats, stay as they were.
_GEAR_SOLREF = (0.02, 3.0)


def _check_gear(poses):
    gear, base = poses["gear_medium"], poses["gear_base"]
    # The gear mesh shares the base frame when seated; its bore axis is 20.25 mm along local X.
    axis = gear[:3] + R.from_quat(gear[3:]).apply(GEAR_AXIS)
    seat = base[:3] + R.from_quat(base[3:]).apply(GEAR_AXIS)
    error = R.from_quat(base[3:]).inv().apply(axis - seat)
    tilt = _tilt_deg(gear[3:], base[3:])
    done = np.linalg.norm(error[:2]) < 0.0025 and abs(error[2]) < 0.001 and tilt < 2.0
    return bool(done), f"medium gear {np.linalg.norm(error[:2]) * 1000:.1f} mm off the shaft, {error[2] * 1000:+.1f} mm from its seat height"


gear = Task(
    "gear", "gear base with three shafts; the large and small gears are mounted, the medium gear lies on the board",
    "put the medium gear on the middle shaft so it meshes with both neighbours",
    bodies=(
        _board(-0.05),
        Body("gear_base", _GEAR_BASE, _GEAR_QUAT, mesh="gear/gear_base_imperial.stl", static=True, concave=True, color=FIXTURE_COLOR,
             posts=_GEAR_SHAFTS, solimp=_GEAR_SOLIMP),
        Body("gear_large", _GEAR_BASE, _GEAR_QUAT, mesh="gear/gear_large.stl", density=414.908516217, concave=True, color=BRASS, solimp=_GEAR_SOLIMP, solref=_GEAR_SOLREF),
        Body("gear_small", _GEAR_BASE, _GEAR_QUAT, mesh="gear/gear_small.stl", density=874.048064576, concave=True, color=BRASS, solimp=_GEAR_SOLIMP, solref=_GEAR_SOLREF),
        Body("gear_medium", (-0.07, -0.07975, 0.0087), _GEAR_QUAT, mesh="gear/gear_medium.stl", density=481.116507086,
             concave=True, color=PART_COLOR, solimp=_GEAR_SOLIMP),
    ),
    check=_check_gear,
    substeps=10,
    mujoco_sdf=(10, 20),  # three meshing gears are costly; this still seats the gear
)

# --------------------------------------------------------------------------- peg
_PEG_QUAT = tuple(R.from_matrix([
    [-0.012271538285719925, -0.9999247018391445, 0.0],
    [0.0, 0.0, 1.0],
    [-0.9999247018391445, 0.012271538285719925, 0.0],
]).as_quat())


def _check_peg(poses):
    peg, socket = poses["peg"], poses["socket"]
    tip = _in_frame(peg, socket)  # the peg frame sits at the centre of its lower end
    tilt = _tilt_deg(peg[3:], socket[3:])
    done = np.linalg.norm(tip[:2]) < 0.0015 and tip[2] < 0.003 and tilt < 3.0
    depth = float(np.clip(0.025 - tip[2], 0.0, 0.028)) if np.linalg.norm(tip[:2]) < 0.004 else 0.0
    return bool(done), f"peg {np.linalg.norm(tip[:2]) * 1000:.1f} mm off the hole axis, {depth * 1000:.0f} mm deep, tilted {tilt:.0f} deg"


peg = Task(
    "peg", "12 mm steel peg, 50 mm long, lying on the board next to a socket with a 13 mm hole",
    "stand the peg up and insert it into the socket",
    bodies=(
        _board(0.0375),
        Body("socket", (0.025, -0.0125, 0.0157), mesh="peg/socket_12mm_imperial_cad.stl", static=True, concave=True, color=FIXTURE_COLOR),
        Body("peg", (0.025, 0.0595, 0.018699548211034867), _PEG_QUAT, mesh="peg/rgocg12_50_c05.stl", density=7850.0, color=PART_COLOR,
             cylinder=(0.006, 0.05)),
    ),
    check=_check_peg,
    substeps=10,
)

# --------------------------------------------------------------------------- nut
_HALF_TURN = (0.0, 0.0, 1.0, 0.0)
_THREAD_SOLIMP = (0.99, 0.999, 0.001, 0.5, 2.0)
# With MuJoCo's default 20 ms contact time constant the nut sinks one thread under its own weight, and a push by
# a compliant arm slips it further. At 12 ms it rests where it engages and still runs down the thread when turned.
# Below about 8 ms the thread no longer catches at all.
_THREAD_SOLREF = (0.012, 1.0)
NUT_PITCH = 0.002
NUT_ENGAGE_HEIGHT = 0.035002 - 0.012656  # nut frame above bolt frame when the threads first meet
NUT_FREE_DROP = 0.0041  # the chamfered nut sinks this far below first contact before its thread carries it
NUT_TURNS = 2.0


def nut_turns(poses) -> float:
    """Turns the nut has travelled down the thread, from the height where the thread first carries it."""
    offset = _in_frame(poses["nut"], poses["bolt"])
    if np.linalg.norm(offset[:2]) > 0.004:
        return 0.0  # not on the bolt
    return float((NUT_ENGAGE_HEIGHT - NUT_FREE_DROP - offset[2]) / NUT_PITCH)


def _check_nut(poses):
    offset = _in_frame(poses["nut"], poses["bolt"])
    turns = nut_turns(poses)
    on_axis = np.linalg.norm(offset[:2]) < 0.0015
    return bool(on_axis and turns >= NUT_TURNS), (
        f"nut {np.linalg.norm(offset[:2]) * 1000:.1f} mm off the bolt axis, {max(turns, 0.0):.1f} of {NUT_TURNS:.0f} turns on")


nut = Task(
    "nut", "M16 nut lying on the board next to an upright M16 bolt in a fixture",
    f"place the nut on the bolt and screw it down {NUT_TURNS:.0f} turns",
    bodies=(
        _board(-0.0246),
        Body("fixture_flange", (-0.0119, 0.0127, 0.0142), size=(0.065, 0.065, 0.003), static=True, color=FIXTURE_COLOR),
        Body("fixture_block", (-0.0119, 0.0127, 0.0267), size=(0.034, 0.034, 0.028), static=True, color=FIXTURE_COLOR),
        Body("bolt", (-0.0119, 0.0127, 0.0307), _HALF_TURN, mesh="nut/bolt_m16_accu_K48_ch45_top12_collision.stl", static=True,
             concave=True, sdf_resolution=512, friction=0.09, solimp=_THREAD_SOLIMP, solref=_THREAD_SOLREF, color=FIXTURE_COLOR),
        Body("nut", (-0.1043, -0.047, 0.000544), _HALF_TURN, mesh="nut/nut_m16_accu_K48_cs45_open17_collision.stl", density=7850.0,
             concave=True, sdf_resolution=512, friction=0.09, solimp=_THREAD_SOLIMP, solref=_THREAD_SOLREF, color=PART_COLOR),
    ),
    check=_check_nut,
    substeps=10,
)

TASKS = {task.name: task for task in (cube, gear, peg, nut)}


def task(name: str) -> Task:
    if name not in TASKS:
        raise ValueError(f"Unknown task {name!r}; choose from {tuple(TASKS)}")
    return TASKS[name]

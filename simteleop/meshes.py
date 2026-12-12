"""Triangle meshes for primitive shapes, all centred on their local origin."""
from __future__ import annotations

import numpy as np
import trimesh


def _out(mesh: trimesh.Trimesh):
    return np.asarray(mesh.vertices, dtype=np.float32), np.asarray(mesh.faces, dtype=np.int32)


def plane(half_x: float, half_y: float, limit: float = 3.0):
    """A quad in the XY plane. Non-positive (infinite) sizes are cut to ``limit``."""
    hx = half_x if 0 < half_x <= limit else limit
    hy = half_y if 0 < half_y <= limit else limit
    vertices = np.array([[-hx, -hy, 0], [hx, -hy, 0], [hx, hy, 0], [-hx, hy, 0]], dtype=np.float32)
    return vertices, np.array([[0, 1, 2], [0, 2, 3]], dtype=np.int32)


def sphere(radius: float):
    return _out(trimesh.creation.icosphere(subdivisions=2, radius=radius))


def ellipsoid(rx: float, ry: float, rz: float):
    vertices, faces = sphere(1.0)
    return vertices * np.array([rx, ry, rz], dtype=np.float32), faces


def box(hx: float, hy: float, hz: float):
    return _out(trimesh.creation.box(extents=(2 * hx, 2 * hy, 2 * hz)))


def cylinder(radius: float, half_height: float):
    """Axis along Z."""
    return _out(trimesh.creation.cylinder(radius=radius, height=2 * half_height, sections=24))


def capsule(radius: float, half_height: float):
    """Axis along Z; ``half_height`` excludes the caps."""
    mesh = trimesh.creation.capsule(radius=radius, height=2 * half_height, count=[12, 12])
    vertices, faces = _out(mesh)
    centre = (vertices.min(axis=0) + vertices.max(axis=0)) / 2
    return vertices - centre, faces

"""Rigid transforms in SI metres using the ``destination_T_source`` convention."""

from __future__ import annotations

from typing import Sequence

import numpy as np

RIGID_TOLERANCE = 1e-6


def validate_transform(matrix) -> np.ndarray:
    """Return a copy of a finite proper rigid 4x4 transform, or raise."""
    array = np.asarray(matrix, dtype=float)
    if array.shape != (4, 4) or not np.all(np.isfinite(array)):
        raise ValueError("变换必须是有限的 4×4 数值矩阵")
    if not np.allclose(array[3], [0.0, 0.0, 0.0, 1.0], atol=1e-9):
        raise ValueError("变换最后一行必须为 [0, 0, 0, 1]")
    rotation = array[:3, :3]
    if not np.allclose(rotation.T @ rotation, np.eye(3), atol=RIGID_TOLERANCE):
        raise ValueError("变换旋转部分必须是正交矩阵")
    if not np.isclose(np.linalg.det(rotation), 1.0, atol=RIGID_TOLERANCE):
        raise ValueError("变换必须是右手系刚体旋转（det=+1）")
    return array.copy()


def compose(*transforms) -> np.ndarray:
    """Compose transforms in the same order as matrix multiplication."""
    result = np.eye(4)
    for transform in transforms:
        result = result @ validate_transform(transform)
    return result


def invert(transform) -> np.ndarray:
    """Return the inverse of a proper rigid transform."""
    matrix = validate_transform(transform)
    inverse = np.eye(4)
    inverse[:3, :3] = matrix[:3, :3].T
    inverse[:3, 3] = -matrix[:3, :3].T @ matrix[:3, 3]
    return inverse


def rpy_rotation(rpy_rad: Sequence[float]) -> np.ndarray:
    """Fixed-axis roll/pitch/yaw rotation, matching the project URDF convention."""
    roll, pitch, yaw = (float(value) for value in rpy_rad)
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
    rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
    return rz @ ry @ rx


def make_transform(translation_m: Sequence[float] = (0.0, 0.0, 0.0),
                   *, rpy_rad: Sequence[float] = (0.0, 0.0, 0.0)) -> np.ndarray:
    """Build a transform from a metre translation and URDF-order rpy radians."""
    translation = np.asarray(translation_m, dtype=float)
    angles = np.asarray(rpy_rad, dtype=float)
    if translation.shape != (3,) or not np.all(np.isfinite(translation)):
        raise ValueError("平移必须是三个有限数值（米）")
    if angles.shape != (3,) or not np.all(np.isfinite(angles)):
        raise ValueError("rpy 必须是三个有限数值（弧度）")
    transform = np.eye(4)
    transform[:3, :3] = rpy_rotation(angles)
    transform[:3, 3] = translation
    return transform

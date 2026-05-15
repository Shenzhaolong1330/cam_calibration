"""Small SE(3) helpers used by the calibration scripts."""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Iterable

import numpy as np


def normalize_quat_xyzw(q: Iterable[float]) -> np.ndarray:
    quat = np.asarray(list(q), dtype=float)
    if quat.shape != (4,):
        raise ValueError(f"Expected xyzw quaternion with 4 values, got {quat.shape}")
    norm = np.linalg.norm(quat)
    if norm < 1e-12:
        raise ValueError("Quaternion norm is zero")
    return quat / norm


def quat_xyzw_to_matrix(q: Iterable[float]) -> np.ndarray:
    x, y, z, w = normalize_quat_xyzw(q)

    xx = x * x
    yy = y * y
    zz = z * z
    xy = x * y
    xz = x * z
    yz = y * z
    wx = w * x
    wy = w * y
    wz = w * z

    return np.array(
        [
            [1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)],
            [2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)],
            [2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)],
        ],
        dtype=float,
    )


def matrix_to_quat_xyzw(rotation: np.ndarray) -> np.ndarray:
    r = np.asarray(rotation, dtype=float)
    if r.shape != (3, 3):
        raise ValueError(f"Expected 3x3 rotation matrix, got {r.shape}")

    trace = np.trace(r)
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        w = 0.25 * s
        x = (r[2, 1] - r[1, 2]) / s
        y = (r[0, 2] - r[2, 0]) / s
        z = (r[1, 0] - r[0, 1]) / s
    elif r[0, 0] > r[1, 1] and r[0, 0] > r[2, 2]:
        s = math.sqrt(1.0 + r[0, 0] - r[1, 1] - r[2, 2]) * 2.0
        w = (r[2, 1] - r[1, 2]) / s
        x = 0.25 * s
        y = (r[0, 1] + r[1, 0]) / s
        z = (r[0, 2] + r[2, 0]) / s
    elif r[1, 1] > r[2, 2]:
        s = math.sqrt(1.0 + r[1, 1] - r[0, 0] - r[2, 2]) * 2.0
        w = (r[0, 2] - r[2, 0]) / s
        x = (r[0, 1] + r[1, 0]) / s
        y = 0.25 * s
        z = (r[1, 2] + r[2, 1]) / s
    else:
        s = math.sqrt(1.0 + r[2, 2] - r[0, 0] - r[1, 1]) * 2.0
        w = (r[1, 0] - r[0, 1]) / s
        x = (r[0, 2] + r[2, 0]) / s
        y = (r[1, 2] + r[2, 1]) / s
        z = 0.25 * s

    return normalize_quat_xyzw([x, y, z, w])


def make_transform(rotation: np.ndarray | None = None, translation: Iterable[float] | None = None) -> np.ndarray:
    transform = np.eye(4, dtype=float)
    if rotation is not None:
        r = np.asarray(rotation, dtype=float)
        if r.shape != (3, 3):
            raise ValueError(f"Expected 3x3 rotation matrix, got {r.shape}")
        transform[:3, :3] = r
    if translation is not None:
        t = np.asarray(list(translation), dtype=float)
        if t.shape != (3,):
            raise ValueError(f"Expected xyz translation with 3 values, got {t.shape}")
        transform[:3, 3] = t
    return transform


def transform_from_xyz_quat_xyzw(xyz: Iterable[float], quat_xyzw: Iterable[float]) -> np.ndarray:
    return make_transform(quat_xyzw_to_matrix(quat_xyzw), xyz)


def invert_transform(transform: np.ndarray) -> np.ndarray:
    t = np.asarray(transform, dtype=float)
    if t.shape != (4, 4):
        raise ValueError(f"Expected 4x4 transform, got {t.shape}")
    inv = np.eye(4, dtype=float)
    inv[:3, :3] = t[:3, :3].T
    inv[:3, 3] = -inv[:3, :3] @ t[:3, 3]
    return inv


def transform_to_xyz_quat_xyzw(transform: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    t = np.asarray(transform, dtype=float)
    if t.shape != (4, 4):
        raise ValueError(f"Expected 4x4 transform, got {t.shape}")
    return t[:3, 3].copy(), matrix_to_quat_xyzw(t[:3, :3])


def load_transform_json(path: str | Path) -> np.ndarray:
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    if "matrix" in data:
        matrix = np.asarray(data["matrix"], dtype=float)
        if matrix.shape != (4, 4):
            raise ValueError(f"{path}: matrix must be 4x4")
        return matrix
    if "xyz" in data and "quat_xyzw" in data:
        return transform_from_xyz_quat_xyzw(data["xyz"], data["quat_xyzw"])
    raise ValueError(f"{path}: expected either 'matrix' or 'xyz' plus 'quat_xyzw'")


def average_transforms(transforms: Iterable[np.ndarray]) -> np.ndarray:
    matrices = [np.asarray(t, dtype=float) for t in transforms]
    if not matrices:
        raise ValueError("No transforms to average")

    translations = np.array([t[:3, 3] for t in matrices], dtype=float)
    quats = np.array([matrix_to_quat_xyzw(t[:3, :3]) for t in matrices], dtype=float)

    reference = quats[0]
    for i in range(len(quats)):
        if np.dot(reference, quats[i]) < 0.0:
            quats[i] *= -1.0

    accumulator = np.zeros((4, 4), dtype=float)
    for q in quats:
        accumulator += np.outer(q, q)
    eigenvalues, eigenvectors = np.linalg.eigh(accumulator)
    mean_quat = eigenvectors[:, int(np.argmax(eigenvalues))]
    if mean_quat[3] < 0.0:
        mean_quat *= -1.0

    return transform_from_xyz_quat_xyzw(np.mean(translations, axis=0), mean_quat)


def to_serializable_result(transform: np.ndarray) -> dict:
    xyz, quat = transform_to_xyz_quat_xyzw(transform)
    return {
        "xyz": xyz.tolist(),
        "quat_xyzw": quat.tolist(),
        "matrix": np.asarray(transform, dtype=float).tolist(),
    }


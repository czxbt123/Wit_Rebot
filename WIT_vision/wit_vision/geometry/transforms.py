"""Rigid-transform utilities using the convention T_a_b: frame b -> frame a."""

from __future__ import annotations

import numpy as np


def _rotation(rotation: np.ndarray) -> np.ndarray:
    value = np.asarray(rotation, dtype=np.float64)
    if value.shape != (3, 3) or not np.all(np.isfinite(value)):
        raise ValueError("rotation must be a finite 3x3 matrix")
    if not np.allclose(value.T @ value, np.eye(3), atol=1e-5):
        raise ValueError("rotation matrix is not orthonormal")
    if not np.isclose(np.linalg.det(value), 1.0, atol=1e-5):
        raise ValueError("rotation matrix determinant must be +1")
    return value


def make_transform(rotation: np.ndarray, translation: np.ndarray) -> np.ndarray:
    """Construct a homogeneous transform with translation in metres."""

    result = np.eye(4, dtype=np.float64)
    result[:3, :3] = _rotation(rotation)
    vector = np.asarray(translation, dtype=np.float64).reshape(-1)
    if vector.shape != (3,) or not np.all(np.isfinite(vector)):
        raise ValueError("translation must contain three finite values")
    result[:3, 3] = vector
    return result


def validate_transform(transform: np.ndarray) -> np.ndarray:
    value = np.asarray(transform, dtype=np.float64)
    if value.shape != (4, 4) or not np.all(np.isfinite(value)):
        raise ValueError("transform must be a finite 4x4 matrix")
    if not np.allclose(value[3], [0.0, 0.0, 0.0, 1.0], atol=1e-8):
        raise ValueError("invalid homogeneous-transform bottom row")
    _rotation(value[:3, :3])
    return value


def invert_transform(transform: np.ndarray) -> np.ndarray:
    value = validate_transform(transform)
    rotation = value[:3, :3]
    return make_transform(rotation.T, -rotation.T @ value[:3, 3])


def transform_points(transform: np.ndarray, points: np.ndarray) -> np.ndarray:
    value = validate_transform(transform)
    xyz = np.asarray(points, dtype=np.float64)
    if xyz.ndim == 1:
        xyz = xyz.reshape(1, -1)
    if xyz.ndim != 2 or xyz.shape[1] != 3 or not np.all(np.isfinite(xyz)):
        raise ValueError("points must have shape (N, 3) and finite values")
    return xyz @ value[:3, :3].T + value[:3, 3]


def rotation_error_deg(first: np.ndarray, second: np.ndarray) -> float:
    relative = _rotation(first).T @ _rotation(second)
    cosine = np.clip((np.trace(relative) - 1.0) * 0.5, -1.0, 1.0)
    return float(np.degrees(np.arccos(cosine)))


def average_transforms(transforms: list[np.ndarray]) -> np.ndarray:
    if not transforms:
        raise ValueError("at least one transform is required")
    values = [validate_transform(transform) for transform in transforms]
    translation = np.mean([value[:3, 3] for value in values], axis=0)
    summed = np.sum([value[:3, :3] for value in values], axis=0)
    left, _, right = np.linalg.svd(summed)
    rotation = left @ right
    if np.linalg.det(rotation) < 0:
        left[:, -1] *= -1
        rotation = left @ right
    return make_transform(rotation, translation)


def transform_to_dict(transform: np.ndarray, from_frame: str, to_frame: str) -> dict:
    """Serialize T_to_from without hiding the frame direction."""

    value = validate_transform(transform)
    return {
        "from_frame": from_frame,
        "to_frame": to_frame,
        "translation_unit": "metre",
        "matrix": value.tolist(),
    }


def transform_from_dict(values: dict) -> np.ndarray:
    return validate_transform(np.asarray(values["matrix"], dtype=np.float64))

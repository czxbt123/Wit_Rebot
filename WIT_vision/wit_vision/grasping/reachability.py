"""Pure-NumPy safety checks for reachability-adjusted parallel-jaw grasps."""

from __future__ import annotations

from dataclasses import dataclass
from itertools import product
from pathlib import Path
import struct

import numpy as np


@dataclass(frozen=True)
class GraspSafetyResult:
    safe: bool
    reason: str
    approach_angle_deg: float
    fingertip_clearance_m: float
    target_points_inside: int
    environment_points_inside: int
    finger_environment_points: int

    def to_dict(self) -> dict:
        return {
            "safe": self.safe,
            "reason": self.reason,
            "approach_angle_deg": self.approach_angle_deg,
            "fingertip_clearance_m": self.fingertip_clearance_m,
            "target_points_inside": self.target_points_inside,
            "environment_points_inside": self.environment_points_inside,
            "finger_environment_points": self.finger_environment_points,
        }


def _rotation_x(angle: float) -> np.ndarray:
    cosine, sine = np.cos(angle), np.sin(angle)
    return np.array(
        [[1.0, 0.0, 0.0], [0.0, cosine, -sine], [0.0, sine, cosine]]
    )


def _rotation_y(angle: float) -> np.ndarray:
    cosine, sine = np.cos(angle), np.sin(angle)
    return np.array(
        [[cosine, 0.0, sine], [0.0, 1.0, 0.0], [-sine, 0.0, cosine]]
    )


def _rotation_z(angle: float) -> np.ndarray:
    cosine, sine = np.cos(angle), np.sin(angle)
    return np.array(
        [[cosine, -sine, 0.0], [sine, cosine, 0.0], [0.0, 0.0, 1.0]]
    )


def orientation_perturbations(
    maximum_tilt_deg: float = 45.0,
    tilt_step_deg: float = 10.0,
) -> list[tuple[str, np.ndarray, dict]]:
    """Return deterministic local-frame tilt/roll adjustments, safest first."""

    if maximum_tilt_deg <= 0.0 or tilt_step_deg <= 0.0:
        raise ValueError("orientation search angles must be positive")
    count = int(np.floor(maximum_tilt_deg / tilt_step_deg))
    tilt_values = [0.0]
    for index in range(1, count + 1):
        value = index * tilt_step_deg
        tilt_values.extend((value, -value))
    roll_values = (
        0.0,
        15.0,
        -15.0,
        30.0,
        -30.0,
        45.0,
        -45.0,
        60.0,
        -60.0,
        90.0,
        -90.0,
        120.0,
        -120.0,
        150.0,
        -150.0,
        180.0,
    )
    values = []
    for tilt_y, tilt_z, roll in product(tilt_values, tilt_values, roll_values):
        tilt_norm = float(np.hypot(tilt_y, tilt_z))
        if tilt_norm > maximum_tilt_deg + 1e-9:
            continue
        if tilt_norm < 1e-9 and abs(roll) in {0.0, 180.0}:
            continue
        radians = np.deg2rad([tilt_y, tilt_z, roll])
        delta = (
            _rotation_y(radians[0])
            @ _rotation_z(radians[1])
            @ _rotation_x(radians[2])
        )
        metadata = {
            "tilt_y_deg": tilt_y,
            "tilt_z_deg": tilt_z,
            "roll_deg": roll,
            "tilt_magnitude_deg": tilt_norm,
        }
        name = f"adjusted_ty{tilt_y:+g}_tz{tilt_z:+g}_roll{roll:+g}"
        priority = tilt_norm + 0.02 * abs(roll)
        values.append((priority, name, delta, metadata))
    values.sort(key=lambda item: item[0])
    return [(name, delta, metadata) for _, name, delta, metadata in values]


def load_stl_vertices(path_value: str | Path) -> np.ndarray:
    """Load binary or ASCII STL vertices without a mesh dependency."""

    path = Path(path_value).expanduser().resolve()
    raw = path.read_bytes()
    vertices = np.empty((0, 3), dtype=np.float64)
    if len(raw) >= 84:
        triangle_count = struct.unpack_from("<I", raw, 80)[0]
        if 84 + triangle_count * 50 == len(raw):
            dtype = np.dtype(
                [
                    ("normal", "<f4", 3),
                    ("vertices", "<f4", (3, 3)),
                    ("attribute", "<u2"),
                ]
            )
            triangles = np.frombuffer(
                raw, dtype=dtype, offset=84, count=triangle_count
            )
            vertices = triangles["vertices"].reshape(-1, 3).astype(np.float64)
    if not len(vertices):
        parsed = []
        for line in raw.decode("ascii", errors="ignore").splitlines():
            fields = line.strip().split()
            if fields[:1] == ["vertex"] and len(fields) == 4:
                parsed.append([float(value) for value in fields[1:]])
        vertices = np.asarray(parsed, dtype=np.float64)
    if vertices.ndim != 2 or vertices.shape[1] != 3 or not len(vertices):
        raise ValueError(f"STL contains no triangle vertices: {path}")
    return vertices


def fingertip_mesh(
    left_vertices: np.ndarray,
    right_vertices: np.ndarray,
    width_m: float,
    tip_length_m: float,
) -> np.ndarray:
    """Position two front finger meshes around the requested jaw opening."""

    left = np.asarray(left_vertices, dtype=np.float64)
    right = np.asarray(right_vertices, dtype=np.float64)
    left = left[left[:, 0] >= -float(tip_length_m)].copy()
    right = right[right[:, 0] >= -float(tip_length_m)].copy()
    if not len(left) or not len(right):
        raise ValueError("tip length selected no finger mesh vertices")
    left[:, 1] += float(width_m) * 0.5
    right[:, 1] -= float(width_m) * 0.5
    return np.vstack((left, right))


def _row_view(values: np.ndarray) -> np.ndarray:
    contiguous = np.ascontiguousarray(values)
    return contiguous.view(
        np.dtype((np.void, contiguous.dtype.itemsize * contiguous.shape[1]))
    ).reshape(-1)


def raised_environment_cloud(
    scene_points: np.ndarray,
    target_points: np.ndarray,
    target_center: np.ndarray,
    collision_radius_m: float,
    target_exclusion_voxel_m: float,
    support_normal: np.ndarray,
    support_offset: float,
    support_exclusion_height_m: float,
) -> np.ndarray:
    """Build raised non-target environment points using a dilated voxel mask."""

    scene = np.asarray(scene_points, dtype=np.float64)
    target = np.asarray(target_points, dtype=np.float64)
    center = np.asarray(target_center, dtype=np.float64).reshape(3)
    radius = float(collision_radius_m)
    scene = scene[np.all(np.abs(scene - center) <= radius, axis=1)]
    voxel = float(target_exclusion_voxel_m)
    if voxel <= 0.0:
        raise ValueError("target exclusion voxel must be positive")
    target_voxels = np.floor(target / voxel).astype(np.int32)
    offsets = np.asarray(list(product((-1, 0, 1), repeat=3)), dtype=np.int32)
    expanded = np.unique(
        (target_voxels[:, None, :] + offsets[None, :, :]).reshape(-1, 3),
        axis=0,
    )
    scene_voxels = np.floor(scene / voxel).astype(np.int32)
    is_target = np.isin(_row_view(scene_voxels), _row_view(expanded))
    environment = scene[~is_target]
    normal = np.asarray(support_normal, dtype=np.float64).reshape(3)
    height = environment @ normal + float(support_offset)
    return environment[height > float(support_exclusion_height_m)].copy()


def evaluate_grasp_safety(
    rotation_depth: np.ndarray,
    tcp_depth: np.ndarray,
    width_m: float,
    height_m: float,
    target_points: np.ndarray,
    environment_points: np.ndarray,
    fingertip_vertices: np.ndarray,
    support_normal: np.ndarray,
    support_offset: float,
    maximum_approach_angle_deg: float,
    minimum_clearance_m: float,
    finger_length_m: float,
    finger_height_m: float,
    finger_width_m: float,
    minimum_target_points: int,
    maximum_environment_points: int,
) -> GraspSafetyResult:
    """Recheck support and local point-cloud safety after orientation changes."""

    rotation = np.asarray(rotation_depth, dtype=np.float64)
    tcp = np.asarray(tcp_depth, dtype=np.float64).reshape(3)
    normal = np.asarray(support_normal, dtype=np.float64).reshape(3)
    approach_angle = float(
        np.degrees(
            np.arccos(np.clip(rotation[:, 0] @ (-normal), -1.0, 1.0))
        )
    )
    mesh_world = np.asarray(fingertip_vertices) @ rotation.T + tcp
    clearance = float(np.min(mesh_world @ normal + float(support_offset)))
    target_local = (np.asarray(target_points, dtype=np.float64) - tcp) @ rotation
    environment_local = (
        np.asarray(environment_points, dtype=np.float64) - tcp
    ) @ rotation

    length = float(finger_length_m)
    half_width = float(width_m) * 0.5
    half_height = float(height_m) * 0.5
    target_inside = (
        (target_local[:, 0] >= -length)
        & (target_local[:, 0] <= 0.0)
        & (np.abs(target_local[:, 1]) <= half_width)
        & (np.abs(target_local[:, 2]) <= half_height)
    )
    environment_inside = (
        (environment_local[:, 0] >= -length)
        & (environment_local[:, 0] <= 0.0)
        & (np.abs(environment_local[:, 1]) <= half_width)
        & (np.abs(environment_local[:, 2]) <= half_height)
    )
    finger_z = np.abs(environment_local[:, 2]) <= float(finger_height_m) * 0.5
    finger_x = (environment_local[:, 0] >= -length) & (
        environment_local[:, 0] <= 0.0
    )
    left_finger = (environment_local[:, 1] >= half_width) & (
        environment_local[:, 1] <= half_width + float(finger_width_m)
    )
    right_finger = (environment_local[:, 1] <= -half_width) & (
        environment_local[:, 1] >= -half_width - float(finger_width_m)
    )
    finger_collision = finger_x & finger_z & (left_finger | right_finger)

    target_count = int(np.count_nonzero(target_inside))
    environment_count = int(np.count_nonzero(environment_inside))
    finger_count = int(np.count_nonzero(finger_collision))
    reason = "safe"
    if approach_angle > float(maximum_approach_angle_deg):
        reason = "approach_angle"
    elif clearance < float(minimum_clearance_m):
        reason = "fingertip_clearance"
    elif target_count < int(minimum_target_points):
        reason = "target_occupancy"
    elif environment_count > int(maximum_environment_points):
        reason = "environment_between_jaws"
    elif finger_count > int(maximum_environment_points):
        reason = "finger_environment_collision"
    return GraspSafetyResult(
        safe=reason == "safe",
        reason=reason,
        approach_angle_deg=approach_angle,
        fingertip_clearance_m=clearance,
        target_points_inside=target_count,
        environment_points_inside=environment_count,
        finger_environment_points=finger_count,
    )

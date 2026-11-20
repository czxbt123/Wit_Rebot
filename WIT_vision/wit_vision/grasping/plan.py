"""Pure geometry for converting vision grasps into robot TCP waypoints."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from wit_vision.geometry.transforms import make_transform, validate_transform


@dataclass(frozen=True)
class GraspWaypoints:
    base_from_tcp_pregrasp: np.ndarray
    base_from_tcp_grasp: np.ndarray
    base_from_tcp_lift: np.ndarray
    approach_base: np.ndarray
    support_normal_base: np.ndarray


def safe_color_candidates(document: dict) -> list[dict]:
    """Return post-filter candidates expressed in the color frame.

    Diagnostic candidates are intentionally never considered here because they
    may have failed support-clearance or semantic-environment checks.
    """

    frames = document.get("frames")
    if not isinstance(frames, dict):
        raise ValueError("GraspNet result has no frames mapping")
    candidates = frames.get("color_optical_frame")
    if not isinstance(candidates, list) or not candidates:
        raise RuntimeError(
            "result has no safe color_optical_frame candidate; "
            "diagnostic candidates are not plannable"
        )
    values = [candidate for candidate in candidates if isinstance(candidate, dict)]
    if not values:
        raise RuntimeError("result contains no valid safe color candidate")
    return sorted(values, key=lambda candidate: int(candidate.get("rank", 1 << 30)))


def select_safe_color_candidate(document: dict, rank: int = 1) -> dict:
    """Select one safe color-frame candidate by rank."""

    if rank < 1:
        raise ValueError("grasp rank must be at least 1")
    candidates = safe_color_candidates(document)
    for candidate in candidates:
        if int(candidate.get("rank", -1)) == rank:
            return candidate
    raise ValueError(f"safe grasp rank {rank} does not exist")


def candidate_to_camera_tcp(candidate: dict) -> np.ndarray:
    """Convert a serialized GraspNet row to the physical fingertip TCP pose."""

    rotation = np.asarray(candidate["rotation"], dtype=np.float64)
    translation = np.asarray(candidate["translation_m"], dtype=np.float64)
    depth = float(candidate["depth_m"])
    if depth < 0.0 or not np.isfinite(depth):
        raise ValueError("grasp insertion depth must be finite and non-negative")
    tcp_translation = translation + depth * rotation[:, 0]
    return make_transform(rotation, tcp_translation)


def make_grasp_waypoints(
    base_from_gripper: np.ndarray,
    gripper_from_color_camera: np.ndarray,
    color_camera_from_tcp: np.ndarray,
    color_camera_from_depth_camera: np.ndarray,
    support_normal_depth: np.ndarray,
    pregrasp_distance_m: float,
    lift_distance_m: float,
) -> GraspWaypoints:
    """Build pregrasp, grasp and lift TCP poses in ``base_link``."""

    base_from_gripper = validate_transform(base_from_gripper)
    gripper_from_color_camera = validate_transform(gripper_from_color_camera)
    color_camera_from_tcp = validate_transform(color_camera_from_tcp)
    color_camera_from_depth_camera = validate_transform(
        color_camera_from_depth_camera
    )
    if pregrasp_distance_m <= 0.0 or lift_distance_m <= 0.0:
        raise ValueError("pregrasp and lift distances must be positive")
    normal_depth = np.asarray(support_normal_depth, dtype=np.float64).reshape(-1)
    if normal_depth.shape != (3,) or not np.all(np.isfinite(normal_depth)):
        raise ValueError("support normal must contain three finite values")
    normal_norm = float(np.linalg.norm(normal_depth))
    if normal_norm < 1e-9:
        raise ValueError("support normal must be non-zero")
    normal_depth /= normal_norm

    base_from_color = base_from_gripper @ gripper_from_color_camera
    base_from_tcp = base_from_color @ color_camera_from_tcp
    approach_base = base_from_tcp[:3, 0].copy()
    approach_base /= np.linalg.norm(approach_base)
    support_normal_base = (
        base_from_color[:3, :3]
        @ color_camera_from_depth_camera[:3, :3]
        @ normal_depth
    )
    support_normal_base /= np.linalg.norm(support_normal_base)

    pregrasp = base_from_tcp.copy()
    pregrasp[:3, 3] -= float(pregrasp_distance_m) * approach_base
    lift = base_from_tcp.copy()
    lift[:3, 3] += float(lift_distance_m) * support_normal_base
    return GraspWaypoints(
        base_from_tcp_pregrasp=pregrasp,
        base_from_tcp_grasp=base_from_tcp,
        base_from_tcp_lift=lift,
        approach_base=approach_base,
        support_normal_base=support_normal_base,
    )

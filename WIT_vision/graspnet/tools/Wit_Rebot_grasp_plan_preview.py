#!/usr/bin/env python3
"""Convert one safe GraspNet result into a read-only IK/MeshCat preview.

This tool never opens a motor device and never sends a command to ``witd``.
It only reads the current J1--J6 feedback, solves IK, saves a plan and displays
the result in MeshCat.  The generated plan is deliberately not executable.
"""

from __future__ import annotations

import argparse
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import sys
import time
import hashlib

import numpy as np
import pinocchio as pin
import yaml


PROJECT_ROOT = Path(__file__).resolve().parents[3]
for package in ("", "WIT_vision", "WIT_pinocchio", "WIT_visualization"):
    path = str(PROJECT_ROOT / package)
    if path not in sys.path:
        sys.path.insert(0, path)

from wit_pinocchio.kinematics import (  # noqa: E402
    compute_fk,
    get_arm_joint_count,
    get_end_effector_frame_id,
    load_robot_model,
    pad_q_for_model,
    pos_rot_to_se3,
    solve_ik,
)
from wit_vision.runtime.robot_pose import (  # noqa: E402
    WitdRobotPoseSource,
    stationary_pair,
)
from wit_vision.geometry.transforms import rotation_error_deg  # noqa: E402
from wit_vision.camera.selection import selected_camera_paths  # noqa: E402
from wit_vision.grasping.collision import CollisionSweep  # noqa: E402
from WIT_commissioning.common.witd_launcher import active_payload  # noqa: E402
from wit_vision.grasping import (  # noqa: E402
    adaptive_fingertip_insertion,
    bounded_oblique_contact_descent,
    candidate_to_camera_tcp,
    evaluate_grasp_safety,
    fingertip_mesh,
    lift_tcp_for_front_mesh_clearance,
    load_stl_vertices,
    oblique_leading_edge_lowering,
    make_grasp_waypoints,
    orientation_perturbations,
    raised_environment_cloud,
    safe_color_candidates,
    select_safe_color_candidate,
)


RECORDS = PROJECT_ROOT / "WIT_vision/graspnet/records"
GRASPNET_CONFIG = PROJECT_ROOT / "WIT_vision/graspnet/config/graspnet.yaml"
GRASPNET_ROOT = PROJECT_ROOT / "WIT_vision/graspnet"


def _latest_result() -> Path:
    paths = sorted(
        (
            path
            for path in RECORDS.glob("live_grasp_*.json")
            if not path.name.endswith(".plan.json")
        ),
        key=lambda p: p.stat().st_mtime,
    )
    if not paths:
        raise FileNotFoundError(f"no live_grasp_*.json found in {RECORDS}")
    return paths[-1]


def _yaml(path: Path) -> dict:
    value = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    if not isinstance(value, dict):
        raise ValueError(f"{path}: expected a YAML mapping")
    return value


def _matrix(value: object, name: str) -> np.ndarray:
    matrix = np.asarray(value, dtype=np.float64)
    if matrix.shape != (4, 4) or not np.all(np.isfinite(matrix)):
        raise ValueError(f"{name} must be a finite 4x4 matrix")
    return matrix


def _parse_joints(value: str) -> np.ndarray:
    joints = np.asarray([float(part) for part in value.split(",")], dtype=np.float64)
    if joints.shape != (6,) or not np.all(np.isfinite(joints)):
        raise argparse.ArgumentTypeError("--joints-rad needs six comma-separated values")
    return joints


def _current_pose(endpoint: str, joints_override: np.ndarray | None):
    model = load_robot_model()
    arm_joint_count = get_arm_joint_count(model)
    if arm_joint_count != 6:
        raise ValueError("grasp preview requires a six-axis arm")
    if joints_override is not None:
        joints = joints_override
        _, _, base_from_gripper = compute_fk(
            model, pad_q_for_model(model, joints, controlled_joints=6)
        )
        return model, joints, base_from_gripper, "offline_joint_override"

    source = WitdRobotPoseSource(endpoint)
    last_error = None
    for _ in range(5):
        first = source.read()
        time.sleep(0.15)
        second = source.read()
        try:
            # Panthera MIT feedback is quantized and can briefly report about
            # 0.03--0.04 rad/s while the measured joint position is holding.
            # Keep the joint-drift gate strict and use the speed only as a
            # coarse guard against genuine motion.
            stationary_pair(
                first,
                second,
                maximum_speed_rad_s=0.05,
                maximum_joint_delta_rad=0.002,
            )
            return (
                model,
                second.joints_rad,
                second.base_from_gripper,
                second.runtime_state,
            )
        except RuntimeError as error:
            last_error = error
            time.sleep(0.20)
    raise RuntimeError(f"robot did not settle for grasp preview: {last_error}")


def _solve_waypoints(model, current_joints: np.ndarray, waypoints):
    frame_id = get_end_effector_frame_id(model)
    data = model.createData()
    solved = []
    seed = current_joints.copy()
    for name, transform in (
        ("pregrasp", waypoints.base_from_tcp_pregrasp),
        ("grasp", waypoints.base_from_tcp_grasp),
        ("lift", waypoints.base_from_tcp_lift),
    ):
        result = solve_ik(
            model,
            data,
            frame_id,
            pos_rot_to_se3(transform[:3, 3], transform[:3, :3]),
            seed,
            controlled_joints=6,
            position_only=False,
        )
        q_full = pad_q_for_model(model, result.q, controlled_joints=6)
        _, actual_rotation, actual_transform = compute_fk(model, q_full)
        position_error = float(
            np.linalg.norm(actual_transform[:3, 3] - transform[:3, 3])
        )
        rotation_error = rotation_error_deg(actual_rotation, transform[:3, :3])
        solved.append(
            {
                "name": name,
                "result": result,
                "target": transform,
                "position_error_m": position_error,
                "rotation_error_deg": rotation_error,
            }
        )
        if not result.success:
            return solved, False
        seed = result.q
    return solved, True


def _covered_by_validated_pose(pose, validated, post):
    """Only a better, collision-checked TCP pose may suppress a similar one."""
    distance = float(post["nms_translation_threshold_m"])
    cosine = np.cos(np.deg2rad(float(post["nms_rotation_threshold_deg"])))
    for attempt in validated:
        other = attempt["camera_from_tcp"]
        if np.linalg.norm(pose[:3, 3] - other[:3, 3]) > distance:
            continue
        for _, variant in _orientation_variants(pose):
            relative = other[:3, :3].T @ variant[:3, :3]
            if (np.trace(relative) - 1.0) / 2.0 >= cosine:
                return True
    return False


def _orientation_variants(color_camera_from_tcp: np.ndarray):
    yield "original", color_camera_from_tcp
    flipped = color_camera_from_tcp.copy()
    flipped[:3, :3] = flipped[:3, :3] @ np.diag([1.0, -1.0, -1.0])
    yield "jaw_symmetric_180deg", flipped


def _camera_tcp_for_orientation(
    candidate: dict,
    rotation_color: np.ndarray,
    document: dict,
    color_from_depth: np.ndarray,
    normal_depth: np.ndarray,
    support_clearance_margin_m: float,
    front_mesh_vertices: np.ndarray | None = None,
) -> tuple[np.ndarray, dict | None]:
    """Recompute ordinary-grasp insertion after an orientation change.

    Legacy and GraspNet records retain their historical fixed translation.
    New ordinary-grasp records carry a target-local pinch point, bottom height
    and requested insertion.  Recomputing the TCP here makes the downward
    insertion depend on the selected approach tilt rather than assuming every
    reachable orientation is vertical.
    """

    result = candidate_to_camera_tcp(candidate)
    result[:3, :3] = np.asarray(rotation_color, dtype=np.float64)
    statistics = document.get("statistics", {})
    required = (
        "pinch_center_depth_frame_m",
        "planned_pinch_height_over_support_m",
        "target_bottom_height_over_support_m",
        "requested_fingertip_insertion_m",
    )
    if not isinstance(statistics, dict) or any(
        key not in statistics for key in required
    ):
        result[:3, 3] += (
            color_from_depth[:3, :3]
            @ np.asarray(normal_depth, dtype=np.float64)
            * support_clearance_margin_m
        )
        return result, None

    pinch_depth = np.asarray(
        statistics["pinch_center_depth_frame_m"], dtype=np.float64
    )
    if pinch_depth.shape != (3,) or not np.all(np.isfinite(pinch_depth)):
        raise ValueError("ordinary grasp pinch centre must contain three finite values")
    approach_color = result[:3, 0]
    approach_depth = color_from_depth[:3, :3].T @ approach_color
    minimum_clearance_m = max(
        float(support_clearance_margin_m),
        float(statistics.get("minimum_fingertip_normal_clearance_m", 0.0)),
    )
    insertion = adaptive_fingertip_insertion(
        pinch_height_m=float(
            statistics["planned_pinch_height_over_support_m"]
        ),
        target_bottom_height_m=float(
            statistics["target_bottom_height_over_support_m"]
        ),
        approach=approach_depth,
        support_normal=np.asarray(normal_depth, dtype=np.float64),
        requested_insertion_m=float(
            statistics["requested_fingertip_insertion_m"]
        ),
        minimum_normal_clearance_m=minimum_clearance_m,
    )
    pinch_color = (
        color_from_depth[:3, :3] @ pinch_depth
        + color_from_depth[:3, 3]
    )
    result[:3, 3] = pinch_color + approach_color * insertion.applied_m
    estimated_front_face_lowering_m, approach_tilt_deg = oblique_leading_edge_lowering(
        approach_depth,
        np.asarray(normal_depth, dtype=np.float64),
        float(statistics.get("oblique_front_face_span_m", 0.0)),
    )
    # The complete front-finger STL already captures the leading edge for the
    # selected orientation. Applying the old span*sin(tilt) point-TCP
    # approximation as well double-counts that geometry and can drive a
    # 20--30 degree adjusted grasp 15--21 mm too low. Keep the approximation
    # only as a fallback when no front mesh is available.
    front_face_lowering_m = (
        estimated_front_face_lowering_m
        if front_mesh_vertices is None
        else 0.0
    )
    normal_color = color_from_depth[:3, :3] @ np.asarray(
        normal_depth, dtype=np.float64
    )
    normal_color /= np.linalg.norm(normal_color)
    result[:3, 3] -= normal_color * front_face_lowering_m
    diagnostics = {
        "requested_m": insertion.requested_m,
        "applied_m": insertion.applied_m,
        "inward_support_normal_cosine": insertion.inward_normal_cosine,
        "available_normal_clearance_m": (
            insertion.available_normal_clearance_m
        ),
        "minimum_normal_clearance_m": minimum_clearance_m,
        "approach_tilt_deg": approach_tilt_deg,
        "estimated_oblique_front_face_lowering_m": (
            estimated_front_face_lowering_m
        ),
        "oblique_front_face_lowering_m": front_face_lowering_m,
        "oblique_front_face_lowering_source": (
            "span_fallback_without_mesh"
            if front_mesh_vertices is None
            else "disabled_complete_front_mesh_authoritative"
        ),
    }
    if front_mesh_vertices is not None:
        support = document.get("target", {}).get("support_surface", {})
        if support.get("offset") is None:
            raise ValueError("ordinary grasp is missing its support-plane offset")
        rotation_depth = color_from_depth[:3, :3].T @ result[:3, :3]
        tcp_depth = color_from_depth[:3, :3].T @ (
            result[:3, 3] - color_from_depth[:3, 3]
        )
        local_support_height_m = float(
            statistics.get(
                "target_local_support_height_over_plane_m",
                max(
                    float(statistics["target_bottom_height_over_support_m"]),
                    0.0,
                ),
            )
        )
        front_mesh_clearance_m = float(
            statistics.get(
                "minimum_front_mesh_clearance_from_target_bottom_m",
                minimum_clearance_m,
            )
        )
        oblique_contact_descent_m = bounded_oblique_contact_descent(
            front_face_lowering_m,
            float(statistics.get("oblique_additional_descent_gain", 0.0)),
            float(statistics.get("oblique_additional_descent_maximum_m", 0.0)),
        )
        effective_front_mesh_clearance_m = (
            front_mesh_clearance_m - oblique_contact_descent_m
        )
        # The object-local grasp geometry has already selected the desired
        # fingertip enclosure.  Mesh validation is deliberately one-sided:
        # it may lift the hand away from the support, but it must never pull a
        # valid target pose farther down toward the table.  The previous
        # contact-lowering pass silently changed a 75% enclosure into a much
        # deeper grasp after the RGB-D calculation had completed.
        mesh_lowering_m = 0.0
        minimum_mesh_height_before_lowering_m = float(
            np.min(
                (front_mesh_vertices @ rotation_depth.T + tcp_depth)
                @ np.asarray(normal_depth, dtype=np.float64)
                + float(support["offset"])
            )
        )
        shifted_depth, mesh_lift_m, minimum_mesh_height_m = (
            lift_tcp_for_front_mesh_clearance(
                tcp_depth,
                rotation_depth,
                front_mesh_vertices,
                np.asarray(normal_depth, dtype=np.float64),
                float(support["offset"]),
                local_support_height_m,
                effective_front_mesh_clearance_m,
            )
        )
        result[:3, 3] = (
            color_from_depth[:3, :3] @ shifted_depth
            + color_from_depth[:3, 3]
        )
        diagnostics["front_mesh_normal_lift_m"] = mesh_lift_m
        diagnostics["oblique_additional_contact_descent_m"] = (
            oblique_contact_descent_m
        )
        diagnostics["effective_front_mesh_clearance_m"] = (
            effective_front_mesh_clearance_m
        )
        diagnostics["front_mesh_contact_lowering_m"] = mesh_lowering_m
        diagnostics["front_mesh_minimum_height_before_contact_lowering_m"] = (
            minimum_mesh_height_before_lowering_m
        )
        diagnostics["front_mesh_minimum_height_before_lift_m"] = (
            minimum_mesh_height_m
        )
        diagnostics["front_mesh_minimum_height_after_lift_m"] = (
            minimum_mesh_height_m + mesh_lift_m
        )
    return result, diagnostics


def _joint_path_cost(current_joints: np.ndarray, solved: list[dict]) -> float:
    previous = current_joints
    cost = 0.0
    for item in solved:
        cost += float(np.linalg.norm(item["result"].q - previous))
        previous = item["result"].q
    return cost


def _tabletop_task_axes(
    target_cloud: np.ndarray,
    support_normal_depth: np.ndarray,
) -> tuple[np.ndarray, np.ndarray]:
    """Estimate the object's long/short axes in the fitted support plane."""

    points = np.asarray(target_cloud, dtype=np.float64)
    normal = np.asarray(support_normal_depth, dtype=np.float64)
    if points.ndim != 2 or points.shape[1] != 3 or len(points) < 16:
        raise ValueError("target cloud needs at least 16 finite XYZ points")
    if not np.all(np.isfinite(points)) or not np.all(np.isfinite(normal)):
        raise ValueError("target cloud and support normal must be finite")
    normal /= np.linalg.norm(normal)
    centered = points - np.median(points, axis=0)
    planar = centered - np.outer(centered @ normal, normal)
    eigenvalues, eigenvectors = np.linalg.eigh(planar.T @ planar)
    if float(eigenvalues[-1]) < 1e-12:
        raise ValueError("target cloud has no stable in-plane principal axis")
    long_axis = eigenvectors[:, -1]
    long_axis -= normal * float(long_axis @ normal)
    long_axis /= np.linalg.norm(long_axis)
    short_axis = np.cross(normal, long_axis)
    short_axis /= np.linalg.norm(short_axis)
    return long_axis, short_axis


def _task_pose_metrics(
    attempt: dict,
    color_from_depth: np.ndarray,
    support_normal_depth: np.ndarray,
    target_long_axis_depth: np.ndarray,
    target_short_axis_depth: np.ndarray,
    longitudinal_lower_m: float,
    longitudinal_upper_m: float,
) -> dict:
    """Measure tabletop approach and jaw alignment for one planned TCP pose."""

    depth_from_color_rotation = np.asarray(
        color_from_depth[:3, :3], dtype=np.float64
    ).T
    rotation_depth = depth_from_color_rotation @ np.asarray(
        attempt["camera_from_tcp"][:3, :3], dtype=np.float64
    )
    normal = np.asarray(support_normal_depth, dtype=np.float64)
    normal /= np.linalg.norm(normal)
    short_axis = np.asarray(target_short_axis_depth, dtype=np.float64)
    short_axis /= np.linalg.norm(short_axis)
    long_axis = np.asarray(target_long_axis_depth, dtype=np.float64)
    long_axis /= np.linalg.norm(long_axis)
    approach = rotation_depth[:, 0]
    closing_axis = rotation_depth[:, 1]
    approach_angle_deg = math.degrees(
        math.acos(float(np.clip(approach @ -normal, -1.0, 1.0)))
    )
    # Parallel jaws are symmetric under a 180 degree closing-axis reversal.
    closing_axis_error_deg = math.degrees(
        math.acos(float(np.clip(abs(closing_axis @ short_axis), -1.0, 1.0)))
    )
    depth_from_color = np.linalg.inv(np.asarray(color_from_depth, dtype=np.float64))
    tcp_depth = depth_from_color @ np.asarray(
        attempt["camera_from_tcp"], dtype=np.float64
    )
    longitudinal_position_m = float(tcp_depth[:3, 3] @ long_axis)
    longitudinal_span_m = longitudinal_upper_m - longitudinal_lower_m
    longitudinal_fraction = (
        (longitudinal_position_m - longitudinal_lower_m) / longitudinal_span_m
        if longitudinal_span_m > 1e-9
        else 0.5
    )
    return {
        "approach_angle_from_support_normal_deg": approach_angle_deg,
        "closing_axis_error_from_target_short_axis_deg": closing_axis_error_deg,
        "longitudinal_fraction": longitudinal_fraction,
        "longitudinal_position_m": longitudinal_position_m,
    }


def _shift_tcp_to_target_longitudinal_fraction(
    camera_from_tcp: np.ndarray,
    color_from_depth: np.ndarray,
    target_cloud: np.ndarray,
    target_long_axis_depth: np.ndarray,
    preferred_fraction: float,
    maximum_shift_m: float,
) -> tuple[np.ndarray, float]:
    """Move a candidate along the object's long axis, preserving its pose."""

    pose = np.asarray(camera_from_tcp, dtype=np.float64).copy()
    long_axis = np.asarray(target_long_axis_depth, dtype=np.float64)
    long_axis /= np.linalg.norm(long_axis)
    projections = np.asarray(target_cloud, dtype=np.float64) @ long_axis
    lower_m, upper_m = np.quantile(projections, [0.05, 0.95])
    desired_m = float(lower_m + preferred_fraction * (upper_m - lower_m))
    depth_from_color = np.linalg.inv(np.asarray(color_from_depth, dtype=np.float64))
    tcp_depth = depth_from_color @ pose
    current_m = float(tcp_depth[:3, 3] @ long_axis)
    shift_m = float(np.clip(desired_m - current_m, -maximum_shift_m, maximum_shift_m))
    pose[:3, 3] += color_from_depth[:3, :3] @ (long_axis * shift_m)
    return pose, shift_m


def _annotate_and_filter_task_poses(
    attempts: list[dict],
    input_path: Path,
    color_from_depth: np.ndarray,
    support_normal_depth: np.ndarray,
    config: dict,
) -> tuple[list[dict], list[dict], dict]:
    """Apply task-level tabletop pose constraints before whole-arm planning."""

    settings = config.get("task_pose_constraints", {})
    statistics = {
        "enabled": bool(settings.get("enabled", True)),
        "evaluated": 0,
        "approach_angle_removed": 0,
        "closing_axis_alignment_removed": 0,
        "unavailable_reason": None,
    }
    if not statistics["enabled"]:
        return attempts, [], statistics
    capture_path = input_path.with_suffix(".npz")
    if not capture_path.is_file():
        statistics["unavailable_reason"] = f"capture not found: {capture_path}"
        return attempts, [], statistics
    with np.load(capture_path) as capture:
        target_cloud = np.asarray(capture["target_cloud"], dtype=np.float64)
    try:
        long_axis, short_axis = _tabletop_task_axes(
            target_cloud, support_normal_depth
        )
    except ValueError as error:
        statistics["unavailable_reason"] = str(error)
        return attempts, [], statistics
    maximum_approach = float(settings.get("maximum_approach_angle_deg", 60.0))
    maximum_closing_error = float(
        settings.get("maximum_closing_axis_error_deg", 55.0)
    )
    minimum_longitudinal_fraction = float(
        settings.get("minimum_longitudinal_fraction", 0.25)
    )
    maximum_longitudinal_fraction = float(
        settings.get("maximum_longitudinal_fraction", 0.75)
    )
    planning_clearance_m = float(
        config.get("execution", {}).get(
            "planning_fingertip_clearance_m",
            config.get("execution", {}).get("fingertip_clearance_m", -0.003),
        )
    )
    longitudinal_lower_m, longitudinal_upper_m = np.quantile(
        target_cloud @ long_axis, [0.05, 0.95]
    )
    kept = []
    rejected = []
    for attempt in attempts:
        metrics = _task_pose_metrics(
            attempt,
            color_from_depth,
            support_normal_depth,
            long_axis,
            short_axis,
            float(longitudinal_lower_m),
            float(longitudinal_upper_m),
        )
        # Keep the limits next to every accepted pose so the final automatic
        # selector can compare how close a candidate is to the task boundary.
        # A pose at 59 degrees must not be treated as almost equivalent to a
        # 25 degree pose merely because both pass a 60 degree hard gate.
        metrics["maximum_approach_angle_deg"] = maximum_approach
        metrics["maximum_closing_axis_error_deg"] = maximum_closing_error
        attempt["task_pose_metrics"] = metrics
        statistics["evaluated"] += 1
        reasons = []
        if metrics["approach_angle_from_support_normal_deg"] > maximum_approach:
            statistics["approach_angle_removed"] += 1
            reasons.append("approach_angle")
        if (
            metrics["closing_axis_error_from_target_short_axis_deg"]
            > maximum_closing_error
        ):
            statistics["closing_axis_alignment_removed"] += 1
            reasons.append("closing_axis_alignment")
        if not (
            minimum_longitudinal_fraction
            <= metrics["longitudinal_fraction"]
            <= maximum_longitudinal_fraction
        ):
            statistics.setdefault("longitudinal_position_removed", 0)
            statistics["longitudinal_position_removed"] += 1
            reasons.append("longitudinal_position")
        local_safety = attempt.get("safety_recheck") or {}
        local_clearance = local_safety.get("fingertip_clearance_m")
        if local_clearance is not None:
            metrics["local_fingertip_clearance_m"] = float(local_clearance)
            if float(local_clearance) < planning_clearance_m:
                statistics.setdefault("planning_clearance_removed", 0)
                statistics["planning_clearance_removed"] += 1
                reasons.append("planning_clearance")
        if reasons:
            rejected.append(
                {
                    "rank": attempt["candidate_rank"],
                    "orientation": attempt["orientation_variant"],
                    "reasons": reasons,
                    "metrics": metrics,
                }
            )
        else:
            kept.append(attempt)
    statistics.update(
        {
            "maximum_approach_angle_deg": maximum_approach,
            "maximum_closing_axis_error_deg": maximum_closing_error,
            "minimum_longitudinal_fraction": minimum_longitudinal_fraction,
            "maximum_longitudinal_fraction": maximum_longitudinal_fraction,
            "planning_fingertip_clearance_m": planning_clearance_m,
            "target_long_axis_depth": long_axis.tolist(),
            "target_short_axis_depth": short_axis.tolist(),
            "accepted": len(kept),
        }
    )
    return kept, rejected, statistics


def _natural_attempt_cost(item: dict) -> dict[str, float]:
    """Return the auditable cost used to choose an automatic grasp pose.

    Collision and clearance remain hard gates.  Inside that safe set, task
    pose quality deliberately dominates arm travel: an awkward pose close to
    the allowed approach/jaw-axis limits must not win only because it saves a
    radian of joint motion.  Squared normalized terms strongly separate poses
    close to a task limit while preserving smooth ordering away from it.
    """

    adjustment = item.get("adjustment") or {}
    roll_deg = abs(float(adjustment.get("roll_deg", 0.0))) % 180.0
    # A parallel-jaw hand is geometrically symmetric after a 180 degree roll.
    # Score +150 deg as the natural equivalent of -30 deg instead of forcing a
    # long J6 rotation merely because the numerical Euler angle is larger.
    equivalent_roll_deg = min(roll_deg, 180.0 - roll_deg)
    tilt_deg = abs(float(adjustment.get("tilt_magnitude_deg", 0.0)))
    task_pose = item.get("task_pose_metrics") or {}
    approach_angle_deg = float(
        task_pose.get("approach_angle_from_support_normal_deg", 0.0)
    )
    closing_axis_error_deg = float(
        task_pose.get("closing_axis_error_from_target_short_axis_deg", 0.0)
    )
    longitudinal_fraction = float(task_pose.get("longitudinal_fraction", 0.5))
    maximum_approach_deg = max(
        float(task_pose.get("maximum_approach_angle_deg", 60.0)), 1.0
    )
    maximum_closing_error_deg = max(
        float(task_pose.get("maximum_closing_axis_error_deg", 55.0)), 1.0
    )
    joint_path_cost = 0.35 * float(item["cost"])
    approach_cost = 2.0 * (approach_angle_deg / maximum_approach_deg) ** 2
    closing_axis_cost = 3.0 * (
        closing_axis_error_deg / maximum_closing_error_deg
    ) ** 2
    roll_cost = equivalent_roll_deg / 90.0
    tilt_cost = tilt_deg / 90.0
    longitudinal_cost = 2.0 * abs(longitudinal_fraction - 0.5)
    natural_cost = (
        joint_path_cost
        + approach_cost
        + closing_axis_cost
        + roll_cost
        + tilt_cost
        + longitudinal_cost
    )
    minimum_joint_margin_value = (item.get("kinematic_metrics") or {}).get(
        "minimum_joint_limit_margin_rad", 1.0
    )
    minimum_joint_margin_rad = (
        1.0
        if minimum_joint_margin_value is None
        else float(minimum_joint_margin_value)
    )
    if minimum_joint_margin_rad < 0.15:
        joint_limit_cost = 5.0 * (0.15 - minimum_joint_margin_rad)
        natural_cost += joint_limit_cost
    else:
        joint_limit_cost = 0.0

    return {
        "total": natural_cost,
        "joint_path": joint_path_cost,
        "approach": approach_cost,
        "closing_axis": closing_axis_cost,
        "roll": roll_cost,
        "tilt": tilt_cost,
        "longitudinal": longitudinal_cost,
        "joint_limit": joint_limit_cost,
    }


def _natural_attempt_key(item: dict) -> tuple[float, float, float, int]:
    """Order collision-free candidates without requiring operator choice."""

    costs = _natural_attempt_cost(item)
    task_pose = item.get("task_pose_metrics") or {}
    closing_axis_error_deg = float(
        task_pose.get("closing_axis_error_from_target_short_axis_deg", 0.0)
    )

    return (
        costs["total"],
        closing_axis_error_deg,
        -float(item["candidate_score"]),
        int(item["candidate_rank"]),
    )


def _make_attempt(
    candidate: dict,
    orientation_name: str,
    camera_from_tcp: np.ndarray,
    base_from_gripper: np.ndarray,
    gripper_from_color: np.ndarray,
    color_from_depth: np.ndarray,
    normal_depth: np.ndarray,
    model,
    current_joints: np.ndarray,
    pregrasp_distance_m: float,
    lift_distance_m: float,
    *,
    orientation_source: str,
    adjustment: dict | None = None,
    safety_recheck: dict | None = None,
    adaptive_insertion: dict | None = None,
) -> dict:
    waypoints = make_grasp_waypoints(
        base_from_gripper,
        gripper_from_color,
        camera_from_tcp,
        color_from_depth,
        normal_depth,
        pregrasp_distance_m,
        lift_distance_m,
    )
    solved, success = _solve_waypoints(model, current_joints, waypoints)
    kinematic_metrics = None
    if success:
        grasp_q = np.asarray(solved[1]["result"].q, dtype=np.float64)
        lower = np.asarray(model.lowerPositionLimit[:6], dtype=np.float64)
        upper = np.asarray(model.upperPositionLimit[:6], dtype=np.float64)
        finite = np.isfinite(lower) & np.isfinite(upper)
        margins = np.minimum(grasp_q - lower, upper - grasp_q)
        kinematic_metrics = {
            "minimum_joint_limit_margin_rad": (
                float(np.min(margins[finite])) if np.any(finite) else None
            ),
            "maximum_joint_move_from_observation_rad": float(
                np.max(np.abs(grasp_q - current_joints))
            ),
        }
    return {
        "candidate": candidate,
        "candidate_rank": int(candidate["rank"]),
        "candidate_score": float(candidate["score"]),
        "orientation_variant": orientation_name,
        "orientation_source": orientation_source,
        "adjustment": adjustment,
        "safety_recheck": safety_recheck,
        "adaptive_insertion": adaptive_insertion,
        "kinematic_metrics": kinematic_metrics,
        "camera_from_tcp": camera_from_tcp,
        "waypoints": waypoints,
        "solved": solved,
        "success": success,
        "cost": _joint_path_cost(current_joints, solved) if success else float("inf"),
    }


def _search_adjusted_orientation(
    candidates: list[dict],
    document: dict,
    input_path: Path,
    config: dict,
    base_from_gripper: np.ndarray,
    gripper_from_color: np.ndarray,
    color_from_depth: np.ndarray,
    normal_depth: np.ndarray,
    model,
    current_joints: np.ndarray,
    pregrasp_distance_m: float,
    lift_distance_m: float,
    support_clearance_margin_m: float,
    *,
    simple_dm: bool = False,
) -> tuple[list[dict], dict]:
    """Find several safe reachable orientations, preserving TCP XYZ.

    Returning the first IK success can select an unnecessary wrist roll with
    poor loaded tracking.  The caller already sorts successful attempts by
    total joint travel, so retain a bounded set and let that selector choose.
    """

    settings = config.get("reachability_adjustment", {})
    statistics = {
        "enabled": bool(settings.get("enabled", True)),
        "evaluated": 0,
        "approach_angle_removed": 0,
        "fingertip_clearance_removed": 0,
        "target_occupancy_removed": 0,
        "environment_between_jaws_removed": 0,
        "finger_environment_collision_removed": 0,
        "ik_failed": 0,
        "accepted": 0,
        "accepted_orientations": [],
        "simple_dm_geometric_recheck_skipped": bool(simple_dm),
    }
    if not statistics["enabled"]:
        return [], statistics
    color_rotation_from_depth = color_from_depth[:3, :3]
    perturbations = orientation_perturbations(
        float(settings.get("maximum_tilt_deg", 45.0)),
        float(settings.get("tilt_step_deg", 10.0)),
    )
    maximum_accepted = int(settings.get("maximum_accepted_orientations", 24))
    if not 1 <= maximum_accepted <= 64:
        raise ValueError("maximum accepted orientations must be within [1, 64]")
    accepted_attempts = []
    support_cfg = config.get("support_surface", {})
    mesh_cfg = support_cfg.get("tcp_mesh")
    left_mesh = right_mesh = None
    if isinstance(mesh_cfg, dict):
        mesh_translation = np.asarray(
            mesh_cfg.get("mesh_to_tcp_translation_m", [0.0, 0.0, 0.0]),
            dtype=np.float64,
        )
        if mesh_translation.shape != (3,):
            raise ValueError("mesh_to_tcp_translation_m must contain three values")
        left_mesh = load_stl_vertices(
            (GRASPNET_ROOT / mesh_cfg["left_finger"]).resolve()
        ) + mesh_translation
        right_mesh = load_stl_vertices(
            (GRASPNET_ROOT / mesh_cfg["right_finger"]).resolve()
        ) + mesh_translation

    # simple-DM exact candidates deliberately use a compact one-shot policy:
    # IK followed by the complete robot/scene collision sweep below.  Apply
    # that same policy to small reachability adjustments.  Previously these
    # adjusted candidates alone went through the stricter infinite-plane and
    # local point-cloud filter, so a reachable 10-degree wrist adjustment was
    # deleted even though the unadjusted simple-DM candidate was allowed.
    if simple_dm:
        for candidate in candidates:
            original = candidate_to_camera_tcp(candidate)
            front_mesh = (
                fingertip_mesh(
                    left_mesh,
                    right_mesh,
                    float(candidate["width_m"]),
                    float(mesh_cfg["support_tip_length_m"]),
                )
                if left_mesh is not None and right_mesh is not None
                else None
            )
            for name, delta, adjustment in perturbations:
                statistics["evaluated"] += 1
                adjusted, insertion_diagnostics = _camera_tcp_for_orientation(
                    candidate,
                    original[:3, :3] @ delta,
                    document,
                    color_from_depth,
                    normal_depth,
                    support_clearance_margin_m,
                    front_mesh,
                )
                attempt = _make_attempt(
                    candidate,
                    name,
                    adjusted,
                    base_from_gripper,
                    gripper_from_color,
                    color_from_depth,
                    normal_depth,
                    model,
                    current_joints,
                    pregrasp_distance_m,
                    lift_distance_m,
                    orientation_source="reachability_adjusted_simple_dm",
                    adjustment=adjustment,
                    adaptive_insertion=insertion_diagnostics,
                )
                if attempt["success"]:
                    statistics["accepted"] += 1
                    accepted_attempts.append(attempt)
                    statistics["accepted_orientations"].append(
                        {
                            "name": name,
                            "adjustment": adjustment,
                            "joint_path_cost_rad": float(attempt["cost"]),
                            "grasp_q6_rad": float(
                                attempt["solved"][1]["result"].q[5]
                            ),
                            "safety_policy": "full_robot_collision_sweep",
                        }
                    )
                    if len(accepted_attempts) >= maximum_accepted:
                        return accepted_attempts, statistics
                else:
                    statistics["ik_failed"] += 1
        return accepted_attempts, statistics

    capture_path = input_path.with_suffix(".npz")
    if not capture_path.is_file():
        statistics["unavailable_reason"] = f"capture not found: {capture_path}"
        return [], statistics
    # Current inference records keep target-specific diagnostics together
    # under ``target``.  Retain the legacy fallback so older captures remain
    # replayable, but never report a missing support normal merely because a
    # fresh record uses the current schema location.
    support = document.get("target", {}).get("support_surface", {})
    if not support:
        support = document.get("local_context", {}).get("support_surface", {})
    if support.get("normal_depth_frame") is None or support.get("offset") is None:
        statistics["unavailable_reason"] = "no fitted support plane"
        return [], statistics

    with np.load(capture_path) as capture:
        scene_cloud = np.asarray(capture["scene_cloud"], dtype=np.float64)
        target_cloud = np.asarray(capture["target_cloud"], dtype=np.float64)
    support_cfg = config["support_surface"]
    task_pose_cfg = config.get("task_pose_constraints", {})
    mesh_cfg = support_cfg["tcp_mesh"]
    context_cfg = config["targeting"]["local_context"]
    support_normal = np.asarray(support["normal_depth_frame"], dtype=np.float64)
    support_offset = float(support["offset"])
    local_context = document.get("local_context", {})
    target_center = local_context.get("target_center_depth_frame_m")
    if target_center is None:
        # Ordinary YOLO+geometry records do not run GraspNet's local-context
        # sampler.  Their segmented target cloud still provides the exact
        # centre needed to crop collision geometry for orientation adjustment.
        target_center = np.median(target_cloud, axis=0)
    target_long_axis, _ = _tabletop_task_axes(target_cloud, support_normal)
    preferred_longitudinal_fraction = float(
        task_pose_cfg.get("preferred_longitudinal_fraction", 0.50)
    )
    longitudinal_fractions = [
        float(value)
        for value in task_pose_cfg.get(
            "candidate_longitudinal_fractions", [0.30, 0.40, 0.50, 0.60, 0.70]
        )
    ]
    if not longitudinal_fractions or any(
        not 0.0 <= value <= 1.0 for value in longitudinal_fractions
    ):
        raise ValueError("candidate_longitudinal_fractions must be within [0, 1]")
    longitudinal_fractions.sort(
        key=lambda value: abs(value - preferred_longitudinal_fraction)
    )
    maximum_longitudinal_shift_m = float(
        task_pose_cfg.get("maximum_longitudinal_shift_m", 0.060)
    )
    environment_cloud = raised_environment_cloud(
        scene_cloud,
        target_cloud,
        np.asarray(target_center, dtype=np.float64),
        float(context_cfg["collision_radius_m"]),
        float(support_cfg["target_exclusion_distance_m"]),
        support_normal,
        support_offset,
        float(support_cfg["semantic_support_exclusion_height_m"]),
    )
    color_translation_from_depth = color_from_depth[:3, 3]

    for candidate in candidates:
        original = candidate_to_camera_tcp(candidate)
        fingers = fingertip_mesh(
            left_mesh,
            right_mesh,
            float(candidate["width_m"]),
            float(mesh_cfg["support_tip_length_m"]),
        )
        for name, delta, adjustment in perturbations:
            statistics["evaluated"] += 1
            oriented, insertion_diagnostics = _camera_tcp_for_orientation(
                candidate,
                original[:3, :3] @ delta,
                document,
                color_from_depth,
                normal_depth,
                support_clearance_margin_m,
                fingers,
            )
            for longitudinal_fraction in longitudinal_fractions:
                adjusted, longitudinal_shift_m = (
                    _shift_tcp_to_target_longitudinal_fraction(
                        oriented,
                        color_from_depth,
                        target_cloud,
                        target_long_axis,
                        longitudinal_fraction,
                        maximum_longitudinal_shift_m,
                    )
                )
                positioned_adjustment = dict(adjustment)
                positioned_adjustment["longitudinal_shift_m"] = longitudinal_shift_m
                positioned_adjustment["longitudinal_fraction"] = longitudinal_fraction
                tcp_depth = color_rotation_from_depth.T @ (
                    adjusted[:3, 3] - color_translation_from_depth
                )
                rotation_depth = color_rotation_from_depth.T @ adjusted[:3, :3]
                safety = evaluate_grasp_safety(
                    rotation_depth,
                    tcp_depth,
                    float(candidate["width_m"]),
                    float(candidate["height_m"]),
                    target_cloud,
                    environment_cloud,
                    fingers,
                    support_normal,
                    support_offset,
                    float(support_cfg["maximum_approach_angle_deg"]),
                    # tcp_depth already contains support_clearance_margin_m.
                    float(support_cfg["minimum_gripper_clearance_m"]),
                    float(support_cfg["finger_length_m"]),
                    float(support_cfg["finger_height_m"]),
                    float(support_cfg["finger_width_m"]),
                    int(support_cfg["minimum_target_points_inside"]),
                    int(support_cfg["maximum_environment_points_inside"]),
                )
                if not safety.safe:
                    statistics[f"{safety.reason}_removed"] += 1
                    continue
                variant_name = f"{name}_long{longitudinal_fraction:.2f}"
                attempt = _make_attempt(
                    candidate,
                    variant_name,
                    adjusted,
                    base_from_gripper,
                    gripper_from_color,
                    color_from_depth,
                    normal_depth,
                    model,
                    current_joints,
                    pregrasp_distance_m,
                    lift_distance_m,
                    orientation_source="reachability_adjusted",
                    adjustment=positioned_adjustment,
                    safety_recheck=safety.to_dict(),
                    adaptive_insertion=insertion_diagnostics,
                )
                if attempt["success"]:
                    statistics["accepted"] += 1
                    accepted_attempts.append(attempt)
                    statistics["accepted_orientations"].append(
                        {
                            "name": variant_name,
                            "adjustment": positioned_adjustment,
                            "joint_path_cost_rad": float(attempt["cost"]),
                            "grasp_q6_rad": float(
                                attempt["solved"][1]["result"].q[5]
                            ),
                        }
                    )
                    if len(accepted_attempts) >= maximum_accepted:
                        return accepted_attempts, statistics
                else:
                    statistics["ik_failed"] += 1
    return accepted_attempts, statistics


def _full_q(model, arm_q: np.ndarray, width_m: float, clearance_m: float) -> np.ndarray:
    value = pad_q_for_model(model, arm_q, controlled_joints=6)
    half_opening = float(np.clip(0.5 * width_m + clearance_m, 0.0, 0.05))
    if model.nq >= 8:
        value[6] = half_opening
        value[7] = -half_opening
    return value


def _segment(model, start: np.ndarray, stop: np.ndarray, count: int) -> list[np.ndarray]:
    return [pin.interpolate(model, start, stop, alpha) for alpha in np.linspace(0, 1, count)]


def _trajectory(model, current: np.ndarray, solved: list[dict], width_m: float):
    # Match the real sequence instead of blending the small jaw motion into the
    # final arm approach.  GraspNet width is the simulated contact opening; the
    # real J7 controller continues toward 0 rad and stops on measured contact.
    # Leave 15 mm per side so the fingers can descend around an object despite
    # the measured hand-eye residual.  The previous 5 mm/side margin was below
    # the calibration RMS and could push a bottle away before closing.
    preopen_clearance_m = 0.015
    current_full = _full_q(model, current, width_m, preopen_clearance_m)
    pre_open = _full_q(
        model, solved[0]["result"].q, width_m, preopen_clearance_m
    )
    grasp_open = _full_q(
        model, solved[1]["result"].q, width_m, preopen_clearance_m
    )
    grasp_contact = _full_q(model, solved[1]["result"].q, width_m, 0.0)
    lift_contact = _full_q(model, solved[2]["result"].q, width_m, 0.0)
    return (
        _segment(model, current_full, pre_open, 45)
        + _segment(model, pre_open, grasp_open, 20)[1:]
        # Close at a stationary TCP so the jaw motion is clearly visible.
        + _segment(model, grasp_open, grasp_contact, 18)[1:]
        + _segment(model, grasp_contact, lift_contact, 30)[1:]
        # Mirror the executor: replace, release, retreat and return.
        + _segment(model, lift_contact, grasp_contact, 30)[1:]
        + _segment(model, grasp_contact, grasp_open, 18)[1:]
        + _segment(model, grasp_open, pre_open, 20)[1:]
        + _segment(model, pre_open, current_full, 45)[1:]
    )


def _show_preview(model, trajectory: list[np.ndarray], solved: list[dict]) -> None:
    import meshcat.geometry as mcg
    from wit_visualization.meshcat.visualizer import Visualizer

    visualizer = Visualizer(open_browser=True)
    colors = {"pregrasp": 0x00AAFF, "grasp": 0xFF6600, "lift": 0x33CC33}
    for item in solved:
        name = item["name"]
        transform = item["target"]
        visualizer.meshcat[f"grasp_plan/{name}/frame"].set_object(mcg.triad(0.12))
        visualizer.meshcat[f"grasp_plan/{name}/frame"].set_transform(transform)
        visualizer.meshcat[f"grasp_plan/{name}/point"].set_object(
            mcg.Sphere(0.009), mcg.MeshLambertMaterial(color=colors[name])
        )
        visualizer.meshcat[f"grasp_plan/{name}/point"].set_transform(transform)
    tcp_path = [compute_fk(model, q)[0].tolist() for q in trajectory]
    visualizer.draw_path(tcp_path, "grasp_plan/tcp_path", color=0x7A3DF0)
    visualizer.update(trajectory[0])
    print("MeshCat 仅为仿真预演：未做完整碰撞检测，也没有发送电机命令。")
    input("浏览器模型加载完成后，按 Enter 开始播放轨迹……")
    while True:
        visualizer.play_trajectory(
            "grasp_preview_with_gripper", 0.060, trajectory
        )
        command = input("输入 R 重播；输入 Q 或直接按 Enter 关闭预演：").strip().lower()
        if command != "r":
            break


def _show_unreachable_preview(
    model,
    current_joints: np.ndarray,
    waypoints,
    width_m: float,
) -> None:
    """Show target frames even when no complete IK trajectory exists."""

    import meshcat.geometry as mcg
    from wit_visualization.meshcat.visualizer import Visualizer

    visualizer = Visualizer(open_browser=True)
    visualizer.update(_full_q(model, current_joints, width_m, 0.005))
    targets = (
        ("pregrasp", waypoints.base_from_tcp_pregrasp, 0x00AAFF),
        ("grasp", waypoints.base_from_tcp_grasp, 0xFF6600),
        ("lift", waypoints.base_from_tcp_lift, 0x33CC33),
    )
    points = []
    for name, transform, color in targets:
        visualizer.meshcat[f"grasp_unreachable/{name}/frame"].set_object(
            mcg.triad(0.12)
        )
        visualizer.meshcat[f"grasp_unreachable/{name}/frame"].set_transform(
            transform
        )
        visualizer.meshcat[f"grasp_unreachable/{name}/point"].set_object(
            mcg.Sphere(0.010), mcg.MeshLambertMaterial(color=color)
        )
        visualizer.meshcat[f"grasp_unreachable/{name}/point"].set_transform(
            transform
        )
        points.append(transform[:3, 3].tolist())
    visualizer.draw_path(points, "grasp_unreachable/target_path", color=0xCC3333)
    print(
        "MeshCat 诊断：目标坐标系已显示，但不存在完整可达 IK 轨迹；"
        "机械臂保持在当前仿真姿态。"
    )
    input("检查不可达目标后按 Enter，随后机械臂将按外层流程安全回零……")


def _serialize_item(item: dict) -> dict:
    result = item["result"]
    return {
        "name": item["name"],
        "base_from_tcp": item["target"].tolist(),
        "arm_joints_rad": result.q.tolist(),
        "ik_success": bool(result.success),
        "ik_combined_error": float(result.error),
        "ik_iterations": int(result.iterations),
        "fk_position_error_m": item["position_error_m"],
        "fk_rotation_error_deg": item["rotation_error_deg"],
    }


def arguments() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, help="GraspNet live_grasp JSON")
    parser.add_argument(
        "--rank",
        type=int,
        default=0,
        help="safe candidate rank; 0 automatically tests every safe candidate",
    )
    parser.add_argument("--endpoint", default="127.0.0.1:8765")
    parser.add_argument("--hand-eye", type=Path, help="defaults to the selected camera calibration")
    parser.add_argument("--pregrasp-distance", type=float, default=0.08)
    parser.add_argument("--lift-distance", type=float, default=0.08)
    parser.add_argument(
        "--support-clearance-margin",
        type=float,
        default=0.005,
        help="raise every TCP waypoint along the fitted support normal [m]",
    )
    parser.add_argument("--joints-rad", type=_parse_joints)
    parser.add_argument("--payload", type=Path, help="Optional measured payload and collision boxes")
    parser.add_argument(
        "--simple-dm",
        action="store_true",
        help="Use DM-style one-shot grasping without the approximate infinite support-plane sweep",
    )
    parser.add_argument("--output", type=Path)
    parser.add_argument("--no-viewer", action="store_true")
    return parser.parse_args()


def main() -> int:
    args = arguments()
    if args.rank < 0:
        raise ValueError("--rank must be zero (auto) or a positive rank")
    if not math.isfinite(args.pregrasp_distance) or args.pregrasp_distance <= 0:
        raise ValueError("--pregrasp-distance must be positive")
    if not math.isfinite(args.lift_distance) or args.lift_distance <= 0:
        raise ValueError("--lift-distance must be positive")
    if (
        not math.isfinite(args.support_clearance_margin)
        or not 0.0 <= args.support_clearance_margin <= 0.020
    ):
        raise ValueError("--support-clearance-margin must be within [0, 0.020] m")

    input_path = (args.input or _latest_result()).expanduser().resolve()
    output_path = (
        args.output.expanduser().resolve()
        if args.output
        else input_path.with_name(input_path.stem + ".plan.json")
    )
    document = json.loads(input_path.read_text(encoding="utf-8"))
    if document.get("target_role", "grasp") != "grasp":
        raise ValueError("destination localization result cannot be used as a grasp plan")
    candidates = (
        safe_color_candidates(document)
        if args.rank == 0
        else [select_safe_color_candidate(document, args.rank)]
    )
    support = document.get("target", {}).get("support_surface", {})
    if not support:
        support = document.get("local_context", {}).get("support_surface", {})
    normal_depth = support.get("normal_depth_frame")
    if normal_depth is None:
        raise RuntimeError("result has no fitted support-surface normal")

    graspnet_config = _yaml(GRASPNET_CONFIG)
    if args.hand_eye is None or os.environ.get("WIT_CAMERA_ROOT", "").strip():
        camera_config, factory_rgbd, _ = selected_camera_paths(graspnet_config)
        if args.hand_eye is None:
            args.hand_eye = camera_config.parent.parent / "calibration/hand_eye.yaml"
    else:
        factory_rgbd = args.hand_eye.expanduser().resolve().parent / "factory_rgbd.yaml"
    hand_eye = _yaml(args.hand_eye)
    gripper_from_color = _matrix(
        hand_eye.get("selected", {}).get("gripper_from_camera"),
        "selected.gripper_from_camera",
    )
    rgbd = _yaml(factory_rgbd)
    color_from_depth = _matrix(rgbd.get("depth_to_color"), "depth_to_color")
    support_cfg = graspnet_config["support_surface"]
    mesh_cfg = support_cfg["tcp_mesh"]
    mesh_translation = np.asarray(
        mesh_cfg.get("mesh_to_tcp_translation_m", [0.0, 0.0, 0.0]),
        dtype=np.float64,
    )
    if mesh_translation.shape != (3,):
        raise ValueError("mesh_to_tcp_translation_m must contain three values")
    left_front_mesh = load_stl_vertices(
        (GRASPNET_ROOT / mesh_cfg["left_finger"]).resolve()
    ) + mesh_translation
    right_front_mesh = load_stl_vertices(
        (GRASPNET_ROOT / mesh_cfg["right_finger"]).resolve()
    ) + mesh_translation
    model, current_joints, base_from_gripper, runtime_state = _current_pose(
        args.endpoint, args.joints_rad
    )
    active = _yaml(PROJECT_ROOT / "configs/active.yaml")
    description = _yaml(PROJECT_ROOT / active["robot_profile"])["description"]
    urdf_path = (PROJECT_ROOT / description["urdf"]).resolve()
    base_from_depth = base_from_gripper @ gripper_from_color @ color_from_depth
    normal_base = base_from_depth[:3, :3] @ np.asarray(normal_depth, dtype=float)
    support_offset = float(support["offset"]) - float(normal_base @ base_from_depth[:3, 3])

    attempts = []
    for candidate in candidates:
        camera_from_tcp = candidate_to_camera_tcp(candidate)
        front_mesh = fingertip_mesh(
            left_front_mesh,
            right_front_mesh,
            float(candidate["width_m"]),
            float(mesh_cfg["support_tip_length_m"]),
        )
        for variant_name, variant_camera_from_tcp in _orientation_variants(
            camera_from_tcp
        ):
            variant_camera_from_tcp, insertion_diagnostics = (
                _camera_tcp_for_orientation(
                    candidate,
                    variant_camera_from_tcp[:3, :3],
                    document,
                    color_from_depth,
                    np.asarray(normal_depth, dtype=np.float64),
                    args.support_clearance_margin,
                    front_mesh,
                )
            )
            attempts.append(
                _make_attempt(
                    candidate,
                    variant_name,
                    variant_camera_from_tcp,
                    base_from_gripper,
                    gripper_from_color,
                    color_from_depth,
                    np.asarray(normal_depth, dtype=np.float64),
                    model,
                    current_joints,
                    args.pregrasp_distance,
                    args.lift_distance,
                    orientation_source="graspnet_exact",
                    adaptive_insertion=insertion_diagnostics,
                )
            )

    successful = [attempt for attempt in attempts if attempt["success"]]
    # Search safe nearby orientations for every GraspNet candidate. Exact IK
    # alone is insufficient: a small roll can improve object enclosure and
    # eliminate a support collision without moving the grasp centre.
    search_statistics = {
        "enabled": False,
        "reason": "all requested candidates have an exact IK solution",
        "per_candidate": [],
    }
    # Nearby orientations are not merely an IK fallback. An exact GraspNet
    # pose may solve IK yet collide during approach/closure/lift, while a
    # small roll or tilt of the same grasp centre is both natural and fully
    # collision-free. Generate bounded alternatives for every candidate and
    # let the whole-arm sweep below remain the hard acceptance gate.
    for candidate in candidates:
        candidate_rank = int(candidate["rank"])
        if args.simple_dm and any(
            attempt["candidate_rank"] == candidate_rank
            and attempt["orientation_source"] == "graspnet_exact"
            for attempt in successful
        ):
            continue
        adjusted, candidate_statistics = _search_adjusted_orientation(
            [candidate],
            document,
            input_path,
            graspnet_config,
            base_from_gripper,
            gripper_from_color,
            color_from_depth,
            np.asarray(normal_depth, dtype=np.float64),
            model,
            current_joints,
            args.pregrasp_distance,
            args.lift_distance,
            args.support_clearance_margin,
            simple_dm=args.simple_dm,
        )
        candidate_statistics = dict(candidate_statistics)
        candidate_statistics["candidate_rank"] = candidate_rank
        search_statistics["per_candidate"].append(candidate_statistics)
        search_statistics["enabled"] = (
            search_statistics["enabled"]
            or bool(candidate_statistics.get("enabled", False))
        )
        successful.extend(adjusted)
    if search_statistics["per_candidate"]:
        search_statistics["reason"] = (
            "searched bounded safe local orientations for every candidate"
        )
    if args.simple_dm:
        task_pose_rejections = []
        task_pose_statistics = {
            "enabled": False,
            "reason": "simple_dm uses its deterministic geometry pose",
        }
    else:
        successful, task_pose_rejections, task_pose_statistics = (
            _annotate_and_filter_task_poses(
                successful,
                input_path,
                color_from_depth,
                np.asarray(normal_depth, dtype=np.float64),
                graspnet_config,
            )
        )
    collision_rejections = []
    sweep_result = None
    if active["product"] == "WIT_REBOT_HT_V1" and successful:
        _, payload = active_payload(args.payload)
        planning_execution = dict(graspnet_config.get("execution", {}))
        planning_execution["fingertip_clearance_m"] = float(
            planning_execution.get(
                "planning_fingertip_clearance_m",
                planning_execution.get("fingertip_clearance_m", -0.003),
            )
        )
        maximum_validated = int(
            planning_execution.get("maximum_full_path_candidates", 3)
        )
        if not 1 <= maximum_validated <= 10:
            raise ValueError("maximum_full_path_candidates must be within [1, 10]")
        validated_attempts = []
        sweep = None
        late_nms = document.get("statistics", {}).get("nms_stage") == "validated_path"
        for attempt in sorted(successful, key=_natural_attempt_key):
            if late_nms and _covered_by_validated_pose(
                attempt["camera_from_tcp"], validated_attempts, graspnet_config["postprocess"]
            ):
                continue
            steps = attempt["solved"]
            width = min(float(attempt["candidate"]["width_m"]) + 0.030, 0.095)
            sweep_scene = {
                "waypoints": [_serialize_item(item) for item in steps]
            }
            if not args.simple_dm:
                sweep_scene["support_plane_base"] = {
                    "normal": normal_base,
                    "offset_m": support_offset,
                }
            if sweep is None:
                sweep = CollisionSweep(urdf_path, sweep_scene, payload, planning_execution, width)
            else:
                sweep.reset_candidate(sweep_scene, planning_execution, width)
            outward = [np.zeros(6), current_joints] + [item["result"].q for item in steps]
            try:
                samples = sweep.check(outward + list(reversed(outward[:-1])))
            except RuntimeError as error:
                collision_rejections.append({
                    "rank": attempt["candidate_rank"],
                    "orientation": attempt["orientation_variant"],
                    "reason": str(error),
                })
                continue
            sweep_result = {
                "samples": samples,
                "self_collision_pairs": len(sweep.geometry.collisionPairs),
                "scene_boxes": len(sweep.obstacles),
                "local_support_plane": sweep.plane is not None,
                "minimum_support_clearance_m": (
                    None
                    if not math.isfinite(sweep.minimum_support_clearance_m)
                    else sweep.minimum_support_clearance_m
                ),
                "required_planning_clearance_m": planning_execution[
                    "fingertip_clearance_m"
                ],
            }
            attempt["collision_sweep"] = sweep_result
            validated_attempts.append(attempt)
            if len(validated_attempts) >= maximum_validated:
                break
        successful = validated_attempts
        if not successful:
            sweep_result = None
    if not successful:
        details = "; ".join(
            f"rank {attempt['candidate_rank']} {attempt['orientation_variant']}: "
            f"{attempt['solved'][-1]['name']} IK error="
            f"{attempt['solved'][-1]['result'].error:.6f}"
            for attempt in attempts
            if attempt["solved"]
        )
        if collision_rejections:
            details = "; ".join(item["reason"] for item in collision_rejections)
        elif task_pose_rejections:
            details = (
                "all IK-valid poses violated tabletop approach or jaw-axis "
                "constraints"
            )
        failure_reason = (
            "no collision-free grasp path"
            if collision_rejections
            else "no task-compatible grasp pose"
            if task_pose_rejections
            else "no full pregrasp/grasp/lift IK solution"
        )
        failure_plan = {
            "schema_version": 1,
            "created_utc": datetime.now(timezone.utc).isoformat(),
            "source_grasp_result": str(input_path),
            "requested_candidate_rank": args.rank,
            "target": document.get("target", {}),
            "planning_success": False,
            "reason": failure_reason,
            "details": details,
            "collision_rejections": collision_rejections,
            "task_pose_rejections": task_pose_rejections,
            "task_pose_constraints": task_pose_statistics,
            "runtime_state_when_read": runtime_state,
            "current_arm_joints_rad": current_joints.tolist(),
            "reachability_adjustment_search": search_statistics,
            "attempts": [
                {
                    "candidate_rank": attempt["candidate_rank"],
                    "candidate_score": attempt["candidate_score"],
                    "orientation_variant": attempt["orientation_variant"],
                    "orientation_source": attempt["orientation_source"],
                    "adaptive_fingertip_insertion": attempt[
                        "adaptive_insertion"
                    ],
                    "pregrasp_base_xyz_m": (
                        attempt["waypoints"].base_from_tcp_pregrasp[:3, 3].tolist()
                    ),
                    "grasp_base_xyz_m": (
                        attempt["waypoints"].base_from_tcp_grasp[:3, 3].tolist()
                    ),
                    "lift_base_xyz_m": (
                        attempt["waypoints"].base_from_tcp_lift[:3, 3].tolist()
                    ),
                    "ik_steps": [
                        _serialize_item(item) for item in attempt["solved"]
                    ],
                }
                for attempt in attempts
            ],
            "safety": {
                "preview_only": True,
                "motor_command_issued": False,
                "full_robot_collision_checked": bool(collision_rejections),
                "environment_collision_checked": bool(collision_rejections),
                "joint7_gripper_commanded": False,
                "execution_permitted": False,
            },
        }
        output_path.parent.mkdir(parents=True, exist_ok=True)
        output_path.write_text(
            json.dumps(failure_plan, indent=2, ensure_ascii=False) + "\n",
            encoding="utf-8",
        )
        print(f"UNREACHABLE: {details}")
        print(f"Diagnostic plan saved: {output_path}")
        if not args.no_viewer:
            _show_unreachable_preview(
                model,
                current_joints,
                attempts[0]["waypoints"],
                float(candidates[0]["width_m"]),
            )
        return 2
    selected_attempt = min(
        successful,
        key=_natural_attempt_key,
    )
    sweep_result = selected_attempt.get("collision_sweep", sweep_result)
    candidate = selected_attempt["candidate"]
    cost = selected_attempt["cost"]
    variant_name = selected_attempt["orientation_variant"]
    waypoints = selected_attempt["waypoints"]
    solved = selected_attempt["solved"]
    width_m = float(candidate["width_m"])
    trajectory = _trajectory(model, current_joints, solved, width_m)

    plan = {
        "schema_version": 1,
        "created_utc": datetime.now(timezone.utc).isoformat(),
        "source_grasp_result": str(input_path),
        "requested_candidate_rank": args.rank,
        "candidate_rank": selected_attempt["candidate_rank"],
        "candidate_score": selected_attempt["candidate_score"],
        "target": document.get("target", {}),
        "planning_success": True,
        "robot_model": active["product"],
        "urdf_sha256": hashlib.sha256(urdf_path.read_bytes()).hexdigest(),
        "tcp_frame": description["end_effector_frame"],
        "hand_eye_path": str(args.hand_eye.resolve()),
        "support_plane_base": (
            None
            if args.simple_dm
            else {"normal": normal_base.tolist(), "offset_m": support_offset}
        ),
        "planning_mode": "simple_dm_one_shot" if args.simple_dm else "full_support_aware",
        "orientation_variant": variant_name,
        "orientation_source": selected_attempt["orientation_source"],
        "selected_color_camera_from_tcp": selected_attempt[
            "camera_from_tcp"
        ].tolist(),
        "selected_candidate": candidate,
        "task_pose_metrics": selected_attempt.get("task_pose_metrics"),
        "task_pose_constraints": task_pose_statistics,
        "task_pose_rejections_before_selection": task_pose_rejections,
        "adaptive_fingertip_insertion": selected_attempt[
            "adaptive_insertion"
        ],
        "orientation_adjustment": selected_attempt["adjustment"],
        "adjusted_orientation_safety_recheck": selected_attempt[
            "safety_recheck"
        ],
        "reachability_adjustment_search": search_statistics,
        "runtime_state_when_read": runtime_state,
        "current_arm_joints_rad": current_joints.tolist(),
        "gripper_width_visualization_m": width_m,
        "gripper_preopen_width_visualization_m": min(width_m + 0.030, 0.095),
        "approach_base": waypoints.approach_base.tolist(),
        "support_normal_base": waypoints.support_normal_base.tolist(),
        "pregrasp_distance_m": args.pregrasp_distance,
        "lift_distance_m": args.lift_distance,
        "support_clearance_margin_m": args.support_clearance_margin,
        "joint_path_cost_rad": cost,
        "selection_policy": (
            "full_collision_gate_then_automatic_task_pose_cost_then_joint_cost_then_graspnet_score"
        ),
        "automatic_selection_cost": _natural_attempt_cost(selected_attempt),
        "waypoints": [_serialize_item(item) for item in solved],
        "collision_sweep": sweep_result,
        "validated_candidates": [
            {
                "candidate_rank": attempt["candidate_rank"],
                "candidate_score": attempt["candidate_score"],
                "orientation_variant": attempt["orientation_variant"],
                "orientation_source": attempt["orientation_source"],
                "color_camera_from_tcp": attempt["camera_from_tcp"].tolist(),
                "candidate": attempt["candidate"],
                "task_pose_metrics": attempt.get("task_pose_metrics"),
                "orientation_adjustment": attempt.get("adjustment"),
                "joint_path_cost_rad": attempt["cost"],
                "kinematic_metrics": attempt.get("kinematic_metrics"),
                "collision_sweep": attempt.get("collision_sweep"),
                "automatic_selection_cost": _natural_attempt_cost(attempt),
            }
            for attempt in successful
        ],
        "collision_rejections_before_selection": collision_rejections,
        "safety": {
            "preview_only": True,
            "motor_command_issued": False,
            "full_robot_collision_checked": sweep_result is not None,
            "gripper_local_environment_rechecked": bool(
                selected_attempt["safety_recheck"]
            ),
            "environment_collision_checked": sweep_result is not None,
            "joint7_gripper_commanded": False,
            "gripper_animation_included": True,
            "execution_permitted": False,
        },
    }
    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text(json.dumps(plan, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")

    print(
        f"Safe candidate: rank={selected_attempt['candidate_rank']}, "
        f"score={float(candidate['score']):.4f}"
    )
    print(
        f"Orientation: {variant_name} "
        f"({selected_attempt['orientation_source']})"
    )
    if selected_attempt["adaptive_insertion"] is not None:
        insertion = selected_attempt["adaptive_insertion"]
        print(
            "Adaptive fingertip insertion: "
            f"{insertion['applied_m'] * 1000:.1f}/"
            f"{insertion['requested_m'] * 1000:.1f} mm, "
            f"inward-normal cosine={insertion['inward_support_normal_cosine']:.3f}, "
            f"oblique lowering={insertion.get('oblique_front_face_lowering_m', 0.0) * 1000:.1f} mm, "
            f"contact lowering={insertion.get('front_mesh_contact_lowering_m', 0.0) * 1000:.1f} mm, "
            f"front-mesh lift={insertion.get('front_mesh_normal_lift_m', 0.0) * 1000:.1f} mm"
        )
    for item in solved:
        print(
            f"{item['name']:>8}: position error={item['position_error_m'] * 1000:.3f} mm, "
            f"rotation error={item['rotation_error_deg']:.4f} deg, "
            f"q={np.array2string(item['result'].q, precision=4)}"
        )
    print(f"Preview plan saved: {output_path}")
    print("SAFETY: this plan is non-executable and no motor command was issued.")
    if not args.no_viewer:
        _show_preview(model, trajectory, solved)
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (OSError, RuntimeError, ValueError, KeyError, json.JSONDecodeError, yaml.YAMLError) as error:
        print(f"ERROR: {error}", file=sys.stderr)
        raise SystemExit(1)

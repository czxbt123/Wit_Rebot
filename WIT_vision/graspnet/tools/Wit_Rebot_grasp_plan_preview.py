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
from wit_vision.grasping.collision import CollisionSweep  # noqa: E402
from WIT_commissioning.common.witd_launcher import active_payload  # noqa: E402
from wit_vision.grasping import (  # noqa: E402
    adaptive_fingertip_insertion,
    bounded_oblique_contact_descent,
    candidate_to_camera_tcp,
    evaluate_grasp_safety,
    fingertip_mesh,
    lift_tcp_for_front_mesh_clearance,
    lower_tcp_to_front_mesh_clearance,
    load_stl_vertices,
    oblique_leading_edge_lowering,
    make_grasp_waypoints,
    orientation_perturbations,
    raised_environment_cloud,
    safe_color_candidates,
    select_safe_color_candidate,
)


RECORDS = PROJECT_ROOT / "WIT_vision/graspnet/records"
HAND_EYE = (
    PROJECT_ROOT
    / "WIT_vision/camera/geminiproplus/calibration/hand_eye.yaml"
)
FACTORY_RGBD = (
    PROJECT_ROOT
    / "WIT_vision/camera/geminiproplus/calibration/factory_rgbd.yaml"
)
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
        tcp_depth, mesh_lowering_m, minimum_mesh_height_before_lowering_m = (
            lower_tcp_to_front_mesh_clearance(
                tcp_depth,
                rotation_depth,
                front_mesh_vertices,
                np.asarray(normal_depth, dtype=np.float64),
                float(support["offset"]),
                local_support_height_m,
                effective_front_mesh_clearance_m,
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


def _natural_attempt_key(item: dict) -> tuple[float, float, float, int]:
    """Prefer a natural jaw direction before minimizing joint travel.

    Every item reaching this selector has already passed the point-cloud,
    support, fingertip and IK checks.  A large local roll rotates the closing
    axis away from the target PCA direction and was observed to produce an
    awkward J6 flip on otherwise ordinary top-down grasps.  Treat that roll as
    a real planning cost, then use total arm travel and GraspNet score to break
    ties.  Exact/original candidates have no adjustment and therefore no
    orientation penalty.
    """

    adjustment = item.get("adjustment") or {}
    roll_deg = abs(float(adjustment.get("roll_deg", 0.0))) % 180.0
    # A parallel-jaw hand is geometrically symmetric after a 180 degree roll.
    # Score +150 deg as the natural equivalent of -30 deg instead of forcing a
    # long J6 rotation merely because the numerical Euler angle is larger.
    equivalent_roll_deg = min(roll_deg, 180.0 - roll_deg)
    tilt_deg = abs(float(adjustment.get("tilt_magnitude_deg", 0.0)))
    # 45 deg of jaw roll costs one radian of equivalent joint travel.  Tilt is
    # cheaper because it is often required to keep the fingers clear of the
    # support surface near the edge of the workspace.
    natural_cost = (
        float(item["cost"])
        + equivalent_roll_deg / 45.0
        + tilt_deg / 180.0
    )

    return (
        natural_cost,
        equivalent_roll_deg,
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
    return {
        "candidate": candidate,
        "candidate_rank": int(candidate["rank"]),
        "candidate_score": float(candidate["score"]),
        "orientation_variant": orientation_name,
        "orientation_source": orientation_source,
        "adjustment": adjustment,
        "safety_recheck": safety_recheck,
        "adaptive_insertion": adaptive_insertion,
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
            adjusted, insertion_diagnostics = _camera_tcp_for_orientation(
                candidate,
                original[:3, :3] @ delta,
                document,
                color_from_depth,
                normal_depth,
                support_clearance_margin_m,
                fingers,
            )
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
                # tcp_depth already contains support_clearance_margin_m.  Adding
                # it again here required ~9 mm extra clearance in the current
                # setup and rejected every valid 3/4-enclosure grasp.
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
                orientation_source="reachability_adjusted",
                adjustment=adjustment,
                safety_recheck=safety.to_dict(),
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
    parser.add_argument("--hand-eye", type=Path, default=HAND_EYE)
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

    hand_eye = _yaml(args.hand_eye)
    gripper_from_color = _matrix(
        hand_eye.get("selected", {}).get("gripper_from_camera"),
        "selected.gripper_from_camera",
    )
    rgbd = _yaml(FACTORY_RGBD)
    color_from_depth = _matrix(rgbd.get("depth_to_color"), "depth_to_color")
    graspnet_config = _yaml(GRASPNET_CONFIG)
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
    # Search a safe nearby orientation for each candidate whose exact GraspNet
    # orientation is unreachable.  Previously one reachable rank-1 candidate
    # suppressed this search for every other candidate, so an awkward wrist
    # flip won even when a lower-travel safe solution existed at another rank.
    search_statistics = {
        "enabled": False,
        "reason": "all requested candidates have an exact IK solution",
        "per_candidate": [],
    }
    exact_success_ranks = {
        attempt["candidate_rank"] for attempt in successful
        if attempt["orientation_source"] == "graspnet_exact"
    }
    for candidate in candidates:
        candidate_rank = int(candidate["rank"])
        if candidate_rank in exact_success_ranks:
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
            "searched safe local orientations for candidates without exact IK"
        )
    collision_rejections = []
    sweep_result = None
    if active["product"] == "WIT_REBOT_HT_V1" and successful:
        _, payload = active_payload(args.payload)
        for attempt in sorted(successful, key=_natural_attempt_key):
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
            sweep = CollisionSweep(
                urdf_path,
                sweep_scene,
                payload,
                graspnet_config.get("execution", {}),
                width,
            )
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
            }
            successful = [attempt]
            break
        if sweep_result is None:
            successful = []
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
        failure_plan = {
            "schema_version": 1,
            "created_utc": datetime.now(timezone.utc).isoformat(),
            "source_grasp_result": str(input_path),
            "requested_candidate_rank": args.rank,
            "target": document.get("target", {}),
            "planning_success": False,
            "reason": ("no collision-free grasp path" if collision_rejections
                       else "no full pregrasp/grasp/lift IK solution"),
            "details": details,
            "collision_rejections": collision_rejections,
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
                "full_robot_collision_checked": False,
                "environment_collision_checked": False,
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
            "natural_jaw_orientation_then_joint_path_cost_then_graspnet_score"
        ),
        "waypoints": [_serialize_item(item) for item in solved],
        "collision_sweep": sweep_result,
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

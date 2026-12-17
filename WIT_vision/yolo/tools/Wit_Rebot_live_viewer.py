#!/usr/bin/env python3
"""Continuously display YOLOE segmentation from the selected RGB-D camera."""

from __future__ import annotations

import argparse
from concurrent.futures import Future, ThreadPoolExecutor
import json
import os
import sys
import time
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
VISION = ROOT.parent
GRASPNET_ROOT = VISION / "graspnet"
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(VISION))
sys.path.insert(0, str(GRASPNET_ROOT))

from wit_vision.camera.selection import selected_camera_paths  # noqa: E402

from wit_graspnet.geometry import (  # noqa: E402
    adjust_grasp_depths_for_tcp_mesh,
    crop_local_context,
    deproject_depth,
    deproject_depth_through_color_mask,
    filter_grasps_by_target_distance,
    filter_environment_above_support,
    filter_foreground_depth_layer,
    fit_support_plane,
    load_stl_vertices,
    remove_statistical_outliers,
    sample_points,
    sample_target_weighted_context,
    semantic_grasp_occupancy,
    scale_intrinsics,
    split_target_environment,
    support_grasp_metrics,
    transform_grasp_array,
)
from wit_graspnet.runtime import GraspNetRuntime  # noqa: E402
from wit_yolo.runtime import (  # noqa: E402
    YoloERuntime,
    dilate_mask,
    draw_detections,
    erode_mask,
)


def arguments() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=ROOT / "config/yoloe.yaml")
    parser.add_argument("--class", dest="classes", action="append")
    parser.add_argument("--target-class")
    parser.add_argument(
        "--grasp-config",
        type=Path,
        default=GRASPNET_ROOT / "config/graspnet.yaml",
    )
    return parser.parse_args()


def resolve(value: str | Path) -> Path:
    path = Path(value).expanduser()
    return path if path.is_absolute() else (ROOT / path).resolve()


def resolve_grasp(value: str | Path) -> Path:
    path = Path(value).expanduser()
    return path if path.is_absolute() else (GRASPNET_ROOT / path).resolve()


def load_factory(path: Path) -> tuple[np.ndarray, tuple[int, int], np.ndarray]:
    values = yaml.safe_load(path.read_text(encoding="utf-8"))
    depth = values["depth"]
    intrinsic = np.array(
        [[depth["fx"], 0.0, depth["cx"]], [0.0, depth["fy"], depth["cy"]], [0.0, 0.0, 1.0]],
        dtype=np.float64,
    )
    return intrinsic, (int(depth["width"]), int(depth["height"])), np.asarray(
        values["depth_to_color"], dtype=np.float64
    )


def load_color_intrinsics(path: Path) -> tuple[np.ndarray, np.ndarray, tuple[int, int]]:
    values = yaml.safe_load(path.read_text(encoding="utf-8"))["color"]
    matrix = np.array(
        [[values["fx"], 0.0, values["cx"]], [0.0, values["fy"], values["cy"]], [0.0, 0.0, 1.0]],
        dtype=np.float64,
    )
    return (
        matrix,
        np.asarray(values["distortion_opencv"], dtype=np.float64),
        (int(values["width"]), int(values["height"])),
    )


def extract_view_clouds(
    frame,
    selected,
    yolo_cfg: dict,
    grasp_cfg: dict,
    factory_intrinsic: np.ndarray,
    factory_size: tuple[int, int],
    color_from_depth: np.ndarray,
    color_intrinsic: np.ndarray,
    color_distortion: np.ndarray,
    color_size: tuple[int, int],
) -> tuple[np.ndarray, np.ndarray, dict]:
    """Extract one view's scene and selected-target clouds in depth frame."""

    if frame.depth_mm is None:
        raise RuntimeError("the current camera bundle has no depth frame")
    actual_color_size = (frame.color_bgr.shape[1], frame.color_bgr.shape[0])
    if actual_color_size != color_size:
        raise RuntimeError(
            f"color frame {actual_color_size} does not match calibration {color_size}"
        )
    depth = frame.depth_mm.astype(np.float32)
    depth_intrinsic = scale_intrinsics(
        factory_intrinsic, factory_size, (depth.shape[1], depth.shape[0])
    )
    depth_cfg = grasp_cfg["depth"]
    workspace_min = np.asarray(depth_cfg["workspace_min_m"])
    workspace_max = np.asarray(depth_cfg["workspace_max_m"])
    scene_cloud = deproject_depth(
        depth,
        depth_intrinsic,
        float(depth_cfg["minimum_m"]),
        float(depth_cfg["maximum_m"]),
        workspace_min,
        workspace_max,
    )
    selection_cfg = yolo_cfg["selection"]
    target_mask = erode_mask(
        selected.mask, int(selection_cfg.get("mask_erosion_px", 0))
    )
    target_mask = dilate_mask(
        target_mask, int(selection_cfg.get("mask_dilation_px", 0))
    )
    raw_target_cloud = deproject_depth_through_color_mask(
        depth,
        depth_intrinsic,
        color_intrinsic,
        color_distortion,
        color_from_depth,
        target_mask,
        float(depth_cfg["minimum_m"]),
        float(depth_cfg["maximum_m"]),
        workspace_min,
        workspace_max,
    )
    foreground_cfg = grasp_cfg["targeting"].get("foreground_depth_filter", {})
    if foreground_cfg.get("enabled", False):
        target_cloud, diagnostics = filter_foreground_depth_layer(
            raw_target_cloud,
            float(foreground_cfg["histogram_bin_m"]),
            float(foreground_cfg["valley_ratio"]),
            int(foreground_cfg["minimum_gap_bins"]),
            float(foreground_cfg["minimum_layer_fraction"]),
            float(foreground_cfg["minimum_second_peak_fraction"]),
            float(foreground_cfg["cutoff_padding_m"]),
        )
    else:
        target_cloud = raw_target_cloud
        diagnostics = {
            "applied": False,
            "input_points": len(raw_target_cloud),
            "output_points": len(raw_target_cloud),
            "cutoff_m": None,
        }
    minimum = int(grasp_cfg["targeting"]["minimum_target_points"])
    if len(target_cloud) < minimum:
        raise RuntimeError(
            f"only {len(target_cloud)} target depth points were found; need {minimum}"
        )
    return scene_cloud, target_cloud, diagnostics


def serializable_grasps(values: np.ndarray) -> list[dict]:
    return [
        {
            "rank": index + 1,
            "score": float(row[0]),
            "width_m": float(row[1]),
            "height_m": float(row[2]),
            "depth_m": float(row[3]),
            "rotation": row[4:13].reshape(3, 3).tolist(),
            "translation_m": row[13:16].tolist(),
            "object_id": int(row[16]),
        }
        for index, row in enumerate(values)
    ]


def show_grasps_3d(
    scene_cloud: np.ndarray,
    target_cloud: np.ndarray,
    grasps_depth: np.ndarray,
    diagnostic_grasps_depth: np.ndarray,
    support_surface: dict | None = None,
) -> None:
    import open3d as o3d

    target_center = target_cloud.mean(axis=0)
    display_mask = (
        (np.abs(scene_cloud[:, 0] - target_center[0]) <= 0.30)
        & (np.abs(scene_cloud[:, 1] - target_center[1]) <= 0.20)
        & (scene_cloud[:, 2] >= target_center[2] - 0.15)
        & (scene_cloud[:, 2] <= target_center[2] + 0.25)
    )
    display_scene = scene_cloud[display_mask]
    scene = o3d.geometry.PointCloud()
    scene.points = o3d.utility.Vector3dVector(display_scene.astype(np.float64))
    scene.paint_uniform_color([0.55, 0.58, 0.62])
    scene = scene.voxel_down_sample(0.004)
    target = o3d.geometry.PointCloud()
    target.points = o3d.utility.Vector3dVector(target_cloud.astype(np.float64))
    target.paint_uniform_color([1.0, 0.75, 0.05])
    geometries = [scene, target, o3d.geometry.TriangleMesh.create_coordinate_frame(size=0.08)]
    if support_surface and support_surface.get("normal_depth_frame") is not None:
        normal = np.asarray(support_surface["normal_depth_frame"], dtype=np.float64)
        center = target_center.astype(np.float64)
        normal_line = o3d.geometry.LineSet(
            points=o3d.utility.Vector3dVector(np.vstack((center, center + normal * 0.08))),
            lines=o3d.utility.Vector2iVector([[0, 1]]),
        )
        normal_line.colors = o3d.utility.Vector3dVector([[0.1, 0.9, 0.1]])
        geometries.append(normal_line)
    if len(grasps_depth):
        from graspnetAPI import GraspGroup

        geometries.extend(GraspGroup(grasps_depth[:10]).to_open3d_geometry_list())
        grasp_label = "normal-color=safe candidates"
    elif len(diagnostic_grasps_depth):
        from graspnetAPI import Grasp

        geometries.extend(
            Grasp(row).to_open3d_geometry(color=[1.0, 0.35, 0.0])
            for row in diagnostic_grasps_depth[:10]
        )
        grasp_label = "orange=diagnostic only, DO NOT EXECUTE"
    else:
        grasp_label = "no candidates"
    o3d.visualization.draw_geometries(
        geometries,
        window_name=(
            "WIT GraspNet: gray=scene, yellow=target, "
            f"{grasp_label} (close to return)"
        ),
        width=1280,
        height=800,
        lookat=target_center.astype(np.float64),
        up=np.array([0.0, -1.0, 0.0]),
        front=np.array([0.0, 0.0, -1.0]),
        zoom=0.65,
    )


def run_graspnet_snapshot(
    frame,
    selected,
    yolo_cfg: dict,
    grasp_cfg: dict,
    runtime: GraspNetRuntime,
    factory_intrinsic: np.ndarray,
    factory_size: tuple[int, int],
    color_from_depth: np.ndarray,
    color_intrinsic: np.ndarray,
    color_distortion: np.ndarray,
    color_size: tuple[int, int],
) -> tuple[
    np.ndarray,
    np.ndarray,
    np.ndarray,
    np.ndarray,
    np.ndarray,
    dict,
    dict,
    dict,
]:
    scene_cloud, target_cloud, foreground_diagnostics = extract_view_clouds(
        frame,
        selected,
        yolo_cfg,
        grasp_cfg,
        factory_intrinsic,
        factory_size,
        color_from_depth,
        color_intrinsic,
        color_distortion,
        color_size,
    )
    support_cfg = grasp_cfg.get("support_surface", {})
    support_mode = str(support_cfg.get("mode", "auto"))
    if support_mode not in {"auto", "tabletop", "free_space"}:
        raise ValueError(f"unsupported support_surface.mode: {support_mode}")
    environment_cloud = split_target_environment(
        scene_cloud,
        target_cloud,
        float(support_cfg.get("target_exclusion_distance_m", 0.004)),
    )
    support_plane = None
    support_diagnostics: dict = {
        "enabled": bool(support_cfg.get("enabled", False)),
        "requested_mode": support_mode,
    }
    if support_cfg.get("enabled", False) and support_mode != "free_space":
        try:
            support_plane = fit_support_plane(
                environment_cloud,
                target_cloud,
                float(support_cfg["search_radius_m"]),
                float(support_cfg["ransac_distance_threshold_m"]),
                int(support_cfg["ransac_iterations"]),
                int(support_cfg["minimum_inliers"]),
                float(support_cfg["minimum_target_height_m"]),
                float(support_cfg["maximum_target_height_m"]),
                float(support_cfg["minimum_support_depth_delta_m"]),
                float(support_cfg["maximum_support_depth_delta_m"]),
                float(support_cfg["depth_preference_scale_m"]),
                seed=0,
            )
            support_diagnostics.update(
                {
                    "found": True,
                    "normal_depth_frame": support_plane.normal.tolist(),
                    "offset": support_plane.offset,
                    "inlier_count": support_plane.inlier_count,
                    "rmse_m": support_plane.rmse_m,
                    "target_height_m": support_plane.target_height_m,
                    "support_depth_delta_m": support_plane.support_depth_delta_m,
                }
            )
            support_diagnostics["applied_mode"] = "tabletop"
        except RuntimeError as error:
            support_diagnostics.update({"found": False, "error": str(error)})
            support_diagnostics["applied_mode"] = "free_space_fallback"
            if support_mode == "tabletop":
                raise
    else:
        support_diagnostics.update(
            {"found": False, "applied_mode": "free_space"}
        )
    context_cfg = grasp_cfg["targeting"].get("local_context", {})
    if context_cfg.get("enabled", False):
        raw_context, target_center = crop_local_context(
            scene_cloud, target_cloud, float(context_cfg["radius_m"])
        )
        inference_cloud, outliers_removed = remove_statistical_outliers(
            raw_context,
            int(context_cfg["statistical_outlier_neighbors"]),
            float(context_cfg["statistical_outlier_std_ratio"]),
        )
        context_diagnostics = {
            "radius_m": float(context_cfg["radius_m"]),
            "target_center_depth_frame_m": target_center.tolist(),
            "points_before_outlier_filter": len(raw_context),
            "outliers_removed": outliers_removed,
            "points_after_outlier_filter": len(inference_cloud),
            "target_sample_fraction": float(
                context_cfg.get("target_sample_fraction", 0.0)
            ),
        }
    else:
        inference_cloud = target_cloud
        context_diagnostics = {
            "radius_m": None,
            "target_center_depth_frame_m": np.median(target_cloud, axis=0).tolist(),
            "points_before_outlier_filter": len(target_cloud),
            "outliers_removed": 0,
            "points_after_outlier_filter": len(target_cloud),
        }
    if context_cfg.get("enabled", False):
        sampled = sample_target_weighted_context(
            inference_cloud,
            target_cloud,
            int(grasp_cfg["model"]["num_point"]),
            float(context_cfg.get("target_sample_fraction", 0.0)),
            seed=0,
        )
        collision_context, _ = crop_local_context(
            scene_cloud,
            target_cloud,
            float(context_cfg.get("collision_radius_m", context_cfg["radius_m"])),
        )
        collision_cloud = np.vstack((collision_context, target_cloud))
        collision_environment = split_target_environment(
            collision_context,
            target_cloud,
            float(support_cfg.get("target_exclusion_distance_m", 0.004)),
        )
    else:
        sampled = sample_points(
            inference_cloud, int(grasp_cfg["model"]["num_point"]), seed=0
        )
        collision_cloud = scene_cloud
        collision_environment = environment_cloud
    context_diagnostics["collision_points"] = len(collision_cloud)
    context_diagnostics["support_surface"] = support_diagnostics
    post = grasp_cfg["postprocess"]
    grasps_depth, statistics = runtime.infer(
        sampled,
        collision_cloud,
        float(post["collision_threshold"]),
        float(post["voxel_size_m"]),
        float(post["approach_distance_m"]),
        float(post.get("minimum_score", 0.0)),
    )
    before_width = len(grasps_depth)
    grasps_depth = grasps_depth[
        grasps_depth[:, 1] <= float(post["maximum_gripper_width_m"])
    ]
    statistics["width_removed"] = before_width - len(grasps_depth)
    before_target = len(grasps_depth)
    grasps_depth, target_distances = filter_grasps_by_target_distance(
        grasps_depth,
        target_cloud,
        float(post["maximum_target_surface_distance_m"]),
    )
    statistics["target_distance_removed"] = before_target - len(grasps_depth)
    statistics["observed_target_distance_max_m"] = (
        float(np.max(target_distances)) if len(target_distances) else None
    )
    accepted_distances = target_distances[
        target_distances <= float(post["maximum_target_surface_distance_m"])
    ]
    statistics["accepted_target_distance_max_m"] = (
        float(np.max(accepted_distances)) if len(accepted_distances) else None
    )
    grasps_depth, nms_removed = runtime.non_maximum_suppression(
        grasps_depth,
        float(post["nms_translation_threshold_m"]),
        float(post["nms_rotation_threshold_deg"]),
    )
    statistics["nms_removed"] = nms_removed
    statistics["after_nms"] = len(grasps_depth)
    diagnostic_grasps_depth = grasps_depth.copy()
    if support_plane is not None and len(grasps_depth):
        _, approach_angles, box_clearances = support_grasp_metrics(
            grasps_depth,
            support_plane,
            float(support_cfg["maximum_approach_angle_deg"]),
            float(support_cfg["minimum_gripper_clearance_m"]),
            float(support_cfg["finger_length_m"]),
            float(support_cfg["finger_height_m"]),
            float(support_cfg["finger_width_m"]),
        )
        insertion_ok = np.ones(len(grasps_depth), dtype=bool)
        mesh_cfg = support_cfg.get("tcp_mesh", {})
        if mesh_cfg.get("enabled", False):
            (
                grasps_depth,
                insertion_ok,
                clearances,
                requested_depths,
            ) = adjust_grasp_depths_for_tcp_mesh(
                grasps_depth,
                support_plane,
                load_stl_vertices(str(resolve_grasp(mesh_cfg["left_finger"]))),
                load_stl_vertices(str(resolve_grasp(mesh_cfg["right_finger"]))),
                None,
                float(mesh_cfg["support_tip_length_m"]),
                float(support_cfg["minimum_gripper_clearance_m"]),
                float(mesh_cfg["minimum_insertion_m"]),
            )
            adjusted_depths = grasps_depth[:, 3]
            statistics["tcp_mesh_enabled"] = True
            statistics["tcp_insertion_adjusted"] = int(
                np.count_nonzero(adjusted_depths < requested_depths - 1e-9)
            )
            statistics["tcp_insertion_rejected"] = int(
                np.count_nonzero(~insertion_ok)
            )
            statistics["requested_insertion_min_m"] = float(
                np.min(requested_depths)
            )
            statistics["requested_insertion_max_m"] = float(
                np.max(requested_depths)
            )
            statistics["adjusted_insertion_min_m"] = float(
                np.min(adjusted_depths)
            )
            statistics["adjusted_insertion_max_m"] = float(
                np.max(adjusted_depths)
            )
            diagnostic_grasps_depth = grasps_depth.copy()
        else:
            clearances = box_clearances
            statistics["tcp_mesh_enabled"] = False
        angle_ok = approach_angles <= float(
            support_cfg["maximum_approach_angle_deg"]
        )
        # Mesh/plane calculations accumulate floating-point noise.  A value
        # computed as -3.0000000000000027 mm must not fail a configured
        # -3.0 mm light-contact boundary.  This epsilon only stabilizes the
        # inclusive comparison; it does not materially relax the clearance.
        clearance_epsilon_m = float(
            support_cfg.get("clearance_comparison_epsilon_m", 1e-6)
        )
        clearance_ok = (
            clearances + clearance_epsilon_m
            >= float(support_cfg["minimum_gripper_clearance_m"])
        )
        clearance_policy = str(support_cfg.get("clearance_policy", "strict"))
        if clearance_policy not in {"strict", "diagnostic"}:
            raise ValueError(
                f"unsupported support_surface.clearance_policy: {clearance_policy}"
            )
        statistics["support_angle_removed"] = int(np.count_nonzero(~angle_ok))
        clearance_warnings = int(
            np.count_nonzero(angle_ok & ~clearance_ok)
        )
        statistics["support_clearance_policy"] = clearance_policy
        statistics["support_clearance_comparison_epsilon_m"] = (
            clearance_epsilon_m
        )
        statistics["support_clearance_warning_count"] = clearance_warnings
        statistics["support_clearance_removed"] = (
            clearance_warnings if clearance_policy == "strict" else 0
        )
        statistics["support_approach_angle_min_deg"] = float(
            np.min(approach_angles)
        )
        statistics["support_approach_angle_max_deg"] = float(
            np.max(approach_angles)
        )
        statistics["support_clearance_min_m"] = float(np.min(clearances))
        statistics["support_clearance_max_m"] = float(np.max(clearances))
        support_keep = angle_ok & insertion_ok & (
            clearance_ok if clearance_policy == "strict" else True
        )
        grasps_depth = grasps_depth[support_keep]
    if len(grasps_depth):
        semantic_environment = collision_environment
        if support_plane is not None:
            semantic_environment, support_points_ignored = (
                filter_environment_above_support(
                    collision_environment,
                    support_plane,
                    float(
                        support_cfg.get(
                            "semantic_support_exclusion_height_m", 0.0
                        )
                    ),
                )
            )
            statistics["semantic_support_points_ignored"] = (
                support_points_ignored
            )
            statistics["semantic_raised_environment_points"] = len(
                semantic_environment
            )
        semantic_keep, target_counts, environment_counts = semantic_grasp_occupancy(
            grasps_depth,
            target_cloud,
            semantic_environment,
            float(support_cfg["finger_length_m"]),
            int(support_cfg["minimum_target_points_inside"]),
            int(support_cfg["maximum_environment_points_inside"]),
        )
        statistics["semantic_target_empty_removed"] = int(
            np.count_nonzero(
                target_counts < int(support_cfg["minimum_target_points_inside"])
            )
        )
        statistics["semantic_environment_removed"] = int(
            np.count_nonzero(
                (target_counts >= int(support_cfg["minimum_target_points_inside"]))
                & (
                    environment_counts
                    > int(support_cfg["maximum_environment_points_inside"])
                )
            )
        )
        grasps_depth = grasps_depth[semantic_keep]
    statistics["after_support_constraints"] = len(grasps_depth)
    before_top_k = len(grasps_depth)
    grasps_depth = grasps_depth[: int(post["top_k"])]
    statistics["top_k_truncated"] = before_top_k - len(grasps_depth)
    return (
        scene_cloud,
        target_cloud,
        inference_cloud,
        grasps_depth,
        diagnostic_grasps_depth,
        statistics,
        foreground_diagnostics,
        context_diagnostics,
    )


def run_graspnet_background(
    runtime: GraspNetRuntime | None,
    frame,
    selected,
    yolo_cfg: dict,
    grasp_cfg: dict,
    factory_intrinsic: np.ndarray,
    factory_size: tuple[int, int],
    color_from_depth: np.ndarray,
    color_intrinsic: np.ndarray,
    color_distortion: np.ndarray,
    color_size: tuple[int, int],
) -> tuple[GraspNetRuntime, tuple]:
    """Load/run GraspNet off the OpenCV event thread.

    Keeping CUDA inference and collision filtering out of the GUI loop prevents
    the desktop from reporting the camera window as unresponsive.
    """

    if runtime is None:
        model_cfg = grasp_cfg["model"]
        runtime = GraspNetRuntime(
            GRASPNET_ROOT / "vendor/graspnet-baseline",
            resolve_grasp(model_cfg["checkpoint"]),
            int(model_cfg["num_view"]),
            str(model_cfg["device"]),
        )
    result = run_graspnet_snapshot(
        frame,
        selected,
        yolo_cfg,
        grasp_cfg,
        runtime,
        factory_intrinsic,
        factory_size,
        color_from_depth,
        color_intrinsic,
        color_distortion,
        color_size,
    )
    return runtime, result


def publish_grasp_result(
    frame,
    selected,
    grasp_output_dir: Path,
    color_from_depth: np.ndarray,
    result: tuple,
    *,
    depth_intrinsic: np.ndarray,
    show_3d: bool,
) -> tuple[str, Path]:
    """Persist one completed background result and optionally show Open3D."""

    (
        scene_cloud,
        target_cloud,
        inference_cloud,
        grasps_depth,
        diagnostic_grasps_depth,
        statistics,
        foreground_diagnostics,
        context_diagnostics,
    ) = result
    grasps_color = transform_grasp_array(grasps_depth, color_from_depth)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    result_path = grasp_output_dir / f"live_grasp_{stamp}.json"
    document = {
        "schema_version": 1,
        "source": "live_viewer_g_key",
        "target": selected.to_dict(),
        "scene_points": len(scene_cloud),
        "target_depth_points": len(target_cloud),
        "statistics": statistics,
        "foreground_depth_filter": foreground_diagnostics,
        "local_context": context_diagnostics,
        "frames": {
            "depth_optical_frame": serializable_grasps(grasps_depth),
            "color_optical_frame": serializable_grasps(grasps_color),
            "diagnostic_after_nms_depth_optical_frame": serializable_grasps(
                diagnostic_grasps_depth
            ),
        },
        "safety": "candidate visualization only; no robot command was issued",
    }
    result_path.write_text(json.dumps(document, indent=2), encoding="utf-8")
    np.savez_compressed(
        result_path.with_suffix(".npz"),
        color_bgr=frame.color_bgr,
        depth_mm=frame.depth_mm,
        intrinsic=depth_intrinsic,
        color_from_depth=color_from_depth,
        scene_cloud=scene_cloud,
        target_cloud=target_cloud,
        inference_cloud=inference_cloud,
        grasps_depth=grasps_depth,
        diagnostic_grasps_depth=diagnostic_grasps_depth,
        grasps_color=grasps_color,
    )
    top_score = float(grasps_depth[0, 0]) if len(grasps_depth) else 0.0
    if len(grasps_depth):
        summary = (
            f"GraspNet: {len(grasps_depth)} safe candidates, "
            f"top score {top_score:.3f}"
        )
    else:
        summary = (
            "GraspNet: 0 safe candidates; "
            f"{len(diagnostic_grasps_depth)} diagnostic candidates (DO NOT EXECUTE)"
        )
    print(f"{summary}; saved: {result_path}", flush=True)
    if show_3d:
        show_grasps_3d(
            scene_cloud,
            target_cloud,
            grasps_depth,
            diagnostic_grasps_depth,
            context_diagnostics.get("support_surface"),
        )
    return summary, result_path


def main() -> None:
    if not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
        raise RuntimeError("live viewer requires a desktop DISPLAY or WAYLAND_DISPLAY")
    args = arguments()
    cfg = yaml.safe_load(args.config.read_text(encoding="utf-8"))
    grasp_cfg = yaml.safe_load(args.grasp_config.read_text(encoding="utf-8"))
    camera_config, factory_path, intrinsics_path = (
        selected_camera_paths(cfg, base=ROOT)
        if cfg.get("camera") else selected_camera_paths(grasp_cfg)
    )
    classes = args.classes or list(cfg["classes"])
    if args.target_class and args.target_class.lower() not in {
        name.lower() for name in classes
    }:
        classes.insert(0, args.target_class)
    model_cfg = cfg["model"]
    detector = YoloERuntime(
        resolve(model_cfg["weights"]),
        resolve(model_cfg["text_encoder"]),
        classes,
        str(model_cfg["device"]),
        int(model_cfg["image_size"]),
        float(model_cfg["confidence_threshold"]),
        float(model_cfg["iou_threshold"]),
    )

    from wit_vision.camera import open_camera

    output_dir = resolve(cfg["output"]["directory"])
    grasp_output_dir = resolve_grasp(grasp_cfg["output"]["directory"])
    output_dir.mkdir(parents=True, exist_ok=True)
    grasp_output_dir.mkdir(parents=True, exist_ok=True)
    factory_intrinsic, factory_size, color_from_depth = load_factory(factory_path)
    color_intrinsic, color_distortion, color_size = load_color_intrinsics(intrinsics_path)
    grasp_runtime = None
    grasp_executor = ThreadPoolExecutor(max_workers=1, thread_name_prefix="graspnet")
    grasp_future: Future | None = None
    grasp_started_s = 0.0
    grasp_snapshot_frame = None
    grasp_snapshot_selected = None
    quit_after_grasp = False
    last_grasp_result: tuple | None = None
    grasp_summary = "press G to run GraspNet on the selected target"
    window = "WIT YOLOE Live (G infer, V 3D, M mask, S save, Q/Esc quit)"
    cv2.namedWindow(window, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(window, 1280, 720)
    previous = time.perf_counter()
    smoothed_fps = 0.0
    latest_metadata: dict = {}
    show_masks = True

    try:
        with open_camera(camera_config) as camera:
            while True:
                frame = camera.read(2000)
                if grasp_future is not None:
                    if grasp_future.done():
                        try:
                            grasp_runtime, grasp_result = grasp_future.result()
                            elapsed = time.perf_counter() - grasp_started_s
                            print(
                                f"GraspNet background job finished in {elapsed:.1f}s",
                                flush=True,
                            )
                            grasp_summary, _ = publish_grasp_result(
                                grasp_snapshot_frame,
                                grasp_snapshot_selected,
                                grasp_output_dir,
                                color_from_depth,
                                grasp_result,
                                depth_intrinsic=scale_intrinsics(
                                    factory_intrinsic, factory_size,
                                    grasp_snapshot_frame.depth_mm.shape[::-1],
                                ),
                                show_3d=False,
                            )
                            last_grasp_result = grasp_result
                            grasp_summary += "; V=view 3D, Q=continue to planning"
                        except Exception as error:
                            grasp_summary = f"GraspNet failed: {error}"
                            print(grasp_summary, flush=True)
                        finally:
                            grasp_future = None
                            grasp_snapshot_frame = None
                            grasp_snapshot_selected = None
                            previous = time.perf_counter()
                        if quit_after_grasp:
                            break
                        continue

                    elapsed = time.perf_counter() - grasp_started_s
                    # Only the worker uses the G-key snapshot. Keep displaying live RGB.
                    waiting = (
                        frame.color_bgr if frame is not None and frame.color_bgr is not None
                        else grasp_snapshot_frame.color_bgr
                    ).copy()
                    cv2.rectangle(
                        waiting,
                        (0, 0),
                        (waiting.shape[1], 132),
                        (20, 20, 20),
                        -1,
                    )
                    color = (0, 255, 255) if elapsed < 60.0 else (0, 165, 255)
                    cv2.putText(
                        waiting,
                        f"GraspNet background inference: {elapsed:.1f} s",
                        (20, 42),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.9,
                        color,
                        2,
                    )
                    cv2.putText(
                        waiting,
                        "GraspNet is processing the G-key snapshot",
                        (20, 82),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.72,
                        (255, 255, 255),
                        2,
                    )
                    exit_text = (
                        "Exit requested: waiting for safe inference cleanup"
                        if quit_after_grasp
                        else "Q/Esc: exit after the current inference finishes"
                    )
                    cv2.putText(
                        waiting,
                        exit_text,
                        (20, 118),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.68,
                        (180, 220, 255),
                        2,
                    )
                    cv2.imshow(window, waiting)
                    key = cv2.waitKey(25) & 0xFF
                    if key in (ord("q"), 27):
                        quit_after_grasp = True
                    if cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) < 1:
                        quit_after_grasp = True
                    continue

                if frame is None or frame.color_bgr is None:
                    continue
                detections = detector.detect(frame.color_bgr)
                selected = detector.select(detections, args.target_class)
                canvas = draw_detections(
                    frame.color_bgr,
                    detections,
                    selected,
                    show_masks=show_masks,
                )
                now = time.perf_counter()
                instant_fps = 1.0 / max(now - previous, 1e-6)
                previous = now
                smoothed_fps = instant_fps if smoothed_fps == 0.0 else 0.85 * smoothed_fps + 0.15 * instant_fps
                label = (
                    f"FPS {smoothed_fps:.1f}  detections {len(detections)}  "
                    f"M mask={'ON' if show_masks else 'OFF'}  "
                    "G infer  V view-3D  S save  Q/Esc plan/quit"
                )
                cv2.rectangle(canvas, (0, 0), (canvas.shape[1], 88), (20, 20, 20), -1)
                cv2.putText(canvas, label, (20, 34), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
                cv2.putText(
                    canvas,
                    grasp_summary,
                    (20, 72),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.68,
                    (0, 255, 255),
                    2,
                )
                cv2.imshow(window, canvas)
                latest_metadata = {
                    "schema_version": 1,
                    "classes": classes,
                    "detections": [item.to_dict() for item in detections],
                    "selected": selected.to_dict() if selected else None,
                    "safety": "vision only; no robot command was issued",
                }
                key = cv2.waitKey(1) & 0xFF
                if key in (ord("q"), 27):
                    break
                if key == ord("m"):
                    show_masks = not show_masks
                if key == ord("s"):
                    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
                    image_path = output_dir / f"yoloe_live_{stamp}.png"
                    cv2.imwrite(str(image_path), canvas)
                    image_path.with_suffix(".json").write_text(
                        json.dumps(latest_metadata, indent=2), encoding="utf-8"
                    )
                    print(f"saved: {image_path}")
                if key == ord("v"):
                    if last_grasp_result is None:
                        grasp_summary = "No completed GraspNet result; press G first"
                        print(grasp_summary, flush=True)
                    else:
                        (
                            scene_cloud,
                            target_cloud,
                            _,
                            grasps_depth,
                            diagnostic_grasps_depth,
                            _,
                            _,
                            context_diagnostics,
                        ) = last_grasp_result
                        print(
                            "Opening the optional 3D candidate window; close it "
                            "to return to the live camera.",
                            flush=True,
                        )
                        show_grasps_3d(
                            scene_cloud,
                            target_cloud,
                            grasps_depth,
                            diagnostic_grasps_depth,
                            context_diagnostics.get("support_surface"),
                        )
                        previous = time.perf_counter()
                if key == ord("g"):
                    if selected is None:
                        grasp_summary = "GraspNet skipped: requested target is not detected"
                        print(grasp_summary, flush=True)
                        continue
                    grasp_snapshot_frame = frame.__class__(
                        color_bgr=frame.color_bgr.copy(),
                        depth_mm=(
                            None if frame.depth_mm is None else frame.depth_mm.copy()
                        ),
                        color_timestamp_ms=frame.color_timestamp_ms,
                        depth_timestamp_ms=frame.depth_timestamp_ms,
                    )
                    grasp_snapshot_selected = selected.__class__(
                        class_name=selected.class_name,
                        score=selected.score,
                        bbox_xyxy=selected.bbox_xyxy,
                        mask=selected.mask.copy(),
                    )
                    grasp_started_s = time.perf_counter()
                    grasp_summary = "GraspNet background inference started"
                    print(
                        "GraspNet started in the background; the camera window "
                        "will remain responsive.",
                        flush=True,
                    )
                    grasp_future = grasp_executor.submit(
                        run_graspnet_background,
                        grasp_runtime,
                        grasp_snapshot_frame,
                        grasp_snapshot_selected,
                        cfg,
                        grasp_cfg,
                        factory_intrinsic,
                        factory_size,
                        color_from_depth,
                        color_intrinsic,
                        color_distortion,
                        color_size,
                    )
                if cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) < 1:
                    break
    finally:
        cv2.destroyAllWindows()
        grasp_executor.shutdown(wait=True, cancel_futures=False)


if __name__ == "__main__":
    main()

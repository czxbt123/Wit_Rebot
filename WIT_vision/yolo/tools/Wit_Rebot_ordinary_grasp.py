#!/usr/bin/env python3
"""Generate a bottle grasp from YOLOE geometry without loading GraspNet.

The tool is deliberately read-only: it captures one RGB-D frame, segments the
requested object, fits its supporting plane, and emits one support-normal pinch
grasp for the existing WIT IK preview/execution pipeline.
"""

from __future__ import annotations

import argparse
from datetime import datetime
import json
import os
from pathlib import Path
import sys

import cv2
import numpy as np
import yaml


PROJECT_ROOT = Path(__file__).resolve().parents[3]
GRASPNET_ROOT = PROJECT_ROOT / "WIT_vision/graspnet"
GRASPNET_TOOLS = GRASPNET_ROOT / "tools"
VISION_ROOT = PROJECT_ROOT / "WIT_vision"
for path in (GRASPNET_TOOLS, GRASPNET_ROOT, VISION_ROOT):
    sys.path.insert(0, str(path))

# Reuse the calibrated Gemini/YOLO acquisition path. Importing this module does
# not construct or load GraspNet; GraspNetRuntime is only instantiated by its
# own main().
from Wit_Rebot_infer import (  # noqa: E402
    load_color_intrinsics,
    load_source,
    resolve,
    serializable_grasps,
    target_cloud_from_yolo,
)
from wit_graspnet.geometry import (  # noqa: E402
    deproject_depth,
    fit_support_plane,
    split_target_environment,
    transform_grasp_array,
)


def arguments() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--config",
        type=Path,
        default=GRASPNET_ROOT / "config/graspnet.yaml",
    )
    parser.add_argument("--camera-serial", help="Require this calibrated camera for live capture")
    parser.add_argument("--target-class", default="bottle")
    parser.add_argument("--yolo-class", dest="yolo_classes", action="append")
    parser.add_argument("--yolo-device", help="Override the YOLO inference device, for example cpu")
    parser.add_argument("--input", type=Path, help="Use a saved RGB-D frame instead of the camera")
    parser.add_argument(
        "--surface-height-fraction", type=float, default=0.5,
        help="TCP height over the support as a fraction of the visible object height",
    )
    parser.add_argument("--target-enclosure-fraction", type=float,
                        help="Fraction of the object height enclosed from the top at final grasp")
    parser.add_argument(
        "--fingertip-to-pinch-center-m",
        type=float,
        help="Distance from fingertip TCP back to effective pinch centre [m]",
    )
    parser.add_argument(
        "--simple-dm",
        action="store_true",
        help=(
            "Use the Seeed DM-style one-shot grasp: mask OBB centre, whole-"
            "object orientation and depth-adaptive TCP insertion"
        ),
    )
    parser.add_argument("--tcp-down-offset-m", type=float, help="Override the configured TCP insertion depth")
    parser.add_argument(
        "--support-clearance-margin",
        type=float,
        help="support-normal clearance later added by the grasp planner [m]",
    )
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--preview", action="store_true")
    parser.add_argument(
        "--minimum-width",
        type=float,
        default=0.018,
        help="minimum requested jaw opening [m]",
    )
    parser.add_argument(
        "--maximum-width",
        type=float,
        default=0.083,
        help="maximum requested jaw opening [m]",
    )
    parser.add_argument(
        "--width-clearance",
        type=float,
        default=0.006,
        help="extra opening added to the measured object width [m]",
    )
    parser.add_argument(
        "--local-orientation-radius-m",
        type=float,
        help=(
            "support-plane radius around the selected TCP used to estimate the "
            "local object tangent; useful for curved objects"
        ),
    )
    return parser.parse_args()


def ordinary_candidate(
    target_cloud: np.ndarray,
    normal: np.ndarray,
    plane_offset: float,
    target_height_m: float,
    score: float,
    minimum_width_m: float,
    maximum_width_m: float,
    width_clearance_m: float,
    tcp_center_depth: np.ndarray | None = None,
    local_orientation_radius_m: float | None = None,
    closing_axis_override: np.ndarray | None = None,
) -> tuple[np.ndarray, dict]:
    """Return a GraspNet-compatible row using only target/support geometry."""

    points = np.asarray(target_cloud, dtype=np.float64)
    n = np.asarray(normal, dtype=np.float64)
    n /= np.linalg.norm(n)

    # A global PCA works for a straight bottle but points the jaws along the
    # wrong cross-section on a curved banana.  When a selected TCP is present,
    # estimate the tangent only from its neighbourhood in the support plane.
    # This keeps the rule object-agnostic: straight objects retain the same
    # axis, while curved objects use the geometry actually entering the jaws.
    orientation_points = points
    orientation_source = "whole_target"
    if tcp_center_depth is not None and local_orientation_radius_m is not None:
        radius = float(local_orientation_radius_m)
        if not 0.005 <= radius <= 0.100:
            raise ValueError("local orientation radius must be within [0.005, 0.100] m")
        displacement = points - np.asarray(tcp_center_depth, dtype=np.float64)
        planar = displacement - np.outer(displacement @ n, n)
        local = points[np.linalg.norm(planar, axis=1) <= radius]
        minimum_local_points = max(100, int(np.ceil(0.05 * len(points))))
        if len(local) >= minimum_local_points:
            orientation_points = local
            orientation_source = "tcp_local_neighbourhood"

    # Remove the support-normal component before PCA. The dominant tangent axis
    # follows the local object body; jaws close across its short axis.
    robust_center = np.median(orientation_points, axis=0)
    tangent = orientation_points - robust_center
    tangent -= np.outer(tangent @ n, n)
    covariance = tangent.T @ tangent / max(1, len(tangent) - 1)
    eigenvalues, eigenvectors = np.linalg.eigh(covariance)
    long_axis = eigenvectors[:, int(np.argmax(eigenvalues))]
    long_axis -= n * float(long_axis @ n)
    long_axis /= np.linalg.norm(long_axis)
    if closing_axis_override is None:
        closing_axis = np.cross(n, long_axis)
        closing_axis /= np.linalg.norm(closing_axis)
        closing_axis_source = "point_cloud_pca"
    else:
        closing_axis = np.asarray(closing_axis_override, dtype=np.float64)
        closing_axis -= n * float(closing_axis @ n)
        closing_axis /= np.linalg.norm(closing_axis)
        long_axis = np.cross(closing_axis, n)
        long_axis /= np.linalg.norm(long_axis)
        closing_axis_source = "mask_obb_short_axis"

    # TCP is the centre of the sharp fingertip plane. RGB-D observes mainly the
    # upper bottle surface, so place the pinch centre halfway between that
    # surface and its fitted support rather than on the visible top skin.
    measured_height = float(target_height_m)
    centre_height = 0.5 * measured_height
    current_height = float(robust_center @ n + plane_offset)
    if tcp_center_depth is None:
        tcp = robust_center + n * (centre_height - current_height)
        centre_source = "target_depth_median"
    else:
        tcp = np.asarray(tcp_center_depth, dtype=np.float64).copy()
        centre_source = "yolo_mask_obb_ray"

    across = orientation_points @ closing_axis
    measured_width = float(np.quantile(across, 0.95) - np.quantile(across, 0.05))
    width = float(
        np.clip(
            measured_width + float(width_clearance_m),
            float(minimum_width_m),
            float(maximum_width_m),
        )
    )

    approach = -n
    # Columns are GraspNet/WIT local +X approach, +Y jaw-closing axis, and +Z.
    rotation = np.column_stack((approach, closing_axis, np.cross(approach, closing_axis)))
    rotation[:, 2] /= np.linalg.norm(rotation[:, 2])
    rotation[:, 1] = np.cross(rotation[:, 2], rotation[:, 0])

    row = np.zeros((1, 17), dtype=np.float64)
    row[0, 0] = float(score)
    row[0, 1] = width
    row[0, 2] = 0.020
    row[0, 3] = 0.0
    row[0, 4:13] = rotation.reshape(-1)
    row[0, 13:16] = tcp
    row[0, 16] = 0.0
    diagnostics = {
        "measured_width_m": measured_width,
        "requested_width_m": width,
        "measured_target_height_m": measured_height,
        "tcp_height_over_support_m": centre_height,
        "long_axis_depth_frame": long_axis.tolist(),
        "closing_axis_depth_frame": closing_axis.tolist(),
        "approach_axis_depth_frame": approach.tolist(),
        "centre_source": centre_source,
        "orientation_source": orientation_source,
        "closing_axis_source": closing_axis_source,
        "orientation_point_count": int(len(orientation_points)),
        "target_point_count": int(len(points)),
        "local_orientation_radius_m": (
            float(local_orientation_radius_m)
            if local_orientation_radius_m is not None else None
        ),
    }
    return row, diagnostics


def mask_center_on_support_midplane(
    center_px: np.ndarray,
    color_intrinsic: np.ndarray,
    color_distortion: np.ndarray,
    color_from_depth: np.ndarray,
    support_normal_depth: np.ndarray,
    support_offset: float,
    centre_height_m: float,
) -> np.ndarray:
    """Intersect one calibrated color ray with the object's mid-height plane."""

    pixel = np.asarray(center_px, dtype=np.float64).reshape(1, 1, 2)
    normalized = cv2.undistortPoints(
        pixel,
        np.asarray(color_intrinsic, dtype=np.float64),
        np.asarray(color_distortion, dtype=np.float64),
    ).reshape(2)
    ray_color = np.array([normalized[0], normalized[1], 1.0], dtype=np.float64)
    depth_from_color = np.linalg.inv(np.asarray(color_from_depth, dtype=np.float64))
    origin_depth = depth_from_color[:3, 3]
    ray_depth = depth_from_color[:3, :3] @ ray_color
    normal = np.asarray(support_normal_depth, dtype=np.float64)
    normal /= np.linalg.norm(normal)
    denominator = float(normal @ ray_depth)
    if abs(denominator) < 1e-8:
        raise RuntimeError("target-centre ray is parallel to the support plane")
    distance = (
        float(centre_height_m)
        - float(support_offset)
        - float(normal @ origin_depth)
    ) / denominator
    if distance <= 0.0:
        raise RuntimeError("target-centre ray intersects behind the color camera")
    return origin_depth + distance * ray_depth


def show_preview(image: np.ndarray, selected: dict, diagnostics: dict) -> None:
    if not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
        raise RuntimeError("--preview requires a desktop display")
    canvas = image.copy()
    text = (
        f"ordinary YOLO+geometry: {selected['class_name']} "
        f"{selected['score']:.2f}  jaw={diagnostics['requested_width_m']*1000:.1f}mm"
    )
    cv2.rectangle(canvas, (0, 0), (canvas.shape[1], 55), (20, 20, 20), -1)
    cv2.putText(canvas, text, (20, 38), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)
    cv2.namedWindow("WIT ordinary grasp (Q/Esc/Enter closes)", cv2.WINDOW_NORMAL)
    cv2.resizeWindow("WIT ordinary grasp (Q/Esc/Enter closes)", 1280, 720)
    cv2.imshow("WIT ordinary grasp (Q/Esc/Enter closes)", canvas)
    while True:
        key = cv2.waitKey(50) & 0xFF
        if key in (ord("q"), 27, 10, 13):
            break
        if cv2.getWindowProperty("WIT ordinary grasp (Q/Esc/Enter closes)", cv2.WND_PROP_VISIBLE) < 1:
            break
    cv2.destroyAllWindows()


def main() -> int:
    args = arguments()
    if not 0.0 < args.minimum_width <= args.maximum_width <= 0.085:
        raise ValueError("jaw width bounds must satisfy 0 < min <= max <= 0.085 m")
    cfg = yaml.safe_load(args.config.read_text(encoding="utf-8"))

    # load_source expects the same small argument surface as Wit_Rebot_infer.py.
    args.live, args.example = args.input is None, False
    if not 0.0 < args.surface_height_fraction <= 1.0:
        raise ValueError("surface height fraction must be within (0, 1]")
    depth, intrinsic, color_from_depth, color_bgr, source = load_source(args, cfg)
    if color_bgr is None:
        raise RuntimeError("Gemini returned no color frame")
    depth_cfg = cfg["depth"]
    scene_cloud = deproject_depth(
        depth,
        intrinsic,
        float(depth_cfg["minimum_m"]),
        float(depth_cfg["maximum_m"]),
        np.asarray(depth_cfg["workspace_min_m"]),
        np.asarray(depth_cfg["workspace_max_m"]),
    )
    target_cloud, target, annotated = target_cloud_from_yolo(
        args, cfg, color_bgr, depth, intrinsic, color_from_depth, depth_cfg
    )

    support_cfg = cfg["support_surface"]
    environment = split_target_environment(
        scene_cloud,
        target_cloud,
        float(support_cfg.get("target_exclusion_distance_m", 0.004)),
    )
    plane = fit_support_plane(
        environment,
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
        seed=args.seed,
    )
    selected = target["selected"]
    color_k, color_d, _ = load_color_intrinsics(
        resolve(cfg["camera"]["color_intrinsics"])
    )
    mask_center_key = (
        "mask_obb_center_px"
        if args.simple_dm
        else ("pinch_center_px" if "pinch_center_px" in target else "mask_obb_center_px")
    )
    mask_center = np.asarray(target[mask_center_key], dtype=np.float64)
    tcp_center = mask_center_on_support_midplane(
        mask_center,
        color_k,
        color_d,
        color_from_depth,
        plane.normal,
        plane.offset,
        args.surface_height_fraction * float(plane.target_height_m),
    )
    ordinary_cfg = cfg.get("ordinary_grasp", {})
    local_orientation_radius_m = None
    if not args.simple_dm:
        local_orientation_radius_m = float(
            args.local_orientation_radius_m
            if args.local_orientation_radius_m is not None
            else ordinary_cfg.get("local_orientation_radius_m", 0.025)
        )
    target_enclosure_fraction = float(
        args.target_enclosure_fraction if args.target_enclosure_fraction is not None
        else ordinary_cfg.get("target_enclosure_fraction", 0.50)
    )
    if not 0.0 < target_enclosure_fraction < 1.0:
        raise ValueError(
            "ordinary_grasp.target_enclosure_fraction must be within (0, 1)"
        )
    fingertip_to_pinch_center_m = float(
        args.fingertip_to_pinch_center_m
        if args.fingertip_to_pinch_center_m is not None
        else ordinary_cfg.get("fingertip_to_pinch_center_m", 0.0)
    )
    if not 0.0 <= fingertip_to_pinch_center_m <= 0.040:
        raise ValueError(
            "ordinary_grasp.fingertip_to_pinch_center_m must be within [0, 0.040]"
        )
    tcp_height_bias_m = float(ordinary_cfg.get("tcp_height_bias_m", 0.0))
    if not -0.030 <= tcp_height_bias_m <= 0.030:
        raise ValueError("ordinary_grasp.tcp_height_bias_m must be within [-0.030, 0.030]")
    planner_clearance_m = (
        float(args.support_clearance_margin)
        if args.support_clearance_margin is not None
        else float(
            ordinary_cfg.get("planner_support_clearance_margin_m", 0.005)
        )
    )
    if not 0.0 <= planner_clearance_m <= 0.020:
        raise ValueError("support clearance margin must be within [0, 0.020]")
    desired_final_pinch_height_m = (
        1.0 - target_enclosure_fraction
    ) * float(plane.target_height_m) + tcp_height_bias_m
    desired_final_tcp_height_m = (
        desired_final_pinch_height_m - fingertip_to_pinch_center_m
    )
    # The candidate starts on the selected depth section (normally object
    # half-height).  Lower it only far enough that, after the planner restores
    # its support clearance, the effective pinch centre remains at the
    # requested un-enclosed fraction of the measured object height.  The sharp
    # fingertip TCP is farther along the approach direction by the physical
    # tip-to-pinch distance.  link6 -> tcp_link is already represented by URDF.
    tcp_down_offset_m = (
        args.surface_height_fraction * float(plane.target_height_m)
        - desired_final_tcp_height_m
        + planner_clearance_m
    )
    if args.tcp_down_offset_m is not None:
        tcp_down_offset_m = args.tcp_down_offset_m
    if not 0.0 <= tcp_down_offset_m <= 0.040:
        raise ValueError("ordinary_grasp.tcp_down_offset_m must be within [0, 0.040]")
    planned_tcp_height_over_support_m = (
        args.surface_height_fraction * float(plane.target_height_m)
        - tcp_down_offset_m
        + planner_clearance_m
    )
    tcp_center -= plane.normal * tcp_down_offset_m
    closing_axis_override = None
    if args.simple_dm:
        short_axis_px = np.asarray(
            target["mask_obb_short_axis_px"], dtype=np.float64
        )
        axis_pixels = 10.0
        first_axis_point = mask_center_on_support_midplane(
            mask_center - axis_pixels * short_axis_px,
            color_k,
            color_d,
            color_from_depth,
            plane.normal,
            plane.offset,
            args.surface_height_fraction * float(plane.target_height_m),
        )
        second_axis_point = mask_center_on_support_midplane(
            mask_center + axis_pixels * short_axis_px,
            color_k,
            color_d,
            color_from_depth,
            plane.normal,
            plane.offset,
            args.surface_height_fraction * float(plane.target_height_m),
        )
        closing_axis_override = second_axis_point - first_axis_point
    grasps_depth, diagnostics = ordinary_candidate(
        target_cloud,
        plane.normal,
        plane.offset,
        plane.target_height_m,
        float(selected["score"]),
        args.minimum_width,
        args.maximum_width,
        args.width_clearance,
        tcp_center,
        local_orientation_radius_m,
        closing_axis_override,
    )
    if not args.simple_dm and "pinch_center_px" in target:
        diagnostics["centre_source"] = "banana_interior_ray"
    elif args.simple_dm:
        diagnostics["centre_source"] = "mask_obb_ray_simple_dm"
        diagnostics["pipeline_mode"] = "simple_dm_one_shot"
    diagnostics["tcp_down_offset_m"] = tcp_down_offset_m
    diagnostics["target_enclosure_fraction"] = target_enclosure_fraction
    diagnostics["fingertip_to_pinch_center_m"] = (
        fingertip_to_pinch_center_m
    )
    diagnostics["planned_pinch_height_over_support_m"] = (
        desired_final_pinch_height_m
    )
    diagnostics["tcp_height_bias_m"] = tcp_height_bias_m
    diagnostics["planner_support_clearance_margin_m"] = planner_clearance_m
    diagnostics["planned_tcp_height_over_support_m"] = (
        planned_tcp_height_over_support_m
    )
    grasps_color = transform_grasp_array(grasps_depth, color_from_depth)
    target["support_surface"] = {
        "enabled": True,
        "found": True,
        "requested_mode": "tabletop",
        "applied_mode": "tabletop",
        "normal_depth_frame": plane.normal.tolist(),
        "offset": float(plane.offset),
        "inlier_count": int(plane.inlier_count),
        "rmse_m": float(plane.rmse_m),
        "target_height_m": float(plane.target_height_m),
        "support_depth_delta_m": float(plane.support_depth_delta_m),
    }

    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    output = (args.output or GRASPNET_ROOT / "records" / f"ordinary_grasp_{stamp}.json").resolve()
    output.parent.mkdir(parents=True, exist_ok=True)
    document = {
        "schema_version": 1,
        "model": "yoloe_support_plane_obb_no_graspnet",
        "source": source,
        "depth_points": int(len(scene_cloud)),
        "target": target,
        "statistics": {"after_support_constraints": 1, **diagnostics},
        "frames": {
            "depth_optical_frame": serializable_grasps(grasps_depth),
            "color_optical_frame": serializable_grasps(grasps_color),
        },
        "safety": "candidate generation only; no robot command was issued",
    }
    output.write_text(json.dumps(document, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    cv2.imwrite(str(output.with_suffix(".target.png")), annotated)
    np.savez_compressed(
        output.with_suffix(".npz"),
        depth_mm=depth,
        color_bgr=color_bgr,
        intrinsic=intrinsic,
        color_from_depth=color_from_depth,
        scene_cloud=scene_cloud,
        target_cloud=target_cloud,
        grasps_depth=grasps_depth,
        grasps_color=grasps_color,
    )
    print(f"detected={selected['class_name']} score={selected['score']:.3f}")
    print(
        f"object_height={plane.target_height_m*1000:.1f} mm "
        f"measured_width={diagnostics['measured_width_m']*1000:.1f} mm "
        f"jaw={diagnostics['requested_width_m']*1000:.1f} mm "
        f"tcp_down={tcp_down_offset_m*1000:.1f} mm"
    )
    print(f"saved: {output}")
    if args.preview:
        show_preview(annotated, selected, diagnostics)
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (OSError, RuntimeError, ValueError, KeyError, json.JSONDecodeError, yaml.YAMLError) as error:
        print(f"ERROR: {error}", file=sys.stderr)
        raise SystemExit(1)

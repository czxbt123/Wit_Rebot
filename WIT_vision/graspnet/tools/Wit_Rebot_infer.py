#!/usr/bin/env python3
"""Run one read-only GraspNet inference from example data, NPZ, or live camera."""

from __future__ import annotations

import argparse
import json
import os
import sys
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
import scipy.io
import yaml

ROOT = Path(__file__).resolve().parents[1]
VISION = ROOT.parent
REPO = VISION.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(VISION))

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
from wit_vision.camera import open_camera  # noqa: E402
from wit_vision.camera.selection import selected_camera_paths  # noqa: E402
from wit_vision.preview_layout import split_view  # noqa: E402


def arguments() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=ROOT / "config/graspnet.yaml")
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--example", action="store_true", help="use official example_data")
    source.add_argument("--input", type=Path, help="NPZ containing depth_mm and intrinsic")
    source.add_argument("--live", action="store_true", help="capture one configured RGB-D frame")
    parser.add_argument("--output", type=Path)
    parser.add_argument("--wait-for-frame", action="store_true",
                        help="预加载模型，收到标准输入中的 FRAME 后再读取 --input")
    parser.add_argument("--adaptive-context", action="store_true",
                        help="同一帧按需尝试多个点云半径，整机验碰后去重")
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument(
        "--preview",
        action="store_true",
        help="show Open3D scene/target clouds and grasp candidates for review",
    )
    parser.add_argument("--target-class", help="YOLOE text prompt to isolate before grasping")
    parser.add_argument(
        "--yolo-class",
        dest="yolo_classes",
        action="append",
        help="additional YOLOE prompt; repeat for multiple classes",
    )
    return parser.parse_args()


def resolve(path: str | Path) -> Path:
    value = Path(path).expanduser()
    return value if value.is_absolute() else (ROOT / value).resolve()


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
    intrinsic = np.array(
        [[values["fx"], 0.0, values["cx"]], [0.0, values["fy"], values["cy"]], [0.0, 0.0, 1.0]],
        dtype=np.float64,
    )
    return (
        intrinsic,
        np.asarray(values["distortion_opencv"], dtype=np.float64),
        (int(values["width"]), int(values["height"])),
    )


def load_source(
    args: argparse.Namespace, cfg: dict
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray | None, str]:
    if args.example:
        data = ROOT / "vendor/graspnet-baseline/doc/example_data"
        depth = cv2.imread(str(data / "depth.png"), cv2.IMREAD_UNCHANGED).astype(np.float32)
        meta = scipy.io.loadmat(data / "meta.mat")
        color = cv2.imread(str(data / "color.png"), cv2.IMREAD_COLOR)
        return depth, np.asarray(meta["intrinsic_matrix"]), np.eye(4), color, "official_example"
    if args.input:
        values = np.load(args.input)
        transform = values["color_from_depth"] if "color_from_depth" in values else np.eye(4)
        color = values["color_bgr"] if "color_bgr" in values else None
        return values["depth_mm"], values["intrinsic"], transform, color, str(args.input)

    camera_config, factory_path, _ = selected_camera_paths(cfg)
    factory_intrinsic, factory_size, color_from_depth = load_factory(
        factory_path
    )
    with open_camera(camera_config) as camera:
        expected_serial = getattr(args, "camera_serial", None)
        if expected_serial:
            serial = camera.serial_number
            if serial != expected_serial:
                raise ValueError(f"RGB-D serial {serial} does not match hand-eye camera {expected_serial}")
        frame = None
        # Warm up the stream so camera controls and depth registration settle.
        for _ in range(120):
            candidate = camera.read(2000)
            if (
                candidate is not None
                and candidate.depth_mm is not None
                and candidate.color_bgr is not None
            ):
                frame = candidate
        if frame is None or frame.depth_mm is None:
            raise RuntimeError("configured RGB-D camera did not return a depth frame")
        depth = frame.depth_mm.astype(np.float32)
        color = None if frame.color_bgr is None else frame.color_bgr.copy()
    intrinsic = scale_intrinsics(
        factory_intrinsic,
        factory_size,
        (depth.shape[1], depth.shape[0]),
    )
    return depth, intrinsic, color_from_depth, color, f"{camera.__class__.__name__}_live"


def target_detector(args, cfg):
    from wit_yolo.runtime import YoloERuntime

    yolo_config_path = resolve(cfg["targeting"]["yolo_config"])
    yolo_root = yolo_config_path.parents[1]
    yolo_cfg = yaml.safe_load(yolo_config_path.read_text(encoding="utf-8"))

    def yolo_resolve(value: str | Path) -> Path:
        path = Path(value).expanduser()
        return path if path.is_absolute() else (yolo_root / path).resolve()

    classes = list(args.yolo_classes or yolo_cfg["classes"])
    if args.target_class.lower() not in {name.lower() for name in classes}:
        classes.insert(0, args.target_class)
    model_cfg = yolo_cfg["model"]
    device = str(getattr(args, "yolo_device", None) or model_cfg["device"])
    if device == "auto":
        import torch
        device = "cuda:0" if torch.cuda.is_available() else "cpu"
    return YoloERuntime(
        yolo_resolve(model_cfg["weights"]),
        yolo_resolve(model_cfg["text_encoder"]),
        classes,
        device,
        int(model_cfg["image_size"]),
        float(model_cfg["confidence_threshold"]),
        float(model_cfg["iou_threshold"]),
    )


def target_cloud_from_yolo(
    args: argparse.Namespace,
    cfg: dict,
    color_bgr: np.ndarray,
    depth: np.ndarray,
    depth_intrinsic: np.ndarray,
    color_from_depth: np.ndarray,
    depth_cfg: dict,
) -> tuple[np.ndarray, dict, np.ndarray]:
    from wit_yolo.runtime import Detection, dilate_mask, draw_detections, erode_mask

    yolo_cfg = yaml.safe_load(resolve(cfg["targeting"]["yolo_config"]).read_text())
    detections = None
    selected = None
    prompts = None
    input_path = getattr(args, "input", None)
    if input_path is not None:
        with np.load(input_path) as saved:
            cached_keys = {
                "selected_target_mask",
                "selected_target_class",
                "selected_target_score",
                "selected_target_bbox_xyxy",
            }
            if cached_keys.issubset(saved.files):
                class_name = str(saved["selected_target_class"].item())
                if class_name.strip().lower() == args.target_class.strip().lower():
                    selected = Detection(
                        class_name=class_name,
                        score=float(saved["selected_target_score"].item()),
                        bbox_xyxy=tuple(
                            int(value)
                            for value in saved[
                                "selected_target_bbox_xyxy"
                            ].tolist()
                        ),
                        mask=saved["selected_target_mask"].astype(bool),
                    )
                    if selected.mask.shape != color_bgr.shape[:2]:
                        raise RuntimeError(
                            "cached target mask does not match the saved color frame"
                        )
                    detections = [selected]
                    prompts = [class_name]
    if selected is None:
        detector = target_detector(args, cfg)
        detections = detector.detect(color_bgr)
        selected = detector.select(detections, args.target_class)
        prompts = detector.classes
    if selected is None:
        observed = ", ".join(item.class_name for item in detections) or "none"
        raise RuntimeError(f"target class '{args.target_class}' was not detected; observed: {observed}")

    selection_cfg = yolo_cfg["selection"]
    mask = erode_mask(selected.mask, int(selection_cfg.get("mask_erosion_px", 0)))
    mask = dilate_mask(mask, int(selection_cfg.get("mask_dilation_px", 0)))
    _, _, color_intrinsics_path = selected_camera_paths(cfg)
    color_k, color_d, calibrated_size = load_color_intrinsics(
        color_intrinsics_path
    )
    actual_size = (color_bgr.shape[1], color_bgr.shape[0])
    if actual_size != calibrated_size:
        raise RuntimeError(
            f"color frame {actual_size} does not match calibrated size {calibrated_size}"
        )
    raw_cloud = deproject_depth_through_color_mask(
        depth,
        depth_intrinsic,
        color_k,
        color_d,
        color_from_depth,
        mask,
        float(depth_cfg["minimum_m"]),
        float(depth_cfg["maximum_m"]),
        np.asarray(depth_cfg["workspace_min_m"]),
        np.asarray(depth_cfg["workspace_max_m"]),
    )
    foreground_cfg = cfg["targeting"].get("foreground_depth_filter", {})
    if foreground_cfg.get("enabled", False):
        cloud, foreground_diagnostics = filter_foreground_depth_layer(
            raw_cloud,
            float(foreground_cfg["histogram_bin_m"]),
            float(foreground_cfg["valley_ratio"]),
            int(foreground_cfg["minimum_gap_bins"]),
            float(foreground_cfg["minimum_layer_fraction"]),
            float(foreground_cfg["minimum_second_peak_fraction"]),
            float(foreground_cfg["cutoff_padding_m"]),
        )
    else:
        cloud = raw_cloud
        foreground_diagnostics = {
            "applied": False,
            "input_points": len(raw_cloud),
            "output_points": len(raw_cloud),
            "cutoff_m": None,
        }
    minimum = int(cfg["targeting"]["minimum_target_points"])
    if len(cloud) < minimum:
        raise RuntimeError(f"only {len(cloud)} target depth points were found; need at least {minimum}")
    mask_rows, mask_columns = np.nonzero(mask)
    if not len(mask_columns):
        raise RuntimeError("selected target has an empty segmentation mask")
    mask_points = np.column_stack((mask_columns, mask_rows)).astype(np.float32)
    mask_obb = cv2.minAreaRect(mask_points)
    mask_obb_center = mask_obb[0]
    mask_obb_corners = cv2.boxPoints(mask_obb)
    mask_obb_edges = np.roll(mask_obb_corners, -1, axis=0) - mask_obb_corners
    mask_obb_edge_lengths = np.linalg.norm(mask_obb_edges, axis=1)
    short_axis_px = mask_obb_edges[int(np.argmin(mask_obb_edge_lengths))]
    short_axis_px /= max(float(np.linalg.norm(short_axis_px)), 1e-9)
    if short_axis_px[0] < 0.0:
        short_axis_px = -short_axis_px
    metadata = {
        "requested_class": args.target_class,
        "prompts": prompts,
        "detections": [item.to_dict() for item in detections],
        "selected": selected.to_dict(),
        "foreground_depth_filter": foreground_diagnostics,
        "target_depth_points": len(cloud),
        # The mask OBB centre remains stable when transparent or reflective
        # objects have depth only on a small, biased part of their surface.
        "mask_obb_center_px": [float(mask_obb_center[0]), float(mask_obb_center[1])],
        "mask_obb_short_axis_px": short_axis_px.tolist(),
    }
    annotated = draw_detections(color_bgr, detections, selected)
    if selected.class_name == "banana":
        from wit_yolo.runtime import banana_grasp_pixel
        pixel = banana_grasp_pixel(selected.mask)
        metadata["pinch_center_px"] = list(pixel)
        cv2.drawMarker(annotated, pixel, (0, 0, 255), cv2.MARKER_CROSS, 28, 3)
    return cloud, metadata, annotated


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


def show_preview(
    scene_cloud: np.ndarray,
    target_cloud: np.ndarray | None,
    grasps_depth: np.ndarray,
    diagnostic_grasps_depth: np.ndarray,
    grasp_group_type: type,
    color_bgr: np.ndarray,
    color_intrinsic: np.ndarray,
    color_distortion: np.ndarray,
    color_from_depth: np.ndarray,
    *,
    full_path_validated: bool = False,
) -> bool:
    """Review the actual 3D cloud and GraspNet gripper candidates.

    Enter explicitly accepts the candidates.  Closing the window, Q, or Esc
    rejects them so a dismissed review can never continue into robot motion.
    """

    if not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
        raise RuntimeError("--preview requires a desktop DISPLAY or WAYLAND_DISPLAY")
    import open3d as o3d

    display_flip = np.diag([1.0, -1.0, -1.0, 1.0])

    def projected_rgb(points: np.ndarray) -> np.ndarray:
        """Sample the calibrated color image for depth-frame XYZ points."""
        values = np.asarray(points, dtype=np.float64)
        points_color = (
            values @ np.asarray(color_from_depth[:3, :3], dtype=np.float64).T
            + np.asarray(color_from_depth[:3, 3], dtype=np.float64)
        )
        colors = np.full((len(values), 3), 0.58, dtype=np.float64)
        in_front = points_color[:, 2] > 1e-6
        if not np.any(in_front):
            return colors
        projected, _ = cv2.projectPoints(
            points_color[in_front],
            np.zeros(3, dtype=np.float64),
            np.zeros(3, dtype=np.float64),
            np.asarray(color_intrinsic, dtype=np.float64),
            np.asarray(color_distortion, dtype=np.float64),
        )
        pixels = np.rint(projected.reshape(-1, 2)).astype(np.int64)
        height, width = color_bgr.shape[:2]
        inside = (
            (pixels[:, 0] >= 0)
            & (pixels[:, 0] < width)
            & (pixels[:, 1] >= 0)
            & (pixels[:, 1] < height)
        )
        source_indices = np.flatnonzero(in_front)[inside]
        valid_pixels = pixels[inside]
        colors[source_indices] = (
            color_bgr[valid_pixels[:, 1], valid_pixels[:, 0], ::-1]
            .astype(np.float64)
            / 255.0
        )
        return colors

    def point_geometry(points: np.ndarray):
        values = np.asarray(points, dtype=np.float64)
        colors = projected_rgb(values)
        # Keep interaction smooth on full-resolution D405 captures while
        # retaining the complete target cloud for visual inspection.
        if len(values) > 180_000:
            step = int(np.ceil(len(values) / 180_000))
            values = values[::step]
            colors = colors[::step]
        geometry = o3d.geometry.PointCloud()
        geometry.points = o3d.utility.Vector3dVector(values)
        geometry.colors = o3d.utility.Vector3dVector(colors)
        geometry.transform(display_flip)
        return geometry

    geometries = [point_geometry(scene_cloud)]
    if target_cloud is not None and len(target_cloud):
        target_geometry = point_geometry(target_cloud)
        geometries.append(target_geometry)
        target_box = target_geometry.get_oriented_bounding_box()
        target_box.color = (1.0, 0.45, 0.0)
        geometries.append(target_box)
    safe_candidates = len(grasps_depth) > 0
    displayed_grasps = (
        grasps_depth if safe_candidates else diagnostic_grasps_depth[:10]
    )
    if len(displayed_grasps):
        # Seed's GraspNet demo uses this same GraspGroup conversion. Green is
        # reserved for a candidate that has also passed whole-robot path
        # validation; inference-local candidates are blue, and rejected
        # diagnostics are orange.
        group = grasp_group_type(np.asarray(displayed_grasps[:10]).copy())
        group.transform(display_flip)
        grippers = group.to_open3d_geometry_list()
        for index, gripper in enumerate(grippers):
            candidate_color = (
                [0.05, 0.95, 0.10]
                if safe_candidates and full_path_validated and index == 0
                else [0.05, 0.55, 0.25]
                if safe_candidates and full_path_validated
                else [0.05, 0.45, 1.0]
                if safe_candidates
                else [1.0, 0.28, 0.0]
            )
            gripper.paint_uniform_color(candidate_color)
        geometries.extend(grippers)
    geometries.append(o3d.geometry.TriangleMesh.create_coordinate_frame(size=0.08))

    viewer = o3d.visualization.VisualizerWithKeyCallback()
    if safe_candidates and full_path_validated:
        title = (
            "WIT GraspNet VALIDATED | bright green=selected, dark green=alternatives | "
            "Enter execute, Q/Esc cancel"
        )
    elif safe_candidates:
        title = "WIT GraspNet LOCAL FILTER ONLY | Enter accept, Q/Esc cancel"
    else:
        title = (
            "WIT GraspNet REJECTED BY FULL PATH CHECK | "
            "orange=diagnostic only | Q/Esc close"
        )
    left, top, width, height = split_view(right=True) or (50, 50, 1280, 720)
    if not viewer.create_window(title, width=width, height=height, left=left, top=top):
        viewer.destroy_window()
        raise RuntimeError("Open3D grasp preview window could not be created")
    for geometry in geometries:
        viewer.add_geometry(geometry)
    options = viewer.get_render_option()
    options.background_color = np.asarray([0.97, 0.97, 0.97])
    options.point_size = 2.0
    decision = {"accepted": False, "made": False}

    def accept(window):
        decision.update(accepted=safe_candidates, made=True)
        window.close()
        return False

    def cancel(window):
        decision.update(accepted=False, made=True)
        window.close()
        return False

    # GLFW key codes: Enter=257, keypad Enter=335, Escape=256.
    for key in (257, 335):
        viewer.register_key_callback(key, accept)
    for key in (ord("Q"), 256):
        viewer.register_key_callback(key, cancel)
    viewer.run()
    viewer.destroy_window()
    return bool(decision["made"] and decision["accepted"])


def draw_grasp_candidates(
    image_bgr: np.ndarray,
    target_metadata: dict | None,
    grasps_color: np.ndarray,
    color_intrinsics_path: Path,
) -> np.ndarray:
    """Render ranked GraspNet candidate centres and axes on the color image."""

    canvas = image_bgr.copy()
    values = yaml.safe_load(color_intrinsics_path.read_text(encoding="utf-8"))["color"]
    intrinsic = np.array(
        [
            [values["fx"], 0.0, values["cx"]],
            [0.0, values["fy"], values["cy"]],
            [0.0, 0.0, 1.0],
        ],
        dtype=np.float64,
    )
    distortion = np.asarray(values["distortion_opencv"], dtype=np.float64)

    def project(points: np.ndarray) -> np.ndarray | None:
        if np.any(points[:, 2] <= 0.0):
            return None
        pixels, _ = cv2.projectPoints(
            points.astype(np.float64),
            np.zeros(3),
            np.zeros(3),
            intrinsic,
            distortion,
        )
        return np.rint(pixels.reshape(-1, 2)).astype(int)

    height, width = canvas.shape[:2]
    rendered = 0
    for rank, row in enumerate(grasps_color[:10], start=1):
        rotation = row[4:13].reshape(3, 3)
        center = row[13:16]
        half_width = max(float(row[1]) * 0.5, 0.012)
        points = np.stack(
            (
                center,
                center - rotation[:, 1] * half_width,
                center + rotation[:, 1] * half_width,
                center - rotation[:, 0] * 0.04,
            )
        )
        pixels = project(points)
        if pixels is None:
            continue
        if not (0 <= pixels[0, 0] < width and 0 <= pixels[0, 1] < height):
            continue
        center_px, jaw_a, jaw_b, approach = map(tuple, pixels)
        cv2.line(canvas, jaw_a, jaw_b, (0, 255, 255), 3, cv2.LINE_AA)
        cv2.arrowedLine(
            canvas, approach, center_px, (0, 80, 255), 3, cv2.LINE_AA,
            tipLength=0.25,
        )
        cv2.circle(canvas, center_px, 6, (50, 255, 50), -1, cv2.LINE_AA)
        cv2.putText(
            canvas,
            str(rank),
            (center_px[0] + 8, center_px[1] - 8),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.65,
            (255, 255, 255),
            2,
            cv2.LINE_AA,
        )
        rendered += 1

    panel_height = 74
    overlay = canvas.copy()
    cv2.rectangle(overlay, (0, 0), (width, panel_height), (16, 19, 24), -1)
    cv2.addWeighted(overlay, 0.82, canvas, 0.18, 0.0, canvas)
    target_name = target_metadata["selected"]["class_name"] if target_metadata else "scene"
    first = f"YOLOE target={target_name}  GraspNet candidates={len(grasps_color)}"
    second = (
        f"displayed={rendered}  top score={grasps_color[0, 0]:.3f}  "
        f"width={grasps_color[0, 1] * 1000.0:.1f} mm"
        if len(grasps_color)
        else "No grasp survived the configured safety filters"
    )
    cv2.putText(canvas, first, (18, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.72, (0, 255, 255), 2)
    cv2.putText(canvas, second, (18, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.62, (255, 255, 255), 2)
    return canvas


def _load_runtime(cfg):
    return GraspNetRuntime(
        ROOT / "vendor/graspnet-baseline",
        resolve(cfg["model"]["checkpoint"]),
        int(cfg["model"]["num_view"]),
        str(cfg["model"]["device"]),
    )


def adaptive_radii(target, context):
    """Use robust 3D extent, then adjacent scales and the original context."""
    options = context["adaptive"]
    lo, hi, step = (float(options[k]) for k in ("min_radius_m", "max_radius_m", "step_m"))
    legacy = float(context["radius_m"])
    if not (0 < step <= lo <= legacy <= hi <= float(context["collision_radius_m"])
            and int(options["minimum_candidates"]) > 0):
        raise ValueError("invalid adaptive context limits")
    distances = np.linalg.norm(target - np.median(target, axis=0), axis=1)
    first = np.clip(np.ceil(np.percentile(distances, 90) / step) * step, lo, hi)
    return list(dict.fromkeys(
        round(float(np.clip(r, lo, hi)), 6) for r in (first, first-step, first+step, legacy)
    ))


def _infer_scale(args, cfg, runtime, inference_cloud, collision_cloud, cloud,
                 target_cloud, support_plane):
    context_cfg = cfg.get("targeting", {}).get("local_context", {})
    support_cfg = cfg.get("support_surface", {})
    if target_cloud is not None and context_cfg.get("enabled", False):
        sampled = sample_target_weighted_context(
            inference_cloud,
            target_cloud,
            int(cfg["model"]["num_point"]),
            float(context_cfg.get("target_sample_fraction", 0.0)),
            args.seed,
        )
    else:
        sampled = sample_points(inference_cloud, int(cfg["model"]["num_point"]), args.seed)
    post = cfg["postprocess"]
    grasps_depth, stats = runtime.infer(
        sampled,
        collision_cloud,
        float(post["collision_threshold"]),
        float(post["voxel_size_m"]),
        float(post["approach_distance_m"]),
        float(post.get("minimum_score", 0.0)),
    )
    before_width = len(grasps_depth)
    grasps_depth = grasps_depth[grasps_depth[:, 1] <= float(post["maximum_gripper_width_m"])]
    stats["width_removed"] = before_width - len(grasps_depth)
    if target_cloud is not None:
        before_target = len(grasps_depth)
        grasps_depth, target_distances = filter_grasps_by_target_distance(
            grasps_depth,
            target_cloud,
            float(post["maximum_target_surface_distance_m"]),
        )
        stats["target_distance_removed"] = before_target - len(grasps_depth)
        stats["observed_target_distance_max_m"] = (
            float(np.max(target_distances)) if len(target_distances) else None
        )
        accepted_distances = target_distances[
            target_distances <= float(post["maximum_target_surface_distance_m"])
        ]
        stats["accepted_target_distance_max_m"] = (
            float(np.max(accepted_distances)) if len(accepted_distances) else None
        )
    if not args.adaptive_context:
        grasps_depth, nms_removed = runtime.non_maximum_suppression(
            grasps_depth,
            float(post["nms_translation_threshold_m"]),
            float(post["nms_rotation_threshold_deg"]),
        )
        stats["nms_removed"] = nms_removed
        stats["after_nms"] = len(grasps_depth)
    # Diagnostic proposals never enter the executable candidate list.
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
            mesh_translation = np.asarray(
                mesh_cfg.get("mesh_to_tcp_translation_m", [0.0, 0.0, 0.0]),
                dtype=np.float64,
            )
            if mesh_translation.shape != (3,):
                raise ValueError(
                    "mesh_to_tcp_translation_m must contain three values"
                )
            # The STL vertices are expressed from each finger-link origin,
            # while GraspNet candidates are placed at tcp_link.  Apply the
            # same calibrated link-to-TCP transform used by the planner so
            # inference and trajectory validation evaluate identical geometry.
            left_finger = load_stl_vertices(
                str(resolve(mesh_cfg["left_finger"]))
            ) + mesh_translation
            right_finger = load_stl_vertices(
                str(resolve(mesh_cfg["right_finger"]))
            ) + mesh_translation
            (
                grasps_depth,
                insertion_ok,
                clearances,
                requested_depths,
            ) = adjust_grasp_depths_for_tcp_mesh(
                grasps_depth,
                support_plane,
                left_finger,
                right_finger,
                None,
                float(mesh_cfg["support_tip_length_m"]),
                float(support_cfg["minimum_gripper_clearance_m"]),
                float(mesh_cfg["minimum_insertion_m"]),
            )
            adjusted_depths = grasps_depth[:, 3]
            stats["tcp_mesh_enabled"] = True
            stats["tcp_insertion_adjusted"] = int(
                np.count_nonzero(adjusted_depths < requested_depths - 1e-9)
            )
            stats["tcp_insertion_rejected"] = int(np.count_nonzero(~insertion_ok))
            stats["requested_insertion_min_m"] = float(np.min(requested_depths))
            stats["requested_insertion_max_m"] = float(np.max(requested_depths))
            stats["adjusted_insertion_min_m"] = float(np.min(adjusted_depths))
            stats["adjusted_insertion_max_m"] = float(np.max(adjusted_depths))
        else:
            clearances = box_clearances
            stats["tcp_mesh_enabled"] = False
        angle_ok = approach_angles <= float(support_cfg["maximum_approach_angle_deg"])
        # Preserve the inclusive configured boundary in the presence of tiny
        # floating-point error (for example -3.0000000000000027 mm versus an
        # allowed -3.0 mm light-contact clearance).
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
        stats["support_angle_removed"] = int(np.count_nonzero(~angle_ok))
        clearance_warnings = int(np.count_nonzero(angle_ok & ~clearance_ok))
        stats["support_clearance_policy"] = clearance_policy
        stats["support_clearance_comparison_epsilon_m"] = clearance_epsilon_m
        stats["support_clearance_warning_count"] = clearance_warnings
        stats["support_clearance_removed"] = (
            clearance_warnings if clearance_policy == "strict" else 0
        )
        stats["support_approach_angle_min_deg"] = float(np.min(approach_angles))
        stats["support_approach_angle_max_deg"] = float(np.max(approach_angles))
        stats["support_clearance_min_m"] = float(np.min(clearances))
        stats["support_clearance_max_m"] = float(np.max(clearances))
        support_keep = angle_ok & insertion_ok & (
            clearance_ok if clearance_policy == "strict" else True
        )
        grasps_depth = grasps_depth[support_keep]
    if target_cloud is not None and len(grasps_depth):
        # Use a slightly wider target-association radius only for semantic
        # occupancy.  RGB-mask/depth-registration edge points otherwise look
        # like a foreign obstacle inside the jaws.  The network collision
        # cloud above deliberately retains its tighter exclusion radius.
        semantic_environment = split_target_environment(
            cloud,
            target_cloud,
            float(
                support_cfg.get(
                    "semantic_target_exclusion_distance_m",
                    support_cfg["target_exclusion_distance_m"],
                )
            ),
        )
        if support_plane is not None:
            semantic_environment, support_points_ignored = (
                filter_environment_above_support(
                    semantic_environment,
                    support_plane,
                    float(
                        support_cfg.get(
                            "semantic_support_exclusion_height_m", 0.0
                        )
                    ),
                )
            )
            stats["semantic_support_points_ignored"] = support_points_ignored
            stats["semantic_raised_environment_points"] = len(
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
        target_ok = target_counts >= int(support_cfg["minimum_target_points_inside"])
        stats["semantic_target_empty_removed"] = int(np.count_nonzero(~target_ok))
        stats["semantic_environment_removed"] = int(
            np.count_nonzero(
                target_ok
                & (environment_counts > int(support_cfg["maximum_environment_points_inside"]))
            )
        )
        grasps_depth = grasps_depth[semantic_keep]
    stats["after_support_constraints"] = len(grasps_depth)
    return grasps_depth, diagnostic_grasps_depth, stats


def main() -> None:
    args = arguments()
    cfg = yaml.safe_load(args.config.read_text(encoding="utf-8"))
    runtime = None
    if args.wait_for_frame:
        if args.input is None:
            raise ValueError("--wait-for-frame requires --input")
        runtime = _load_runtime(cfg)
        print("GraspNet ready, waiting for confirmed frame", flush=True)
        if sys.stdin.readline() != "FRAME\n":
            raise SystemExit("GraspNet cancelled before confirmation")
    depth, intrinsic, color_from_depth, color_bgr, source = load_source(args, cfg)
    depth_cfg = cfg["depth"]
    cloud = deproject_depth(
        depth,
        intrinsic,
        float(depth_cfg["minimum_m"]),
        float(depth_cfg["maximum_m"]),
        np.asarray(depth_cfg["workspace_min_m"]),
        np.asarray(depth_cfg["workspace_max_m"]),
    )
    target_metadata = None
    annotated = None
    inference_cloud = cloud
    collision_cloud = cloud
    collision_environment = cloud
    support_plane = None
    support_metadata = None
    target_cloud = None
    if args.target_class:
        if color_bgr is None:
            raise RuntimeError("target-class inference requires a color image")
        target_cloud, target_metadata, annotated = target_cloud_from_yolo(
            args,
            cfg,
            color_bgr,
            depth,
            intrinsic,
            color_from_depth,
            depth_cfg,
        )
        support_cfg = cfg.get("support_surface", {})
        support_mode = str(support_cfg.get("mode", "auto"))
        if support_mode not in {"auto", "tabletop", "free_space"}:
            raise ValueError(f"unsupported support_surface.mode: {support_mode}")
        environment_cloud = split_target_environment(
            cloud,
            target_cloud,
            float(support_cfg.get("target_exclusion_distance_m", 0.004)),
        )
        support_metadata = {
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
                    seed=args.seed,
                )
                support_metadata.update(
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
                support_metadata["applied_mode"] = "tabletop"
            except RuntimeError as error:
                support_metadata.update({"found": False, "error": str(error)})
                support_metadata["applied_mode"] = "free_space_fallback"
                if support_mode == "tabletop":
                    raise
        else:
            support_metadata.update(
                {"found": False, "applied_mode": "free_space"}
            )
        target_metadata["support_surface"] = support_metadata
        context_cfg = cfg["targeting"].get("local_context", {})
        if context_cfg.get("enabled", False):
            collision_context, _ = crop_local_context(
                cloud,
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
            inference_cloud = target_cloud
            collision_cloud = cloud
            collision_environment = environment_cloud
    if runtime is None:
        runtime = _load_runtime(cfg)
    post = cfg["postprocess"]
    context_cfg = cfg.get("targeting", {}).get("local_context", {})
    local = target_cloud is not None and context_cfg.get("enabled", False)
    if args.adaptive_context and not local:
        raise ValueError("adaptive context requires a selected target and local context")
    radii = adaptive_radii(target_cloud, context_cfg) if args.adaptive_context else [None]
    accepted, diagnostic, scales = [], [], []
    for radius in radii:
        if local:
            radius = float(context_cfg["radius_m"]) if radius is None else radius
            raw_context, target_center = crop_local_context(cloud, target_cloud, radius)
            points, removed = remove_statistical_outliers(
                raw_context, int(context_cfg["statistical_outlier_neighbors"]),
                float(context_cfg["statistical_outlier_std_ratio"]),
            )
            if not len(points):
                continue
            if not accepted:
                inference_cloud = points
                target_metadata["local_context"] = {
                    "radius_m": radius,
                    "target_center_depth_frame_m": target_center.tolist(),
                    "points_before_outlier_filter": len(raw_context),
                    "outliers_removed": removed,
                    "points_after_outlier_filter": len(points),
                    "target_sample_fraction": float(context_cfg.get("target_sample_fraction", 0.0)),
                }
        else:
            points = inference_cloud
        filtered, diagnostic_points, stats = _infer_scale(
            args, cfg, runtime, points, collision_cloud, cloud, target_cloud, support_plane
        )
        accepted.append(filtered)
        diagnostic.append(diagnostic_points)
        if not args.adaptive_context:
            break
        scales.append(dict(stats, radius_m=radius, inference_points=len(points)))
        if sum(map(len, accepted)) >= int(context_cfg["adaptive"]["minimum_candidates"]):
            break
    if not accepted:
        raise ValueError("no usable local point cloud")
    grasps_depth = np.concatenate(accepted)
    diagnostic_grasps_depth = np.concatenate(diagnostic)
    if args.adaptive_context:
        grasps_depth = grasps_depth[np.argsort(-grasps_depth[:, 0], kind="stable")]
        stats = {
            "scales": scales, "nms_stage": "validated_path",
            "after_support_constraints": len(grasps_depth),
            **{k: sum(item[k] for item in scales) for k in
               ("decoded", "collision_removed", "score_removed", "width_removed")},
        }
    before_top_k = len(grasps_depth)
    grasps_depth = grasps_depth[: int(post["top_k"])]
    stats["top_k_truncated"] = before_top_k - len(grasps_depth)
    grasps_color = transform_grasp_array(grasps_depth, color_from_depth)

    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    output = args.output or resolve(cfg["output"]["directory"]) / f"graspnet_{stamp}.json"
    output.parent.mkdir(parents=True, exist_ok=True)
    document = {
        "schema_version": 1,
        "model": "official_graspnet_baseline_realsense_checkpoint",
        "checkpoint_epoch": runtime.epoch,
        "source": source,
        "depth_points": len(cloud),
        "inference_points": len(inference_cloud),
        "collision_points": len(collision_cloud),
        "target": target_metadata,
        "statistics": stats,
        "frames": {
            "depth_optical_frame": serializable_grasps(grasps_depth),
            "color_optical_frame": serializable_grasps(grasps_color),
            "diagnostic_post_nms_depth_optical_frame": serializable_grasps(
                diagnostic_grasps_depth
            ),
        },
        "safety": "candidate generation only; no robot command was issued",
    }
    output.write_text(json.dumps(document, indent=2), encoding="utf-8")
    candidate_preview = None
    if annotated is not None:
        cv2.imwrite(str(output.with_suffix(".target.png")), annotated)
        candidate_preview = draw_grasp_candidates(
            annotated,
            target_metadata,
            grasps_color,
            selected_camera_paths(cfg)[2],
        )
        cv2.imwrite(str(output.with_suffix(".preview.png")), candidate_preview)
    if cfg["output"].get("save_capture", True):
        np.savez_compressed(
            output.with_suffix(".npz"),
            depth_mm=depth,
            color_bgr=color_bgr if color_bgr is not None else np.empty((0, 0, 3), dtype=np.uint8),
            intrinsic=intrinsic,
            color_from_depth=color_from_depth,
            scene_cloud=cloud,
            target_cloud=(
                target_cloud
                if target_cloud is not None
                else np.empty((0, 3), dtype=np.float32)
            ),
            inference_cloud=inference_cloud,
            collision_cloud=collision_cloud,
            diagnostic_grasps_depth=diagnostic_grasps_depth,
            grasps_depth=grasps_depth,
            grasps_color=grasps_color,
        )
    print(
        f"source={source} scene_points={len(cloud)} "
        f"inference_points={len(inference_cloud)} candidates={len(grasps_depth)}"
    )
    print(f"saved: {output}")
    if args.preview:
        if color_bgr is None:
            raise RuntimeError("--preview requires a color image")
        _, _, color_intrinsics_path = selected_camera_paths(cfg)
        color_k, color_d, _ = load_color_intrinsics(color_intrinsics_path)
        print(
            "Open3D GraspNet RGB-D preview opened; orange box=target; "
            "press Enter to accept or Q/Esc to cancel"
        )
        if not show_preview(
            collision_environment,
            target_cloud,
            grasps_depth,
            diagnostic_grasps_depth,
            runtime.grasp_group_type,
            color_bgr,
            color_k,
            color_d,
            color_from_depth,
        ):
            if len(grasps_depth):
                raise RuntimeError("GraspNet candidate review cancelled")
            raise RuntimeError(
                "no safe GraspNet candidate survived; orange candidates were "
                "shown for diagnosis only"
            )


if __name__ == "__main__":
    main()


"""Box localization and release pose planning in the captured scene."""
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
GRASP = ROOT / "WIT_vision/graspnet"


def _destination_frame(source, output):
    """Publish the destination mask as an ordinary cached YOLO target."""

    import numpy as np

    with np.load(source) as saved:
        required = {
            "destination_mask",
            "destination_class",
            "destination_score",
            "destination_bbox_xyxy",
        }
        missing = sorted(required - set(saved.files))
        if missing:
            raise RuntimeError(
                "确认帧没有有效盒子检测：" + ", ".join(missing)
            )
        values = {name: saved[name] for name in saved.files}
    for suffix in ("mask", "class", "score", "bbox_xyxy"):
        values[f"selected_target_{suffix}"] = values[f"destination_{suffix}"]
    np.savez_compressed(output, **values)


def _matrix(value, label):
    import numpy as np

    result = np.asarray(value, dtype=np.float64)
    if result.shape != (4, 4) or not np.all(np.isfinite(result)):
        raise ValueError(f"{label} 必须是有限的 4x4 变换矩阵")
    return result


def _box_release_rotation(lift_rotation, box_normal):
    """Point the TCP approach axis into the box while preserving planar yaw.

    ``tcp_link`` uses local +X as the gripper approach direction.  A banana
    grasp can legitimately inherit a tilted local support normal, but carrying
    that tilt to a distant box unnecessarily consumes J3/J4 travel and can
    make an otherwise reachable box centre fail IK.  At placement, align +X
    with the inward box normal and retain the projection of the held object's
    local +Z axis, so the banana keeps its reviewed in-plane orientation.
    """

    import numpy as np

    rotation = np.asarray(lift_rotation, dtype=np.float64)
    normal = np.asarray(box_normal, dtype=np.float64)
    if rotation.shape != (3, 3) or normal.shape != (3,):
        raise ValueError("放置姿态或盒口法向维度不正确")
    norm = float(np.linalg.norm(normal))
    if not np.isfinite(norm) or norm < 1e-9:
        raise ValueError("盒口法向无效")
    normal /= norm
    approach = -normal
    planar_long = rotation[:, 2] - approach * float(rotation[:, 2] @ approach)
    planar_norm = float(np.linalg.norm(planar_long))
    if planar_norm < 1e-6:
        # Degenerate only when the saved long axis is parallel to approach;
        # select the least-parallel base axis deterministically.
        candidates = np.eye(3)
        reference = min(candidates, key=lambda axis: abs(float(axis @ approach)))
        planar_long = reference - approach * float(reference @ approach)
        planar_norm = float(np.linalg.norm(planar_long))
    planar_long /= planar_norm
    closing = np.cross(planar_long, approach)
    closing /= np.linalg.norm(closing)
    planar_long = np.cross(approach, closing)
    result = np.column_stack((approach, closing, planar_long))
    if np.linalg.det(result) < 0.999:
        raise RuntimeError("盒口释放姿态不是有效的右手坐标系")
    return result


def _append_box_placement(plan_path, box_result_path, box_frame_path, hand_eye, settings):
    """Add reviewed carry/place/retreat IK waypoints to a banana plan."""

    import numpy as np
    from wit_pinocchio.kinematics import (
        compute_fk,
        get_end_effector_frame_id,
        load_robot_model,
        pad_q_for_model,
        pos_rot_to_se3,
        solve_ik,
    )
    if str(ROOT / "WIT_vision") not in sys.path:
        sys.path.insert(0, str(ROOT / "WIT_vision"))
    from wit_vision.grasping import (
        fingertip_mesh,
        load_stl_vertices,
        orientation_perturbations,
    )

    plan = json.loads(plan_path.read_text(encoding="utf-8"))
    box = json.loads(box_result_path.read_text(encoding="utf-8"))
    selected = box["target"]["selected"]
    placement_cfg = settings["banana_to_box_demo"]
    score = float(selected["score"])
    minimum_score = float(placement_cfg["minimum_destination_score"])
    if selected["class_name"].strip().lower() != str(
        placement_cfg["destination_class"]
    ).strip().lower():
        raise RuntimeError("放置目标不是配置要求的盒子")
    if score < minimum_score:
        raise RuntimeError(
            f"盒子置信度 {score:.3f} 低于门限 {minimum_score:.3f}"
        )

    current = np.asarray(plan["current_arm_joints_rad"], dtype=np.float64)
    model = load_robot_model()
    _, _, base_from_gripper = compute_fk(
        model,
        pad_q_for_model(model, current, controlled_joints=6),
    )
    import yaml

    hand_eye_document = yaml.safe_load(hand_eye.read_text(encoding="utf-8"))
    gripper_from_color = _matrix(
        hand_eye_document["selected"]["gripper_from_camera"],
        "手眼外参 selected.gripper_from_camera",
    )
    base_from_color = base_from_gripper @ gripper_from_color
    with np.load(box_frame_path) as saved:
        color_from_depth = _matrix(saved["color_from_depth"], "color_from_depth")
    base_from_depth = base_from_color @ color_from_depth

    support = box["target"]["support_surface"]
    normal_depth = np.asarray(support["normal_depth_frame"], dtype=np.float64)
    normal_base = base_from_depth[:3, :3] @ normal_depth
    normal_base /= np.linalg.norm(normal_base)
    reviewed_normal = np.asarray(plan["support_normal_base"], dtype=np.float64)
    reviewed_normal /= np.linalg.norm(reviewed_normal)
    normal_sign = 1.0
    if float(normal_base @ reviewed_normal) < 0.0:
        normal_base = -normal_base
        normal_sign = -1.0
    if float(normal_base @ reviewed_normal) < 0.95:
        raise RuntimeError("香蕉与盒子拟合出的支撑面方向不一致")

    with np.load(box_result_path.with_suffix(".npz")) as saved:
        target_cloud_depth = np.asarray(saved["target_cloud"], dtype=np.float64)
    support_offset = float(support["offset"])
    heights = normal_sign * (
        target_cloud_depth @ normal_depth + support_offset
    )
    # An open box mask is dominated by its bottom, so the generic object's
    # median height is only a few millimetres.  The upper wall population is
    # the rim: use a robust high percentile instead of the median or maximum.
    box_height = float(np.quantile(heights, 0.95))
    if not 0.015 <= box_height <= 0.30:
        raise RuntimeError(f"盒沿高度 {box_height:.3f} m 不可信")
    target_cloud_base = (
        target_cloud_depth @ base_from_depth[:3, :3].T
        + base_from_depth[:3, 3]
    )
    bottom_limit = float(np.quantile(heights, 0.50))
    bottom_points = target_cloud_base[heights <= bottom_limit]
    if len(bottom_points) < 512:
        raise RuntimeError("盒底有效深度点不足，无法确定投放中心")
    bottom_center = np.median(bottom_points, axis=0)
    bottom_height = float(np.median(heights[heights <= bottom_limit]))
    rim_center = bottom_center + normal_base * (box_height - bottom_height)
    centered = target_cloud_base - np.median(target_cloud_base, axis=0)
    planar = centered - np.outer(centered @ normal_base, normal_base)
    covariance = planar.T @ planar / max(len(planar), 1)
    eigenvalues, eigenvectors = np.linalg.eigh(covariance)
    axes = eigenvectors[:, np.argsort(eigenvalues)[::-1]].T
    spans = []
    for axis in axes[:2]:
        coordinates = planar @ axis
        spans.append(float(np.quantile(coordinates, 0.95) - np.quantile(coordinates, 0.05)))
    spans.sort()
    if len(spans) != 2 or not np.all(np.isfinite(spans)) or spans[0] <= 0.0:
        raise RuntimeError("盒口平面尺寸无效，无法确定放置中心")
    # Box size is not a placement gate. A small detected box is still a valid
    # destination: use its measured bottom/rim centre and let IK, front-finger
    # rim clearance and the complete path checks decide whether placement is
    # safe. Retain the former 120 mm value only as a visible diagnostic.
    span_warning_threshold = float(
        placement_cfg.get(
            "box_span_warning_m",
            placement_cfg.get("minimum_box_span_m", 0.0),
        )
    )
    span_warning = bool(
        span_warning_threshold > 0.0 and spans[0] < span_warning_threshold
    )

    by_name = {item["name"]: item for item in plan["waypoints"]}
    lift = _matrix(by_name["lift"]["base_from_tcp"], "lift.base_from_tcp")
    lift_joints = np.asarray(by_name["lift"]["arm_joints_rad"], dtype=np.float64)
    approach_clearance = float(placement_cfg["approach_above_rim_m"])
    release_clearance = float(placement_cfg["release_above_rim_m"])
    if not 0.01 <= release_clearance < approach_clearance <= 0.25:
        raise ValueError("盒子放置高度参数不合法")

    release_rotation = _box_release_rotation(lift[:3, :3], normal_base)
    approach_position = rim_center + normal_base * approach_clearance
    release_position = rim_center + normal_base * release_clearance
    # The reviewed lift already clears the tabletop by 60 mm.  Raising again
    # at the banana XY can cross J4's limit in this compact workspace; retain
    # the verified lift pose as the transport start and then move directly to
    # the high box approach pose.
    data = model.createData()
    frame_id = get_end_effector_frame_id(model)

    def solve_waypoint(name, transform, seed):
        result = solve_ik(
            model,
            data,
            frame_id,
            pos_rot_to_se3(transform[:3, 3], transform[:3, :3]),
            seed,
            controlled_joints=6,
            position_only=False,
        )
        if not result.success:
            return None
        _, actual_rotation, actual_transform = compute_fk(
            model,
            pad_q_for_model(model, result.q, controlled_joints=6),
        )
        position_error = float(
            np.linalg.norm(actual_transform[:3, 3] - transform[:3, 3])
        )
        cosine = float(
            np.clip(
                (np.trace(transform[:3, :3].T @ actual_rotation) - 1.0) * 0.5,
                -1.0,
                1.0,
            )
        )
        rotation_error_deg = float(np.degrees(np.arccos(cosine)))
        if position_error > 0.002 or rotation_error_deg > 0.5:
            return None
        return result, {
            "name": name,
            "base_from_tcp": transform.tolist(),
            "arm_joints_rad": result.q.tolist(),
            "ik_success": True,
            "ik_combined_error": float(result.error),
            "fk_position_error_m": position_error,
            "fk_rotation_error_deg": rotation_error_deg,
        }

    mesh_cfg = settings["support_surface"]["tcp_mesh"]
    mesh_translation = np.asarray(
        mesh_cfg.get("mesh_to_tcp_translation_m", [0.0, 0.0, 0.0]),
        dtype=np.float64,
    )
    left_mesh = load_stl_vertices((GRASP / mesh_cfg["left_finger"]).resolve())
    right_mesh = load_stl_vertices((GRASP / mesh_cfg["right_finger"]).resolve())
    front_mesh = fingertip_mesh(
        left_mesh + mesh_translation,
        right_mesh + mesh_translation,
        float(plan["gripper_width_visualization_m"]),
        float(mesh_cfg["support_tip_length_m"]),
    )
    minimum_rim_clearance = float(
        placement_cfg.get("minimum_finger_clearance_above_rim_m", 0.005)
    )
    maximum_tilt = float(placement_cfg.get("placement_maximum_tilt_deg", 45.0))
    tilt_step = float(placement_cfg.get("placement_tilt_step_deg", 5.0))
    if not 0.0 <= minimum_rim_clearance <= release_clearance:
        raise ValueError("盒沿上方的最小指爪间隙参数不合法")

    orientation_candidates = [
        (
            "vertical",
            np.eye(3),
            {"tilt_y_deg": 0.0, "tilt_z_deg": 0.0, "roll_deg": 0.0,
             "tilt_magnitude_deg": 0.0},
        )
    ]
    orientation_candidates.extend(
        (name, delta, metadata)
        for name, delta, metadata in orientation_perturbations(
            maximum_tilt, tilt_step
        )
        if abs(float(metadata["roll_deg"])) < 1e-9
    )

    accepted = []
    selected_tilt = None
    for variant_name, delta, metadata in orientation_candidates:
        tilt = float(metadata["tilt_magnitude_deg"])
        if selected_tilt is not None and tilt > selected_tilt + 1e-9:
            break
        rotation = release_rotation @ delta
        minimum_release_height = float(
            np.min((front_mesh @ rotation.T) @ normal_base) + release_clearance
        )
        if minimum_release_height < minimum_rim_clearance:
            continue
        approach = lift.copy()
        approach[:3, :3] = rotation
        approach[:3, 3] = approach_position
        release = approach.copy()
        release[:3, 3] = release_position
        approach_solution = solve_waypoint(
            "place_approach", approach, lift_joints
        )
        if approach_solution is None:
            continue
        release_solution = solve_waypoint(
            "place_release", release, approach_solution[0].q
        )
        if release_solution is None:
            continue
        retreat_solution = solve_waypoint(
            "place_retreat", approach, release_solution[0].q
        )
        if retreat_solution is None:
            continue
        cost = float(
            np.linalg.norm(approach_solution[0].q - lift_joints)
            + np.linalg.norm(release_solution[0].q - approach_solution[0].q)
            + np.linalg.norm(retreat_solution[0].q - release_solution[0].q)
        )
        selected_tilt = tilt
        accepted.append(
            (
                cost,
                variant_name,
                metadata,
                minimum_release_height,
                approach_solution[1],
                release_solution[1],
                retreat_solution[1],
            )
        )

    if not accepted:
        raise RuntimeError(
            "盒口位置可达，但在允许的放置倾角和指爪盒沿间隙内没有完整姿态"
        )
    placement_choice = min(accepted, key=lambda item: item[0])
    _, placement_variant, placement_adjustment, finger_rim_clearance, *solved = (
        placement_choice
    )
    placement_waypoints = [
        {
            "name": "place_transport",
            "base_from_tcp": lift.tolist(),
            "arm_joints_rad": lift_joints.tolist(),
            "ik_success": True,
            "ik_combined_error": float(by_name["lift"]["ik_combined_error"]),
            "fk_position_error_m": float(by_name["lift"]["fk_position_error_m"]),
            "fk_rotation_error_deg": float(by_name["lift"]["fk_rotation_error_deg"]),
        },
        *solved,
    ]

    plan["waypoints"].extend(placement_waypoints)
    plan["placement"] = {
        "destination_class": selected["class_name"],
        "destination_score": score,
        "box_bottom_center_base_m": bottom_center.tolist(),
        "box_rim_center_base_m": rim_center.tolist(),
        "support_normal_base": normal_base.tolist(),
        "estimated_box_height_m": box_height,
        "estimated_planar_spans_m": spans,
        "box_span_warning": span_warning,
        "box_span_warning_threshold_m": span_warning_threshold,
        "approach_above_rim_m": approach_clearance,
        "release_above_rim_m": release_clearance,
        "orientation_variant": placement_variant,
        "orientation_adjustment": placement_adjustment,
        "minimum_front_finger_height_above_rim_m": finger_rim_clearance,
        "source_result": str(box_result_path),
    }
    plan_path.write_text(
        json.dumps(plan, indent=2, ensure_ascii=False) + "\n",
        encoding="utf-8",
    )
    return plan["placement"]

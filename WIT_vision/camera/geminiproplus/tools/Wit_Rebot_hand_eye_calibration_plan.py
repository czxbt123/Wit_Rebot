#!/usr/bin/env python3
"""Build a diverse, calibration-oriented Eye-in-Hand pose plan."""

from __future__ import annotations

from datetime import datetime, timezone
from pathlib import Path

import cv2
import numpy as np
import yaml

from wit_pinocchio.kinematics import (
    IKSolverParams,
    compute_fk,
    get_arm_joint_count,
    get_end_effector_frame_id,
    load_robot_model,
    pad_q_for_model,
    pos_rot_to_se3,
    solve_ik,
)
from wit_vision.geometry.transforms import make_transform, validate_transform


ROOT = Path(__file__).resolve().parents[1]
READY = ROOT / "records" / "calibration" / "hand_eye_auto" / "ready_pose.yaml"
OUTPUT = ROOT / "records" / "calibration" / "hand_eye_auto" / "plan.yaml"


def _axis_rotation(rx_deg: float, ry_deg: float, rz_deg: float) -> np.ndarray:
    def one(vector: tuple[float, float, float]) -> np.ndarray:
        rotation, _ = cv2.Rodrigues(np.radians(np.asarray(vector, dtype=float)))
        return rotation

    return (
        one((0.0, 0.0, rz_deg))
        @ one((0.0, ry_deg, 0.0))
        @ one((rx_deg, 0.0, 0.0))
    )


def _pose_difference(first: np.ndarray, second: np.ndarray) -> tuple[float, float]:
    translation = float(np.linalg.norm(second[:3, 3] - first[:3, 3]))
    rvec, _ = cv2.Rodrigues(first[:3, :3].T @ second[:3, :3])
    return translation, float(np.degrees(np.linalg.norm(rvec)))


def main() -> int:
    ready = yaml.safe_load(READY.read_text(encoding="utf-8")) or {}
    ready_joints = np.asarray(ready["ready_joints_rad"], dtype=float)
    base_from_board = validate_transform(
        np.asarray(ready["base_from_board_center_seed"], dtype=float)
    )
    gripper_from_camera = validate_transform(
        np.asarray(ready["gripper_from_camera_seed"], dtype=float)
    )
    board_from_camera_ready = np.linalg.inv(
        validate_transform(
            np.asarray(ready["camera_from_board_center"], dtype=float)
        )
    )

    # Each consecutive capture changes either orientation by at least ten
    # degrees or translation by at least 40 mm. Composite tilts excite several
    # arm joints simultaneously instead of sampling one shallow orbit.
    # (name, rx, ry, rz, distance scale, board-frame camera dx, dy).
    # Lateral offsets deliberately move the target across the color image,
    # while the rotations and distance changes make the hand-eye system well
    # conditioned in all six rigid-transform degrees of freedom.
    views = [
        ("ready_center", 0.0, 0.0, 0.0, 1.00, 0.00, 0.00),
        ("image_left_tilt_y_plus", 0.0, 12.0, 0.0, 1.00, 0.05, 0.00),
        ("image_right_tilt_y_minus", 0.0, -12.0, 0.0, 1.00, -0.05, 0.00),
        ("image_top_tilt_x_plus", 12.0, 0.0, 0.0, 1.00, 0.00, 0.04),
        ("image_bottom_tilt_x_minus", -10.0, 0.0, 0.0, 1.00, 0.00, -0.04),
        ("corner_1_diagonal", 10.0, 10.0, 0.0, 1.00, 0.05, 0.04),
        ("corner_2_diagonal", 10.0, -10.0, 0.0, 1.00, -0.05, 0.04),
        ("corner_3_diagonal", -8.0, 10.0, 0.0, 1.00, 0.05, -0.04),
        ("corner_4_diagonal", -8.0, -10.0, 0.0, 1.00, -0.05, -0.04),
        ("roll_plus_18", 0.0, 0.0, 18.0, 1.00, 0.00, 0.00),
        ("roll_minus_18", 0.0, 0.0, -18.0, 1.00, 0.00, 0.00),
        ("standoff_far", 0.0, 0.0, 0.0, 1.15, 0.04, 0.00),
        ("standoff_near", 0.0, 0.0, 0.0, 0.95, -0.02, 0.00),
        ("large_tilt_y_plus_18", 0.0, 18.0, 0.0, 1.00, 0.00, 0.00),
        ("large_tilt_y_minus_18", 0.0, -18.0, 0.0, 1.00, 0.00, 0.00),
        ("large_tilt_x_plus_18", 18.0, 0.0, 0.0, 1.00, 0.00, 0.00),
        ("large_tilt_x_minus_12", -12.0, 0.0, 0.0, 1.00, 0.00, 0.00),
    ]

    model = load_robot_model()
    data = model.createData()
    frame_id = get_end_effector_frame_id(model)
    arm_count = get_arm_joint_count(model, frame_id)
    if arm_count != 6:
        raise RuntimeError("calibration planner requires six arm joints")

    endpoint_results = []
    seed = ready_joints.copy()
    previous_target = None
    previous_capture_q = None
    for name, rx, ry, rz, standoff_scale, offset_x, offset_y in views:
        if name == "ready_center":
            target = validate_transform(
                np.asarray(ready["base_from_gripper"], dtype=float)
            )
            q = ready_joints.copy()
            iterations = 0
            solver_error = 0.0
        else:
            board_from_camera = (
                make_transform(_axis_rotation(rx, ry, rz), np.zeros(3))
                @ board_from_camera_ready
            )
            board_from_camera[:3, 3] *= standoff_scale
            board_from_camera[:3, 3] += np.asarray(
                [offset_x, offset_y, 0.0], dtype=float
            )
            target = (
                base_from_board
                @ board_from_camera
                @ np.linalg.inv(gripper_from_camera)
            )
            result = solve_ik(
                model,
                data,
                frame_id,
                pos_rot_to_se3(target[:3, 3], target[:3, :3]),
                seed,
                IKSolverParams(
                    max_iter=2000, tolerance=1.0e-5, damping=1.0e-5
                ),
                controlled_joints=arm_count,
                position_only=False,
            )
            if not result.success:
                raise RuntimeError(
                    f"{name}: IK failed after {result.iterations} iterations, "
                    f"error={result.error:.6g}"
                )
            q = np.asarray(result.q, dtype=float)
            iterations = int(result.iterations)
            solver_error = float(result.error)

        model_q = pad_q_for_model(model, q, arm_count)
        _, _, actual = compute_fk(model, model_q)
        actual = np.asarray(actual, dtype=float)
        fk_translation, fk_rotation = _pose_difference(actual, target)
        changed_joints = 0
        if previous_capture_q is not None:
            changed_joints = int(
                np.count_nonzero(np.abs(q - previous_capture_q) >= np.radians(1.0))
            )
        separation_m = 0.0
        separation_deg = 0.0
        if previous_target is not None:
            separation_m, separation_deg = _pose_difference(previous_target, target)
            if separation_m < 0.04 and separation_deg < 10.0:
                raise RuntimeError(
                    f"{name}: capture separation is too small: "
                    f"{separation_m * 1000:.1f} mm/{separation_deg:.2f} deg"
                )
            if changed_joints < 3:
                raise RuntimeError(
                    f"{name}: only {changed_joints} joints change by at least 1 degree"
                )
        if fk_translation > 0.0005 or fk_rotation > 0.1:
            raise RuntimeError(
                f"{name}: FK check failed: {fk_translation * 1000:.3f} mm/"
                f"{fk_rotation:.4f} deg"
            )
        endpoint_results.append(
            {
                "name": name,
                "q": q,
                "target": target,
                "view_rpy_deg": [rx, ry, rz],
                "standoff_scale": standoff_scale,
                "board_frame_camera_offset_m": [offset_x, offset_y, 0.0],
                "separation_m": separation_m,
                "separation_deg": separation_deg,
                "changed_joints": changed_joints,
                "ik_iterations": iterations,
                "ik_solver_error": solver_error,
                "fk_translation_error_m": fk_translation,
                "fk_rotation_error_deg": fk_rotation,
            }
        )
        seed = q.copy()
        previous_capture_q = q.copy()
        previous_target = target.copy()

    # The hardware console already executes quintic joint trajectories. Insert
    # non-capture joint waypoints so every submitted segment stays <=0.20 rad.
    poses = []
    previous_q = endpoint_results[0]["q"].copy()
    for endpoint_index, endpoint in enumerate(endpoint_results):
        target_q = endpoint["q"]
        if endpoint_index == 0:
            segment_count = 1
        else:
            segment_count = max(
                1,
                int(np.ceil(np.max(np.abs(target_q - previous_q)) / 0.20)),
            )
        segment_start = previous_q.copy()
        for segment in range(1, segment_count + 1):
            ratio = segment / segment_count
            q = segment_start + ratio * (target_q - segment_start)
            model_q = pad_q_for_model(model, q, arm_count)
            _, _, actual = compute_fk(model, model_q)
            maximum_step = float(np.max(np.abs(q - previous_q)))
            final = segment == segment_count
            poses.append(
                {
                    "name": (
                        endpoint["name"]
                        if final
                        else f"transit_to_{endpoint['name']}_{segment:02d}"
                    ),
                    "capture": final,
                    "joints_rad": q.tolist(),
                    "joints_deg": np.degrees(q).tolist(),
                    "base_from_gripper": np.asarray(actual).tolist(),
                    "maximum_step_from_previous_rad": maximum_step,
                    "capture_separation_m": endpoint["separation_m"] if final else 0.0,
                    "capture_separation_deg": endpoint["separation_deg"] if final else 0.0,
                    "changed_joints_over_1deg": endpoint["changed_joints"] if final else 0,
                    "ik_iterations": endpoint["ik_iterations"] if final else 0,
                    "ik_solver_error": endpoint["ik_solver_error"] if final else 0.0,
                    "fk_translation_error_m": endpoint["fk_translation_error_m"] if final else 0.0,
                    "fk_rotation_error_deg": endpoint["fk_rotation_error_deg"] if final else 0.0,
                }
            )
            previous_q = q.copy()

    output = {
        "schema_version": 2,
        "plan_type": "eye_in_hand_diverse_calibration",
        "created_utc": datetime.now(timezone.utc).isoformat(),
        "mode": "full",
        "capture_requirements": {
            "minimum_translation_m_or": 0.04,
            "minimum_rotation_deg": 10.0,
            "minimum_changed_joints_over_1deg": 3,
            "maximum_submitted_joint_step_rad": 0.20,
        },
        "poses": poses,
    }
    OUTPUT.write_text(yaml.safe_dump(output, sort_keys=False), encoding="utf-8")
    print(f"Saved: {OUTPUT}")
    print(f"Motion poses: {len(poses)}, capture poses: {len(endpoint_results)}")
    for endpoint in endpoint_results:
        print(
            f"{endpoint['name']}: separation="
            f"{endpoint['separation_m'] * 1000:.1f}mm/"
            f"{endpoint['separation_deg']:.2f}deg, "
            f"changed_joints={endpoint['changed_joints']}, "
            f"q_deg={np.array2string(np.degrees(endpoint['q']), precision=2)}"
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

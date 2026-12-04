#!/usr/bin/env python3
"""Generate conservative Eye-in-Hand orbit poses and solve them offline."""

from __future__ import annotations

import argparse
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


def _rotation(axis: str, angle_deg: float) -> np.ndarray:
    vector = np.zeros(3, dtype=float)
    vector[{"x": 0, "y": 1, "z": 2}[axis]] = np.radians(angle_deg)
    rotation, _ = cv2.Rodrigues(vector)
    return rotation


def _pose_error(actual: np.ndarray, target: np.ndarray) -> tuple[float, float]:
    translation = float(np.linalg.norm(actual[:3, 3] - target[:3, 3]))
    rvec, _ = cv2.Rodrigues(actual[:3, :3].T @ target[:3, :3])
    return translation, float(np.linalg.norm(rvec))


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--mode", choices=("test", "full"), default="test")
    parser.add_argument("--maximum-joint-step", type=float, default=0.25)
    args = parser.parse_args()

    ready = yaml.safe_load(READY.read_text(encoding="utf-8")) or {}
    ready_joints = np.asarray(ready["ready_joints_rad"], dtype=float)
    base_from_board = validate_transform(
        np.asarray(ready["base_from_board_center_seed"], dtype=float)
    )
    gripper_from_camera = validate_transform(
        np.asarray(ready["gripper_from_camera_seed"], dtype=float)
    )
    camera_from_board = validate_transform(
        np.asarray(ready["camera_from_board_center"], dtype=float)
    )
    board_from_camera_ready = np.linalg.inv(camera_from_board)

    requested = [("ready", None, 0.0, True)]
    if args.mode == "test":
        requested.append(("orbit_y_plus_3deg", "y", 3.0, True))
    else:
        # Move through four-degree orbit increments. Only the first visit to
        # each +/-8, +/-12 and +/-16 degree pose is a capture point; return
        # visits are transit points that keep every joint-space segment small.
        orbit_sequences = {
            "y": [
                4.0, 8.0, 12.0, 16.0, 12.0, 8.0, 4.0, 0.0,
                -4.0, -8.0, -12.0, -14.0, -16.0, -14.0, -12.0,
                -8.0, -4.0, 0.0,
            ],
            # The -16 degree X orbit drives J3 close to -129 degrees in this
            # setup. Stop at -12 degrees and use -10 as a smaller transit.
            "x": [
                4.0, 8.0, 12.0, 16.0, 12.0, 8.0, 4.0, 0.0,
                -4.0, -8.0, -10.0, -12.0, -10.0, -8.0, -4.0, 0.0,
            ],
        }
        for axis, orbit_sequence in orbit_sequences.items():
            captured_angles: set[float] = set()
            for index, angle_deg in enumerate(orbit_sequence, start=1):
                capture = (
                    abs(angle_deg) in {8.0, 12.0, 16.0}
                    and angle_deg not in captured_angles
                )
                if capture:
                    captured_angles.add(angle_deg)
                requested.append(
                    (
                        f"orbit_{axis}_{angle_deg:+g}deg_step_{index:02d}",
                        axis,
                        angle_deg,
                        capture,
                    )
                )

    model = load_robot_model()
    data = model.createData()
    frame_id = get_end_effector_frame_id(model)
    arm_count = get_arm_joint_count(model, frame_id)
    if arm_count != 6:
        raise RuntimeError("automatic hand-eye planning requires six arm joints")

    poses = []
    seed = ready_joints.copy()
    previous = ready_joints.copy()
    for name, axis, angle_deg, capture in requested:
        if axis is None:
            target = validate_transform(
                np.asarray(ready["base_from_gripper"], dtype=float)
            )
            result_q = ready_joints.copy()
            iterations = 0
            solver_error = 0.0
        else:
            board_from_camera = (
                make_transform(_rotation(axis, angle_deg), np.zeros(3))
                @ board_from_camera_ready
            )
            base_from_camera = base_from_board @ board_from_camera
            target = base_from_camera @ np.linalg.inv(gripper_from_camera)
            result = solve_ik(
                model,
                data,
                frame_id,
                pos_rot_to_se3(target[:3, 3], target[:3, :3]),
                seed,
                IKSolverParams(
                    max_iter=1500, tolerance=1.0e-5, damping=1.0e-5
                ),
                controlled_joints=arm_count,
                position_only=False,
            )
            if not result.success:
                raise RuntimeError(
                    f"{name}: IK failed after {result.iterations} iterations, "
                    f"error={result.error:.6g}"
                )
            result_q = np.asarray(result.q, dtype=float)
            iterations = int(result.iterations)
            solver_error = float(result.error)

        model_q = pad_q_for_model(model, result_q, arm_count)
        _, _, actual = compute_fk(model, model_q)
        actual = np.asarray(actual, dtype=float)
        translation_error, rotation_error = _pose_error(actual, target)
        maximum_step = float(np.max(np.abs(result_q - previous)))
        if maximum_step > args.maximum_joint_step:
            raise RuntimeError(
                f"{name}: joint step {maximum_step:.6f} rad exceeds "
                f"{args.maximum_joint_step:.6f} rad"
            )
        if translation_error > 0.0005 or rotation_error > 0.001:
            raise RuntimeError(
                f"{name}: FK verification failed: {translation_error * 1000:.3f} "
                f"mm, {np.degrees(rotation_error):.4f} deg"
            )
        poses.append(
            {
                "name": name,
                "orbit_axis": axis,
                "orbit_angle_deg": angle_deg,
                "capture": capture,
                "joints_rad": result_q.tolist(),
                "joints_deg": np.degrees(result_q).tolist(),
                "base_from_gripper": target.tolist(),
                "maximum_step_from_previous_rad": maximum_step,
                "ik_iterations": iterations,
                "ik_solver_error": solver_error,
                "fk_translation_error_m": translation_error,
                "fk_rotation_error_rad": rotation_error,
            }
        )
        seed = result_q.copy()
        previous = result_q.copy()

    output = {
        "schema_version": 1,
        "plan_type": "eye_in_hand_orbit",
        "created_utc": datetime.now(timezone.utc).isoformat(),
        "mode": args.mode,
        "planning_note": (
            "Uses the previous hand-eye solution only as a planning seed; "
            "it is not a final calibration result."
        ),
        "poses": poses,
    }
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    OUTPUT.write_text(yaml.safe_dump(output, sort_keys=False), encoding="utf-8")
    print(f"Saved: {OUTPUT}")
    for pose in poses:
        print(
            f"{pose['name']}: max_step={pose['maximum_step_from_previous_rad']:.6f} "
            f"rad, FK={pose['fk_translation_error_m'] * 1000:.4f}mm/"
            f"{np.degrees(pose['fk_rotation_error_rad']):.5f}deg, "
            f"q_deg={np.array2string(np.asarray(pose['joints_deg']), precision=3)}"
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

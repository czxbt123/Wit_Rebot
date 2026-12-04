#!/usr/bin/env python3
"""Record a stable Eye-in-Hand observation pose without commanding the arm."""

from __future__ import annotations

import argparse
from datetime import datetime, timezone
from pathlib import Path
import time

import cv2
import numpy as np
import yaml

from camera import GeminiProPlusCamera
from wit_vision.calibration import detect_charuco, load_board_spec
from wit_vision.calibration.config_io import load_intrinsics
from wit_vision.calibration.robot_pose import WitdRobotPoseSource
from wit_vision.geometry.transforms import make_transform, validate_transform


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "records" / "calibration" / "hand_eye_auto"


def _average_transform(values: list[np.ndarray]) -> np.ndarray:
    if not values:
        raise ValueError("cannot average an empty transform sequence")
    rotations = np.sum([value[:3, :3] for value in values], axis=0)
    u, _, vt = np.linalg.svd(rotations)
    rotation = u @ vt
    if np.linalg.det(rotation) < 0.0:
        u[:, -1] *= -1.0
        rotation = u @ vt
    translation = np.median(
        np.stack([value[:3, 3] for value in values]), axis=0
    )
    return make_transform(rotation, translation)


def _load_gripper_from_camera() -> np.ndarray:
    path = ROOT / "calibration" / "hand_eye.yaml"
    data = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    selected = data.get("selected", {})
    return validate_transform(
        np.asarray(selected["gripper_from_camera"], dtype=np.float64)
    )


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--endpoint", default="127.0.0.1:8765")
    parser.add_argument("--samples", type=int, default=30)
    parser.add_argument("--timeout-seconds", type=float, default=15.0)
    parser.add_argument("--maximum-reprojection-error", type=float, default=0.8)
    parser.add_argument("--maximum-joint-drift", type=float, default=0.002)
    args = parser.parse_args()
    if args.samples < 5:
        parser.error("--samples must be at least 5")

    board = load_board_spec(ROOT / "calibration" / "board.yaml")
    intrinsics = load_intrinsics(ROOT / "calibration" / "intrinsics.yaml")
    source = WitdRobotPoseSource(args.endpoint)
    observations = []
    robot_poses = []
    best_image = None
    best_error = float("inf")
    deadline = time.monotonic() + args.timeout_seconds

    with GeminiProPlusCamera(ROOT / "config" / "camera.yaml") as camera:
        while len(observations) < args.samples and time.monotonic() < deadline:
            bundle = camera.read()
            if bundle is None or bundle.color_bgr is None:
                continue
            observation = detect_charuco(bundle.color_bgr, board, intrinsics)
            if (
                observation is None
                or observation.camera_from_target is None
                or observation.reprojection_error_px is None
                or observation.reprojection_error_px
                > args.maximum_reprojection_error
            ):
                continue
            pose = source.read()
            if pose.runtime_state != "active":
                raise RuntimeError(
                    f"robot runtime must be active, got {pose.runtime_state}"
                )
            observations.append(observation)
            robot_poses.append(pose)
            if observation.reprojection_error_px < best_error:
                best_error = observation.reprojection_error_px
                best_image = bundle.color_bgr.copy()

    if len(observations) < args.samples:
        print(
            f"Rejected: only {len(observations)}/{args.samples} valid board "
            "observations were collected"
        )
        return 2

    joints = np.stack([pose.joints_rad for pose in robot_poses])
    per_joint_drift = np.ptp(joints, axis=0)
    maximum_drift = float(np.max(per_joint_drift))
    if maximum_drift > args.maximum_joint_drift:
        print(
            f"Rejected: joint drift {maximum_drift:.6f} rad exceeds "
            f"{args.maximum_joint_drift:.6f} rad"
        )
        return 3

    base_from_gripper = _average_transform(
        [pose.base_from_gripper for pose in robot_poses]
    )
    camera_from_board = _average_transform(
        [observation.camera_from_target for observation in observations]
    )
    board_from_center = make_transform(
        np.eye(3),
        np.asarray(
            [
                board.squares_x * board.square_length_m * 0.5,
                board.squares_y * board.square_length_m * 0.5,
                0.0,
            ]
        ),
    )
    camera_from_board_center = camera_from_board @ board_from_center
    gripper_from_camera = _load_gripper_from_camera()
    base_from_board_center_seed = (
        base_from_gripper @ gripper_from_camera @ camera_from_board_center
    )

    errors = np.asarray(
        [observation.reprojection_error_px for observation in observations],
        dtype=float,
    )
    OUTPUT.mkdir(parents=True, exist_ok=True)
    if best_image is not None:
        cv2.imwrite(str(OUTPUT / "ready_color.png"), best_image)
    result = {
        "schema_version": 1,
        "record_type": "eye_in_hand_ready_pose",
        "created_utc": datetime.now(timezone.utc).isoformat(),
        "frames": {
            "robot": "base_from_gripper",
            "vision": "camera_from_board_center",
            "planning_seed": "base_from_board_center_seed",
        },
        "ready_joints_rad": np.median(joints, axis=0).tolist(),
        "base_from_gripper": base_from_gripper.tolist(),
        "camera_from_board_center": camera_from_board_center.tolist(),
        "base_from_board_center_seed": base_from_board_center_seed.tolist(),
        "gripper_from_camera_seed": gripper_from_camera.tolist(),
        "quality": {
            "sample_count": len(observations),
            "corner_count_min": int(
                min(observation.corner_count for observation in observations)
            ),
            "reprojection_error_median_px": float(np.median(errors)),
            "reprojection_error_max_px": float(np.max(errors)),
            "maximum_joint_drift_rad": maximum_drift,
            "per_joint_drift_rad": per_joint_drift.tolist(),
            "maximum_reported_speed_rad_s": float(
                max(pose.maximum_speed_rad_s for pose in robot_poses)
            ),
        },
    }
    path = OUTPUT / "ready_pose.yaml"
    path.write_text(yaml.safe_dump(result, sort_keys=False), encoding="utf-8")
    print(f"Saved: {path}")
    print(
        "Board centre in base seed [m]: "
        + np.array2string(base_from_board_center_seed[:3, 3], precision=6)
    )
    print(
        f"Quality: reproj median/max={np.median(errors):.3f}/"
        f"{np.max(errors):.3f}px, drift={maximum_drift:.6f}rad"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

#!/usr/bin/env python3
"""Capture Eye-in-Hand samples without issuing any robot motion command."""

import argparse
from datetime import datetime, timezone
from pathlib import Path
import time

import cv2

from camera import GeminiProPlusCamera
from wit_vision.calibration import (
    detect_charuco,
    draw_charuco_observation,
    load_board_spec,
)
from wit_vision.calibration.config_io import load_intrinsics
from wit_vision.calibration.dataset import append_sample, load_manifest
from wit_vision.calibration.robot_pose import WitdRobotPoseSource, stationary_pair


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "records" / "calibration" / "hand_eye"
MANIFEST = OUTPUT / "dataset.json"


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--endpoint", default="127.0.0.1:8765")
    parser.add_argument("--maximum-speed", type=float, default=0.02)
    parser.add_argument("--maximum-joint-delta", type=float, default=0.003)
    args = parser.parse_args()

    board = load_board_spec(ROOT / "calibration" / "board.yaml")
    if not board.confirmed:
        print("Refusing capture: set board.confirmed: true after physical verification")
        return 2
    intrinsics_path = ROOT / "calibration" / "intrinsics.yaml"
    if not intrinsics_path.exists():
        print("Refusing capture: complete color intrinsic calibration first")
        return 2
    intrinsics = load_intrinsics(intrinsics_path)
    source = WitdRobotPoseSource(args.endpoint)
    existing = len(load_manifest(MANIFEST, "eye_in_hand")["samples"]) if MANIFEST.exists() else 0
    print(f"Existing samples: {existing}. Keep board fixed. C=capture, Q/Esc=quit")

    images = OUTPUT / "images"
    with GeminiProPlusCamera(ROOT / "config" / "camera.yaml") as camera:
        while True:
            bundle = camera.read()
            if bundle is None or bundle.color_bgr is None:
                continue
            observation = detect_charuco(bundle.color_bgr, board, intrinsics)
            preview = draw_charuco_observation(bundle.color_bgr, observation)
            cv2.putText(preview, "C: capture stationary pose  Q: quit", (20, 70), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 0), 2)
            cv2.imshow("Eye-in-Hand capture", preview)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                break
            if key != ord("c"):
                continue
            if observation is None or observation.camera_from_target is None:
                print("Rejected: no valid ChArUco pose")
                continue
            if observation.reprojection_error_px is None or observation.reprojection_error_px > 1.0:
                print("Rejected: ChArUco reprojection error exceeds 1.0 px")
                continue
            try:
                first = source.read()
                time.sleep(0.15)
                second = source.read()
                stationary_pair(
                    first,
                    second,
                    maximum_speed_rad_s=args.maximum_speed,
                    maximum_joint_delta_rad=args.maximum_joint_delta,
                )
            except RuntimeError as error:
                print(f"Rejected: {error}")
                continue

            stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S.%fZ")
            images.mkdir(parents=True, exist_ok=True)
            relative_color = Path("images") / f"{stamp}_color.png"
            cv2.imwrite(str(OUTPUT / relative_color), bundle.color_bgr)
            relative_depth = None
            if bundle.depth_mm is not None:
                relative_depth = Path("images") / f"{stamp}_depth.npy"
                import numpy as np

                np.save(OUTPUT / relative_depth, bundle.depth_mm)
            manifest = append_sample(
                MANIFEST,
                "eye_in_hand",
                {
                    "sample_id": stamp,
                    "color_image": str(relative_color),
                    "depth_image": None if relative_depth is None else str(relative_depth),
                    "base_from_gripper": second.base_from_gripper.tolist(),
                    "camera_from_target": observation.camera_from_target.tolist(),
                    "joints_rad": second.joints_rad.tolist(),
                    "maximum_speed_rad_s": second.maximum_speed_rad_s,
                    "corner_count": observation.corner_count,
                    "reprojection_error_px": observation.reprojection_error_px,
                    "color_timestamp_ms": bundle.color_timestamp_ms,
                    "depth_timestamp_ms": bundle.depth_timestamp_ms,
                },
                metadata={
                    "mode": "eye_in_hand",
                    "frames": {
                        "robot": "base_from_gripper",
                        "vision": "camera_from_target",
                        "result": "gripper_from_camera",
                    },
                    "board": board.to_dict(),
                    "intrinsics_file": str(intrinsics_path.relative_to(ROOT)),
                },
            )
            print(
                f"Captured sample {len(manifest['samples'])}: "
                f"{observation.corner_count} corners, "
                f"reproj={observation.reprojection_error_px:.3f}px"
            )
    cv2.destroyAllWindows()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

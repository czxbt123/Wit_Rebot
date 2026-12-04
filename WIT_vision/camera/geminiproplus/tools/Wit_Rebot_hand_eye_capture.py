#!/usr/bin/env python3
"""Capture Eye-in-Hand samples without issuing any robot motion command."""

import argparse
from datetime import datetime, timezone
from pathlib import Path
import time

import cv2
import numpy as np

from camera import GeminiProPlusCamera
from wit_vision.calibration import (
    HandEyeAutoCaptureGate,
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


def _save_sample(
    bundle,
    observation,
    robot_pose,
    board,
    intrinsics_path: Path,
    output: Path,
    manifest_path: Path,
) -> dict:
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S.%fZ")
    images = output / "images"
    images.mkdir(parents=True, exist_ok=True)
    relative_color = Path("images") / f"{stamp}_color.png"
    cv2.imwrite(str(output / relative_color), bundle.color_bgr)
    relative_depth = None
    if bundle.depth_mm is not None:
        relative_depth = Path("images") / f"{stamp}_depth.npy"
        np.save(output / relative_depth, bundle.depth_mm)
    height, width = bundle.color_bgr.shape[:2]
    return append_sample(
        manifest_path,
        "eye_in_hand",
        {
            "sample_id": stamp,
            "color_image": str(relative_color),
            "depth_image": None if relative_depth is None else str(relative_depth),
            "base_from_gripper": robot_pose.base_from_gripper.tolist(),
            "camera_from_target": observation.camera_from_target.tolist(),
            "joints_rad": robot_pose.joints_rad.tolist(),
            "maximum_speed_rad_s": robot_pose.maximum_speed_rad_s,
            "corner_count": observation.corner_count,
            "reprojection_error_px": observation.reprojection_error_px,
            "color_timestamp_ms": bundle.color_timestamp_ms,
            "depth_timestamp_ms": bundle.depth_timestamp_ms,
        },
        metadata={
            "mode": "eye_in_hand",
            "image_size": [width, height],
            "frames": {
                "robot": "base_from_gripper",
                "vision": "camera_from_target",
                "result": "gripper_from_camera",
            },
            "board": board.to_dict(),
            "intrinsics_file": str(intrinsics_path.relative_to(ROOT)),
        },
    )


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--endpoint", default="127.0.0.1:8765")
    parser.add_argument(
        "--output",
        type=Path,
        default=OUTPUT,
        help="dataset directory; defaults to records/calibration/hand_eye",
    )
    parser.add_argument("--maximum-speed", type=float, default=0.02)
    parser.add_argument("--maximum-joint-delta", type=float, default=0.003)
    parser.add_argument("--maximum-settle-drift", type=float, default=0.002)
    parser.add_argument(
        "--auto",
        action="store_true",
        help="capture once after each meaningful move and stationary dwell",
    )
    parser.add_argument(
        "--single-shot",
        action="store_true",
        help=(
            "append exactly one automatic sample at the current stable pose; "
            "intended for an externally coordinated motion plan"
        ),
    )
    parser.add_argument("--target-count", type=int, default=25)
    parser.add_argument("--settle-seconds", type=float, default=3.0)
    parser.add_argument("--verification-interval", type=float, default=0.5)
    parser.add_argument("--minimum-corners", type=int, default=30)
    parser.add_argument("--maximum-reprojection-error", type=float, default=0.8)
    parser.add_argument("--minimum-translation-change", type=float, default=0.03)
    parser.add_argument("--minimum-rotation-change-deg", type=float, default=10.0)
    args = parser.parse_args()
    if args.single_shot and not args.auto:
        parser.error("--single-shot requires --auto")
    if not args.single_shot and args.target_count < 8:
        parser.error("--target-count must be at least 8")

    output = args.output.expanduser().resolve()
    manifest_path = output / "dataset.json"
    board = load_board_spec(ROOT / "calibration" / "board.yaml")
    if not board.confirmed:
        print("Refusing capture: set board.confirmed: true after physical verification")
        return 2
    intrinsics_path = ROOT / "calibration" / "intrinsics.yaml"
    if not intrinsics_path.exists():
        print("Refusing capture: complete color intrinsic calibration first")
        return 2
    intrinsics = load_intrinsics(intrinsics_path)
    try:
        source = WitdRobotPoseSource(args.endpoint)
    except (ConnectionError, OSError, RuntimeError) as error:
        print(f"Cannot connect to gravity read-only RPC at {args.endpoint}: {error}")
        return 3
    manifest = (
        load_manifest(manifest_path, "eye_in_hand")
        if manifest_path.exists()
        else None
    )
    existing = 0 if manifest is None else len(manifest["samples"])
    if args.single_shot:
        args.target_count = existing + 1
    mode = "AUTO" if args.auto else "MANUAL"
    print(f"Mode: {mode}. Existing samples: {existing}. Keep board rigidly fixed.")
    if args.auto:
        print(
            "Move the arm, then release it and wait. One sample is captured "
            f"after settling; collection stops at {args.target_count}."
        )
        if existing >= args.target_count:
            print("Target count is already satisfied")
            return 0
    else:
        print("C=capture, Q/Esc=quit")

    gate = HandEyeAutoCaptureGate(
        settle_seconds=args.settle_seconds,
        maximum_speed_rad_s=args.maximum_speed,
        maximum_joint_delta_rad=args.maximum_joint_delta,
        maximum_settle_drift_rad=args.maximum_settle_drift,
        minimum_translation_change_m=args.minimum_translation_change,
        minimum_rotation_change_deg=args.minimum_rotation_change_deg,
    )
    if manifest is not None and manifest["samples"]:
        gate.seed_last_captured(
            np.asarray(manifest["samples"][-1]["base_from_gripper"], dtype=float)
        )

    last_status_log_s = 0.0
    with GeminiProPlusCamera(ROOT / "config" / "camera.yaml") as camera:
        while True:
            bundle = camera.read()
            if bundle is None or bundle.color_bgr is None:
                continue
            observation = detect_charuco(bundle.color_bgr, board, intrinsics)
            preview = draw_charuco_observation(bundle.color_bgr, observation)
            robot_pose = None
            decision = None
            rpc_error = None
            if args.auto:
                try:
                    robot_pose = source.read()
                    decision = gate.update(robot_pose, time.monotonic())
                except (ConnectionError, OSError, RuntimeError, ValueError) as error:
                    rpc_error = str(error)

            if rpc_error is not None:
                status = f"AUTO {existing}/{args.target_count}: RPC {rpc_error}"
            elif args.auto and decision is not None:
                status = f"AUTO {existing}/{args.target_count}: {decision.reason}"
                if decision.ready:
                    if observation is None or observation.camera_from_target is None:
                        status = f"AUTO {existing}/{args.target_count}: show board clearly"
                    elif observation.corner_count < args.minimum_corners:
                        status = (
                            f"AUTO {existing}/{args.target_count}: corners "
                            f"{observation.corner_count}/{args.minimum_corners}"
                        )
                    elif (
                        observation.reprojection_error_px is None
                        or observation.reprojection_error_px
                        > args.maximum_reprojection_error
                    ):
                        status = (
                            f"AUTO {existing}/{args.target_count}: reprojection "
                            f"{observation.reprojection_error_px}"
                        )
            else:
                status = f"MANUAL {existing}: C=capture  Q=quit"
            now_s = time.monotonic()
            if args.auto and now_s - last_status_log_s >= 1.0:
                print(status, flush=True)
                last_status_log_s = now_s
            cv2.putText(
                preview,
                status,
                (20, 70),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.58,
                (255, 255, 0),
                2,
            )
            cv2.imshow("Eye-in-Hand capture", preview)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                break
            automatic_capture = bool(
                args.auto
                and rpc_error is None
                and decision is not None
                and decision.ready
                and robot_pose is not None
                and observation is not None
                and observation.camera_from_target is not None
                and observation.corner_count >= args.minimum_corners
                and observation.reprojection_error_px is not None
                and observation.reprojection_error_px
                <= args.maximum_reprojection_error
            )
            if not automatic_capture and key != ord("c"):
                continue
            if observation is None or observation.camera_from_target is None:
                print("Rejected: no valid ChArUco pose")
                continue
            if (
                observation.reprojection_error_px is None
                or observation.reprojection_error_px
                > args.maximum_reprojection_error
            ):
                print(
                    "Rejected: ChArUco reprojection error exceeds "
                    f"{args.maximum_reprojection_error:.3f} px"
                )
                continue
            try:
                first = robot_pose if automatic_capture else source.read()
                time.sleep(args.verification_interval)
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

            manifest = _save_sample(
                bundle,
                observation,
                second,
                board,
                intrinsics_path,
                output,
                manifest_path,
            )
            existing = len(manifest["samples"])
            if args.auto:
                gate.mark_captured(second)
            print(
                f"Captured sample {existing}: "
                f"{observation.corner_count} corners, "
                f"reproj={observation.reprojection_error_px:.3f}px"
            )
            if args.auto and existing >= args.target_count:
                print(f"Automatic hand-eye capture complete: {existing} samples")
                break
    cv2.destroyAllWindows()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

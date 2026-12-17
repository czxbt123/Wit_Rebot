#!/usr/bin/env python3
"""Capture Eye-in-Hand samples without issuing any robot motion command."""

import argparse
from datetime import datetime, timezone
import os
from pathlib import Path
import time

import cv2
import numpy as np
from wit_vision.camera import open_camera
from wit_vision.calibration import (
    HandEyeAutoCaptureGate,
    detect_charuco,
    draw_charuco_observation,
    load_board_spec,
)
from wit_vision.calibration.config_io import load_intrinsics
from wit_vision.calibration.dataset import append_sample, load_manifest
from wit_vision.calibration.robot_pose import WitdRobotPoseSource, stationary_pair


ROOT = Path(os.environ.get("WIT_CAMERA_ROOT", Path(__file__).resolve().parents[1]))
OUTPUT = ROOT / "records" / "calibration" / "hand_eye"
MANIFEST = OUTPUT / "dataset.json"


def _requested_sample_count(trigger_path: Path | None, existing: int) -> int:
    if trigger_path is None:
        return existing + 1
    try:
        return int(trigger_path.read_text(encoding="utf-8").strip())
    except (FileNotFoundError, OSError, ValueError):
        return existing


def _signal_camera_ready(path: Path) -> None:
    """Atomically tell the motion coordinator that the first frame is visible."""
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(path.name + ".tmp")
    temporary.write_text("ready\n", encoding="utf-8")
    temporary.replace(path)


def _central_gray_mean(image: np.ndarray) -> float:
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    height, width = gray.shape
    roi = gray[height // 4 : 3 * height // 4, width // 4 : 3 * width // 4]
    return float(np.mean(roi))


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
    parser.add_argument(
        "--external-trigger-file",
        type=Path,
        help=(
            "keep one camera window open and capture only when this file "
            "contains a requested sample count greater than the current count"
        ),
    )
    parser.add_argument(
        "--ready-file",
        type=Path,
        help=(
            "write this file after the camera has delivered its first color "
            "frame and the ChArUco window has been created"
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
    if args.external_trigger_file is not None and not args.auto:
        parser.error("--external-trigger-file requires --auto")
    if args.external_trigger_file is not None and args.single_shot:
        parser.error("--external-trigger-file cannot be combined with --single-shot")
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
    trigger_path = (
        args.external_trigger_file.expanduser().resolve()
        if args.external_trigger_file is not None
        else None
    )
    ready_path = (
        args.ready_file.expanduser().resolve()
        if args.ready_file is not None
        else None
    )
    ready_signaled = False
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
    with open_camera(ROOT / "config" / "camera.yaml") as camera:
        tuning = camera.settings.get("brightness_tuning") or {}
        tuning_enabled = bool(tuning.get("enabled", False) and args.auto)
        target_gray = float(tuning.get("target_gray_mean", 105.0))
        brightness_tolerance = float(tuning.get("tolerance", 4.0))
        gain_min = int(tuning.get("gain_min", 0))
        gain_max = int(tuning.get("gain_max", 70))
        adjustment_interval = max(
            1, int(tuning.get("adjustment_interval_frames", 8))
        )
        maximum_gain_step = max(1, int(tuning.get("maximum_gain_step", 5)))
        required_stable_frames = max(1, int(tuning.get("stable_frames", 12)))
        device = None
        OBPropertyID = None
        if tuning_enabled:
            # The legacy Gemini tuning path uses Orbbec-specific properties.
            # D405 keeps fixed controls in camera.yaml and never enters here.
            from pyorbbecsdk import OBPropertyID as OrbbecPropertyID

            OBPropertyID = OrbbecPropertyID
            device = camera.pipeline.get_device()
        gain = int(
            (camera.settings.get("color_controls") or {}).get("gain", 0)
        )
        brightness_mean = float("nan")
        brightness_stable_frames = 0
        brightness_frame_index = 0
        brightness_ready = not tuning_enabled
        white_balance_locked = False
        while True:
            bundle = camera.read()
            if bundle is None or bundle.color_bgr is None:
                continue
            requested = _requested_sample_count(trigger_path, existing)
            trigger_armed = requested > existing
            if tuning_enabled and existing == 0:
                brightness_frame_index += 1
                brightness_mean = _central_gray_mean(bundle.color_bgr)
                error = target_gray - brightness_mean
                at_useful_limit = (
                    (gain <= gain_min and error < 0.0)
                    or (gain >= gain_max and error > 0.0)
                )
                within_target = abs(error) <= brightness_tolerance
                if within_target or at_useful_limit:
                    brightness_stable_frames += 1
                else:
                    brightness_stable_frames = 0
                if (
                    not within_target
                    and not at_useful_limit
                    and brightness_frame_index % adjustment_interval == 0
                ):
                    step = int(
                        np.clip(
                            round(error),
                            -maximum_gain_step,
                            maximum_gain_step,
                        )
                    )
                    next_gain = int(np.clip(gain + step, gain_min, gain_max))
                    if next_gain != gain:
                        assert device is not None and OBPropertyID is not None
                        device.set_int_property(
                            OBPropertyID.OB_PROP_COLOR_GAIN_INT, next_gain
                        )
                        gain = next_gain
                    brightness_stable_frames = 0
                brightness_ready = (
                    brightness_stable_frames >= required_stable_frames
                )
                if (
                    trigger_armed
                    and brightness_ready
                    and bool(tuning.get("lock_white_balance", True))
                    and not white_balance_locked
                ):
                    assert device is not None and OBPropertyID is not None
                    white_balance = device.get_int_property(
                        OBPropertyID.OB_PROP_COLOR_WHITE_BALANCE_INT
                    )
                    device.set_bool_property(
                        OBPropertyID.OB_PROP_COLOR_AUTO_WHITE_BALANCE_BOOL,
                        False,
                    )
                    device.set_int_property(
                        OBPropertyID.OB_PROP_COLOR_WHITE_BALANCE_INT,
                        white_balance,
                    )
                    white_balance_locked = True
                    print(
                        "Locked camera controls before sample 1: "
                        f"gain={gain}, gray={brightness_mean:.1f}, "
                        f"white_balance={white_balance}",
                        flush=True,
                    )
            else:
                brightness_ready = True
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
                if trigger_path is not None and not trigger_armed:
                    status = (
                        f"AUTO {existing}/{args.target_count}: camera ready, "
                        "waiting for robot pose"
                    )
                else:
                    status = f"AUTO {existing}/{args.target_count}: {decision.reason}"
                if trigger_armed and decision.ready:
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
                if tuning_enabled and existing == 0 and not brightness_ready:
                    status = (
                        f"AUTO 0/{args.target_count}: tuning brightness "
                        f"{brightness_mean:.1f}/{target_gray:.1f}, gain={gain}"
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
            if ready_path is not None and not ready_signaled:
                _signal_camera_ready(ready_path)
                ready_signaled = True
                print("Camera ready: first ChArUco preview frame is visible", flush=True)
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
                and brightness_ready
            )
            if automatic_capture and trigger_path is not None:
                automatic_capture = requested > existing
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

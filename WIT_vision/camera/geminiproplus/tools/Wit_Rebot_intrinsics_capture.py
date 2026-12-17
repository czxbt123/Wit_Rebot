#!/usr/bin/env python3
"""Interactively capture diverse ChArUco views for color intrinsics."""

import argparse
from datetime import datetime, timezone
import os
from pathlib import Path
import time

import cv2
import numpy as np

from wit_vision.camera import open_camera
from wit_vision.calibration import (
    AutoCaptureGate,
    CharucoObservation,
    detect_charuco,
    draw_charuco_observation,
    load_board_spec,
)
from wit_vision.calibration.dataset import append_sample, load_manifest


ROOT = Path(os.environ.get("WIT_CAMERA_ROOT", Path(__file__).resolve().parents[1]))
OUTPUT = ROOT / "records" / "calibration" / "intrinsics"
MANIFEST = OUTPUT / "dataset.json"


def _observation_from_sample(sample: dict) -> CharucoObservation:
    return CharucoObservation(
        corners=np.asarray(sample["corners"], dtype=np.float32),
        ids=np.asarray(sample["ids"], dtype=np.int32),
        marker_count=0,
    )


def _save_sample(
    image_bgr: np.ndarray,
    observation: CharucoObservation,
    board,
) -> dict:
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S.%fZ")
    relative_image = Path("images") / f"{stamp}.png"
    (OUTPUT / "images").mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(OUTPUT / relative_image), image_bgr)
    height, width = image_bgr.shape[:2]
    return append_sample(
        MANIFEST,
        "color_intrinsics",
        {
            "sample_id": stamp,
            "image": str(relative_image),
            "corners": observation.corners.tolist(),
            "ids": observation.ids.tolist(),
            "corner_count": observation.corner_count,
        },
        metadata={
            "image_size": [width, height],
            "board": board.to_dict(),
        },
    )


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--allow-unconfirmed-board", action="store_true")
    parser.add_argument(
        "--auto", action="store_true", help="capture sharp, stationary, diverse views"
    )
    parser.add_argument("--target-count", type=int, default=30)
    parser.add_argument("--min-corners", type=int, default=30)
    parser.add_argument("--min-sharpness", type=float, default=80.0)
    parser.add_argument("--stable-frames", type=int, default=6)
    parser.add_argument("--max-frame-motion", type=float, default=0.003)
    parser.add_argument("--min-view-change", type=float, default=0.025)
    parser.add_argument("--min-interval", type=float, default=1.0)
    args = parser.parse_args()
    if args.target_count < 10:
        parser.error("--target-count must be at least 10")
    board = load_board_spec(ROOT / "calibration" / "board.yaml")
    if not board.confirmed and not args.allow_unconfirmed_board:
        print("Refusing capture: confirm dictionary/layout and set board.confirmed: true")
        return 2

    manifest = load_manifest(MANIFEST, "color_intrinsics") if MANIFEST.exists() else None
    existing = 0 if manifest is None else len(manifest["samples"])
    mode = "AUTO" if args.auto else "MANUAL"
    print(f"Mode: {mode}. Existing samples: {existing}.")
    if args.auto:
        print(
            "Move the board to a new view, then hold it still. "
            f"Automatic capture stops at {args.target_count} samples. Q/Esc=quit"
        )
        if existing >= args.target_count:
            print("Target count is already satisfied")
            return 0
    else:
        print("C=capture, Q/Esc=quit")

    gate = None
    with open_camera(ROOT / "config" / "camera.yaml") as camera:
        while True:
            bundle = camera.read()
            if bundle is None or bundle.color_bgr is None:
                continue
            height, width = bundle.color_bgr.shape[:2]
            if manifest is not None:
                recorded_size = tuple(int(value) for value in manifest["metadata"]["image_size"])
                if recorded_size != (width, height):
                    print(
                        "Refusing to mix image resolutions: dataset is "
                        f"{recorded_size[0]}x{recorded_size[1]}, camera is {width}x{height}"
                    )
                    return 3
            if gate is None:
                gate = AutoCaptureGate(
                    image_size=(width, height),
                    minimum_corners=max(board.minimum_corners, args.min_corners),
                    minimum_sharpness=args.min_sharpness,
                    stable_frames=args.stable_frames,
                    maximum_frame_motion=args.max_frame_motion,
                    minimum_view_change=args.min_view_change,
                    minimum_interval_s=args.min_interval,
                )
                if manifest is not None and manifest["samples"]:
                    gate.seed_last_captured(
                        _observation_from_sample(manifest["samples"][-1])
                    )
            observation = detect_charuco(bundle.color_bgr, board)
            preview = draw_charuco_observation(bundle.color_bgr, observation)
            decision = None
            if args.auto:
                decision = gate.evaluate(
                    bundle.color_bgr, observation, time.monotonic()
                )
                status = (
                    f"AUTO {existing}/{args.target_count}: {decision.reason} "
                    f"sharp={decision.sharpness:.0f}"
                )
            else:
                status = f"MANUAL {existing}: C=capture  Q=quit"
            cv2.putText(
                preview,
                status,
                (20, 70),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.65,
                (255, 255, 0),
                2,
            )
            cv2.imshow("Color intrinsics capture", preview)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                break
            automatic_capture = bool(
                args.auto and decision is not None and decision.should_capture
            )
            if not automatic_capture and key != ord("c"):
                continue
            if observation is None:
                print("Rejected: insufficient ChArUco corners")
                continue
            manifest = _save_sample(bundle.color_bgr, observation, board)
            existing = len(manifest["samples"])
            if args.auto:
                gate.mark_captured(observation, time.monotonic())
            print(
                f"Captured sample {existing}: {observation.corner_count} corners"
                + (
                    f", sharpness={decision.sharpness:.1f}"
                    if automatic_capture and decision is not None
                    else ""
                )
            )
            if args.auto and existing >= args.target_count:
                print(f"Automatic capture complete: {existing} samples")
                break
    cv2.destroyAllWindows()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

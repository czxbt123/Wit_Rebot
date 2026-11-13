#!/usr/bin/env python3
"""Interactively capture diverse ChArUco views for color intrinsics."""

import argparse
from datetime import datetime, timezone
from pathlib import Path

import cv2

from camera import GeminiProPlusCamera
from wit_vision.calibration import (
    detect_charuco,
    draw_charuco_observation,
    load_board_spec,
)
from wit_vision.calibration.dataset import append_sample, load_manifest


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "records" / "calibration" / "intrinsics"
MANIFEST = OUTPUT / "dataset.json"


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--allow-unconfirmed-board", action="store_true")
    args = parser.parse_args()
    board = load_board_spec(ROOT / "calibration" / "board.yaml")
    if not board.confirmed and not args.allow_unconfirmed_board:
        print("Refusing capture: confirm dictionary/layout and set board.confirmed: true")
        return 2

    existing = len(load_manifest(MANIFEST, "color_intrinsics")["samples"]) if MANIFEST.exists() else 0
    print(f"Existing samples: {existing}. C=capture, Q/Esc=quit")
    images = OUTPUT / "images"
    with GeminiProPlusCamera(ROOT / "config" / "camera.yaml") as camera:
        while True:
            bundle = camera.read()
            if bundle is None or bundle.color_bgr is None:
                continue
            observation = detect_charuco(bundle.color_bgr, board)
            preview = draw_charuco_observation(bundle.color_bgr, observation)
            cv2.putText(preview, "C: capture  Q: quit", (20, 70), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 0), 2)
            cv2.imshow("Color intrinsics capture", preview)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                break
            if key != ord("c"):
                continue
            if observation is None:
                print("Rejected: insufficient ChArUco corners")
                continue
            stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S.%fZ")
            relative_image = Path("images") / f"{stamp}.png"
            images.mkdir(parents=True, exist_ok=True)
            cv2.imwrite(str(OUTPUT / relative_image), bundle.color_bgr)
            height, width = bundle.color_bgr.shape[:2]
            manifest = append_sample(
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
            print(f"Captured sample {len(manifest['samples'])}: {observation.corner_count} corners")
    cv2.destroyAllWindows()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

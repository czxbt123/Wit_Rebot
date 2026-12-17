#!/usr/bin/env python3
"""Display native color, native depth, or separate RGB-D windows."""

from __future__ import annotations

import argparse
import os
from pathlib import Path

import cv2
import numpy as np

from wit_vision.camera import open_camera


ROOT = Path(os.environ.get("WIT_CAMERA_ROOT", Path(__file__).resolve().parents[1]))


def _depth_to_color(depth_mm: np.ndarray) -> np.ndarray:
    valid = depth_mm > 0
    clipped = np.clip(depth_mm, 100, 5000)
    depth_u8 = cv2.convertScaleAbs(clipped, alpha=255.0 / 5000.0)
    depth_color = cv2.applyColorMap(depth_u8, cv2.COLORMAP_TURBO)
    depth_color[~valid] = 0
    return depth_color


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", type=Path, default=ROOT / "config" / "camera.yaml")
    parser.add_argument(
        "--view",
        choices=("rgbd", "color", "depth"),
        default="rgbd",
        help="rgbd opens two native-resolution windows",
    )
    args = parser.parse_args()

    with open_camera(args.config) as camera:
        name = camera.__class__.__name__.replace("Camera", "")
        while True:
            bundle = camera.read()
            if bundle is None:
                continue

            if args.view in ("rgbd", "color") and bundle.color_bgr is not None:
                height, width = bundle.color_bgr.shape[:2]
                cv2.imshow(
                    f"{name} Color {width}x{height} (Q/Esc to quit)",
                    bundle.color_bgr,
                )
            if args.view in ("rgbd", "depth") and bundle.depth_mm is not None:
                height, width = bundle.depth_mm.shape
                cv2.imshow(
                    f"{name} Depth {width}x{height} (Q/Esc to quit)",
                    _depth_to_color(bundle.depth_mm),
                )

            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                break

    cv2.destroyAllWindows()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())


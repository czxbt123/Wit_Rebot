#!/usr/bin/env python3
"""Save one warmed-up RGB-D sample for image-quality inspection."""

from __future__ import annotations

from pathlib import Path

import cv2
import numpy as np

from camera import GeminiProPlusCamera


ROOT = Path(__file__).resolve().parents[1]
CONFIG = ROOT / "config" / "camera.yaml"
OUTPUT_DIR = ROOT / "records" / "samples"


def main() -> int:
    bundle = None
    with GeminiProPlusCamera(CONFIG) as camera:
        for _ in range(45):
            candidate = camera.read()
            if candidate is not None and candidate.color_bgr is not None:
                bundle = candidate

    if bundle is None or bundle.color_bgr is None:
        print("No color frame received")
        return 4

    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    color_path = OUTPUT_DIR / "color.png"
    cv2.imwrite(str(color_path), bundle.color_bgr)
    print(f"Saved: {color_path}")

    if bundle.depth_mm is not None:
        depth_u8 = cv2.convertScaleAbs(
            np.clip(bundle.depth_mm, 100, 5000), alpha=255.0 / 5000.0
        )
        depth_path = OUTPUT_DIR / "depth_color.png"
        cv2.imwrite(str(depth_path), cv2.applyColorMap(depth_u8, cv2.COLORMAP_TURBO))
        print(f"Saved: {depth_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

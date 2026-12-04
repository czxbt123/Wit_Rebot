#!/usr/bin/env python3
"""Register one depth frame into the calibrated color image plane."""

from pathlib import Path

import cv2
import numpy as np

from camera import GeminiProPlusCamera
from wit_vision.calibration.config_io import load_rgbd
from wit_vision.geometry import register_depth_to_color


ROOT = Path(__file__).resolve().parents[1]


def main() -> int:
    factory = ROOT / "calibration" / "factory_rgbd.yaml"
    intrinsics = ROOT / "calibration" / "intrinsics.yaml"
    if not factory.exists() or not intrinsics.exists():
        print("Run Wit_Rebot_export_factory_calibration.py and color intrinsic calibration first")
        return 2
    calibration = load_rgbd(factory, intrinsics)
    with GeminiProPlusCamera(ROOT / "config" / "camera.yaml") as camera:
        bundle = None
        for _ in range(30):
            bundle = camera.read()
            if bundle is not None and bundle.color_bgr is not None and bundle.depth_mm is not None:
                break
    if bundle is None or bundle.color_bgr is None or bundle.depth_mm is None:
        print("No complete RGB-D frame received")
        return 4
    registered = register_depth_to_color(bundle.depth_mm, calibration)
    valid = registered > 0
    depth_u8 = cv2.convertScaleAbs(np.clip(registered, 100, 5000), alpha=255.0 / 5000.0)
    depth_color = cv2.applyColorMap(depth_u8, cv2.COLORMAP_TURBO)
    depth_color[~valid] = 0
    overlay = cv2.addWeighted(bundle.color_bgr, 0.55, depth_color, 0.45, 0.0)
    output = ROOT / "records" / "calibration" / "rgbd_registration_overlay.png"
    output.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(output), overlay)
    print(f"Registered valid pixels: {int(np.count_nonzero(valid))}")
    print(f"Saved: {output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

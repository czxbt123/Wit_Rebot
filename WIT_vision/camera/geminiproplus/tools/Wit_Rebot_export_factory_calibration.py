#!/usr/bin/env python3
"""Export SDK depth intrinsics and depth-to-color factory extrinsics."""

from pathlib import Path

from camera import GeminiProPlusCamera
from wit_vision.calibration.config_io import write_factory_rgbd


ROOT = Path(__file__).resolve().parents[1]


def main() -> int:
    with GeminiProPlusCamera(ROOT / "config" / "camera.yaml") as camera:
        for _ in range(5):
            camera.read()
        calibration = camera.calibration()
    output = ROOT / "calibration" / "factory_rgbd.yaml"
    write_factory_rgbd(output, calibration)
    print(f"Saved: {output}")
    if calibration.color is None:
        print(
            "SDK color intrinsics are invalid (all zeros). "
            "Run Wit_Rebot_intrinsics_capture.py and Wit_Rebot_intrinsics_solve.py before hand-eye calibration."
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

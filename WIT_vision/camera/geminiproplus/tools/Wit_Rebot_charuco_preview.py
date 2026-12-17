#!/usr/bin/env python3
"""Preview ChArUco detections, with pose after color calibration exists."""

import os
from pathlib import Path

import cv2

from wit_vision.camera import open_camera
from wit_vision.calibration import (
    detect_charuco,
    draw_charuco_observation,
    load_board_spec,
)
from wit_vision.calibration.config_io import load_intrinsics


ROOT = Path(
    os.environ.get("WIT_CAMERA_ROOT", Path(__file__).resolve().parents[1])
).resolve()


def main() -> int:
    board = load_board_spec(ROOT / "calibration" / "board.yaml")
    intrinsics_path = ROOT / "calibration" / "intrinsics.yaml"
    intrinsics = load_intrinsics(intrinsics_path) if intrinsics_path.exists() else None
    if not board.confirmed:
        print("WARNING: board dictionary/layout is not confirmed in board.yaml")
    print("Pose estimation:", "enabled" if intrinsics else "disabled until intrinsics.yaml exists")

    with open_camera(ROOT / "config" / "camera.yaml") as camera:
        while True:
            bundle = camera.read()
            if bundle is None or bundle.color_bgr is None:
                continue
            observation = detect_charuco(bundle.color_bgr, board, intrinsics)
            preview = draw_charuco_observation(bundle.color_bgr, observation)
            cv2.imshow(f"{ROOT.name} ChArUco (Q/Esc to quit)", preview)
            if cv2.waitKey(1) & 0xFF in (ord("q"), 27):
                break
    cv2.destroyAllWindows()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

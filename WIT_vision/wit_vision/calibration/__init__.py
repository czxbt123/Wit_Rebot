"""ChArUco, robot-pose and Eye-in-Hand calibration helpers."""

from .charuco import (
    BoardSpec,
    CharucoObservation,
    calibrate_color_intrinsics,
    detect_charuco,
    draw_charuco_observation,
    load_board_spec,
)
from .auto_capture import AutoCaptureDecision, AutoCaptureGate
from .hand_eye_capture_gate import (
    HandEyeAutoCaptureGate,
    HandEyeCaptureDecision,
)
from .hand_eye import HandEyeSample, HandEyeSolution, solve_all_methods

__all__ = [
    "BoardSpec",
    "CharucoObservation",
    "AutoCaptureDecision",
    "AutoCaptureGate",
    "HandEyeAutoCaptureGate",
    "HandEyeCaptureDecision",
    "HandEyeSample",
    "HandEyeSolution",
    "calibrate_color_intrinsics",
    "detect_charuco",
    "draw_charuco_observation",
    "load_board_spec",
    "solve_all_methods",
]

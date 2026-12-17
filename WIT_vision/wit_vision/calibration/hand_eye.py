"""Eye-in-Hand solvers with explicit frame conventions and residual metrics."""

from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np

from ..geometry.transforms import (
    average_transforms,
    make_transform,
    rotation_error_deg,
    validate_transform,
)


@dataclass(frozen=True)
class HandEyeSample:
    """One pair: T_base_gripper and T_camera_target."""

    base_from_gripper: np.ndarray
    camera_from_target: np.ndarray
    sample_id: str = ""
    corner_count: int = 0
    reprojection_error_px: float | None = None

    def __post_init__(self) -> None:
        validate_transform(self.base_from_gripper)
        validate_transform(self.camera_from_target)

    @classmethod
    def from_dict(cls, values: dict) -> "HandEyeSample":
        return cls(
            base_from_gripper=np.asarray(values["base_from_gripper"], dtype=np.float64),
            camera_from_target=np.asarray(values["camera_from_target"], dtype=np.float64),
            sample_id=str(values.get("sample_id", "")),
            corner_count=int(values.get("corner_count", 0)),
            reprojection_error_px=(
                None
                if values.get("reprojection_error_px") is None
                else float(values["reprojection_error_px"])
            ),
        )


@dataclass(frozen=True)
class HandEyeSolution:
    method: str
    gripper_from_camera: np.ndarray
    board_translation_rms_m: float
    board_translation_max_m: float
    board_rotation_rms_deg: float
    board_rotation_max_deg: float
    sample_count: int

    @property
    def score(self) -> float:
        return float(
            self.board_translation_rms_m
            + np.radians(self.board_rotation_rms_deg) * 0.05
        )

    def to_dict(self) -> dict:
        return {
            "method": self.method,
            "sample_count": self.sample_count,
            "gripper_from_camera": self.gripper_from_camera.tolist(),
            "translation_unit": "metre",
            "metrics": {
                "static_board_translation_rms_m": self.board_translation_rms_m,
                "static_board_translation_max_m": self.board_translation_max_m,
                "static_board_rotation_rms_deg": self.board_rotation_rms_deg,
                "static_board_rotation_max_deg": self.board_rotation_max_deg,
                "score": self.score,
            },
        }


_METHODS = {
    "TSAI": cv2.CALIB_HAND_EYE_TSAI,
    "PARK": cv2.CALIB_HAND_EYE_PARK,
    "HORAUD": cv2.CALIB_HAND_EYE_HORAUD,
    "ANDREFF": cv2.CALIB_HAND_EYE_ANDREFF,
    "DANIILIDIS": cv2.CALIB_HAND_EYE_DANIILIDIS,
}


def _metrics(samples: list[HandEyeSample], gripper_from_camera: np.ndarray) -> tuple[float, float, float, float]:
    translations, rotations = static_board_residuals(samples, gripper_from_camera)
    return (
        float(np.sqrt(np.mean(translations * translations))),
        float(np.max(translations)),
        float(np.sqrt(np.mean(rotations * rotations))),
        float(np.max(rotations)),
    )


def static_board_residuals(
    samples: list[HandEyeSample], gripper_from_camera: np.ndarray
) -> tuple[np.ndarray, np.ndarray]:
    """Return per-sample static-board translation (m) and rotation (deg) errors."""

    transform = validate_transform(gripper_from_camera)
    if not samples:
        return np.empty(0, dtype=np.float64), np.empty(0, dtype=np.float64)
    base_from_targets = [
        sample.base_from_gripper @ transform @ sample.camera_from_target
        for sample in samples
    ]
    mean = average_transforms(base_from_targets)
    translations = np.asarray(
        [np.linalg.norm(value[:3, 3] - mean[:3, 3]) for value in base_from_targets],
        dtype=np.float64,
    )
    rotations = np.asarray(
        [rotation_error_deg(mean[:3, :3], value[:3, :3]) for value in base_from_targets],
        dtype=np.float64,
    )
    return translations, rotations


def robust_upper_outlier_mask(
    values: np.ndarray,
    *,
    mad_scale: float = 3.0,
    minimum_scale: float = 0.0,
) -> tuple[np.ndarray, dict[str, float]]:
    """Find high outliers with a median/MAD threshold."""

    array = np.asarray(values, dtype=np.float64)
    if array.ndim != 1 or not np.all(np.isfinite(array)):
        raise ValueError("outlier values must be a finite one-dimensional array")
    if mad_scale <= 0.0 or minimum_scale < 0.0:
        raise ValueError("MAD scale must be positive and minimum scale non-negative")
    if array.size == 0:
        return np.zeros(0, dtype=bool), {
            "median": 0.0,
            "mad": 0.0,
            "robust_sigma": 0.0,
            "threshold": 0.0,
        }
    median = float(np.median(array))
    mad = float(np.median(np.abs(array - median)))
    robust_sigma = max(1.4826 * mad, float(minimum_scale))
    threshold = median + mad_scale * robust_sigma
    return array > threshold, {
        "median": median,
        "mad": mad,
        "robust_sigma": robust_sigma,
        "threshold": threshold,
    }


def solve_hand_eye(samples: list[HandEyeSample], method: str) -> HandEyeSolution:
    if len(samples) < 8:
        raise ValueError("at least eight Eye-in-Hand samples are required")
    key = method.upper()
    if key not in _METHODS:
        raise ValueError(f"unknown hand-eye method: {method}")
    rotations_gripper = [sample.base_from_gripper[:3, :3] for sample in samples]
    translations_gripper = [sample.base_from_gripper[:3, 3] for sample in samples]
    rotations_target = [sample.camera_from_target[:3, :3] for sample in samples]
    translations_target = [sample.camera_from_target[:3, 3] for sample in samples]
    rotation, translation = cv2.calibrateHandEye(
        rotations_gripper,
        translations_gripper,
        rotations_target,
        translations_target,
        method=_METHODS[key],
    )
    transform = make_transform(rotation, np.asarray(translation).reshape(3))
    metrics = _metrics(samples, transform)
    return HandEyeSolution(key, transform, *metrics, len(samples))


def solve_all_methods(samples: list[HandEyeSample]) -> list[HandEyeSolution]:
    results = []
    for method in _METHODS:
        try:
            solution = solve_hand_eye(samples, method)
        except (cv2.error, ValueError, np.linalg.LinAlgError):
            continue
        if np.all(np.isfinite(solution.gripper_from_camera)):
            results.append(solution)
    if not results:
        raise RuntimeError("all hand-eye methods failed; check pose diversity")
    return sorted(results, key=lambda result: result.score)


def evaluate_solution(samples: list[HandEyeSample], transform: np.ndarray) -> dict:
    metrics = _metrics(samples, validate_transform(transform))
    return {
        "sample_count": len(samples),
        "static_board_translation_rms_m": metrics[0],
        "static_board_translation_max_m": metrics[1],
        "static_board_rotation_rms_deg": metrics[2],
        "static_board_rotation_max_deg": metrics[3],
    }

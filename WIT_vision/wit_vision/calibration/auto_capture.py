"""Quality and diversity gates for unattended calibration capture."""

from __future__ import annotations

from dataclasses import dataclass
import math

import cv2
import numpy as np

from .charuco import CharucoObservation


@dataclass(frozen=True)
class AutoCaptureDecision:
    should_capture: bool
    reason: str
    sharpness: float
    stable_frames: int
    frame_motion: float
    view_change: float


def _points_by_id(observation: CharucoObservation) -> dict[int, np.ndarray]:
    return {
        int(identifier): np.asarray(point, dtype=np.float64)
        for identifier, point in zip(observation.ids, observation.corners)
    }


def normalized_corner_displacement(
    first: CharucoObservation,
    second: CharucoObservation,
    image_size: tuple[int, int],
    minimum_common_corners: int = 6,
) -> float:
    """Return RMS shared-corner displacement in normalized image coordinates."""

    first_points = _points_by_id(first)
    second_points = _points_by_id(second)
    shared = sorted(first_points.keys() & second_points.keys())
    if len(shared) < minimum_common_corners:
        return math.inf
    width, height = image_size
    scale = np.asarray([float(width), float(height)], dtype=np.float64)
    deltas = np.asarray(
        [(second_points[key] - first_points[key]) / scale for key in shared],
        dtype=np.float64,
    )
    return float(np.sqrt(np.mean(np.sum(deltas * deltas, axis=1))))


def board_sharpness(image_bgr: np.ndarray, observation: CharucoObservation) -> float:
    """Measure Laplacian variance inside the detected board-corner region."""

    height, width = image_bgr.shape[:2]
    corners = np.asarray(observation.corners, dtype=np.float64).reshape(-1, 2)
    minimum = np.floor(np.min(corners, axis=0)).astype(int)
    maximum = np.ceil(np.max(corners, axis=0)).astype(int)
    padding = max(8, int(0.04 * max(maximum - minimum)))
    x0 = max(0, int(minimum[0]) - padding)
    y0 = max(0, int(minimum[1]) - padding)
    x1 = min(width, int(maximum[0]) + padding + 1)
    y1 = min(height, int(maximum[1]) + padding + 1)
    region = image_bgr[y0:y1, x0:x1]
    if region.size == 0:
        return 0.0
    if region.ndim == 3:
        region = cv2.cvtColor(region, cv2.COLOR_BGR2GRAY)
    return float(cv2.Laplacian(region, cv2.CV_64F).var())


class AutoCaptureGate:
    """Accept only sharp, stationary and sufficiently different board views."""

    def __init__(
        self,
        *,
        image_size: tuple[int, int],
        minimum_corners: int = 30,
        minimum_sharpness: float = 80.0,
        stable_frames: int = 6,
        maximum_frame_motion: float = 0.003,
        minimum_view_change: float = 0.025,
        minimum_interval_s: float = 1.0,
    ) -> None:
        if minimum_corners < 4:
            raise ValueError("minimum_corners must be at least four")
        if stable_frames < 1:
            raise ValueError("stable_frames must be positive")
        self.image_size = image_size
        self.minimum_corners = int(minimum_corners)
        self.minimum_sharpness = float(minimum_sharpness)
        self.required_stable_frames = int(stable_frames)
        self.maximum_frame_motion = float(maximum_frame_motion)
        self.minimum_view_change = float(minimum_view_change)
        self.minimum_interval_s = float(minimum_interval_s)
        self.previous: CharucoObservation | None = None
        self.last_captured: CharucoObservation | None = None
        self.last_capture_time = -math.inf
        self.stable_count = 0

    def seed_last_captured(self, observation: CharucoObservation) -> None:
        """Seed duplicate rejection from an existing dataset without a time delay."""

        self.last_captured = observation

    def mark_captured(self, observation: CharucoObservation, now_s: float) -> None:
        self.last_captured = observation
        self.last_capture_time = float(now_s)

    def evaluate(
        self,
        image_bgr: np.ndarray,
        observation: CharucoObservation | None,
        now_s: float,
    ) -> AutoCaptureDecision:
        if observation is None or observation.corner_count < self.minimum_corners:
            self.previous = None
            self.stable_count = 0
            count = 0 if observation is None else observation.corner_count
            return AutoCaptureDecision(
                False,
                f"need corners ({count}/{self.minimum_corners})",
                0.0,
                0,
                math.inf,
                math.inf,
            )

        sharpness = board_sharpness(image_bgr, observation)
        frame_motion = (
            math.inf
            if self.previous is None
            else normalized_corner_displacement(
                self.previous, observation, self.image_size
            )
        )
        if frame_motion <= self.maximum_frame_motion:
            self.stable_count += 1
        else:
            self.stable_count = 1
        self.previous = observation

        view_change = (
            math.inf
            if self.last_captured is None
            else normalized_corner_displacement(
                self.last_captured, observation, self.image_size
            )
        )
        if sharpness < self.minimum_sharpness:
            return AutoCaptureDecision(
                False,
                f"hold still / improve focus ({sharpness:.0f})",
                sharpness,
                self.stable_count,
                frame_motion,
                view_change,
            )
        if self.stable_count < self.required_stable_frames:
            return AutoCaptureDecision(
                False,
                f"hold still ({self.stable_count}/{self.required_stable_frames})",
                sharpness,
                self.stable_count,
                frame_motion,
                view_change,
            )
        remaining = self.minimum_interval_s - (float(now_s) - self.last_capture_time)
        if remaining > 0.0:
            return AutoCaptureDecision(
                False,
                f"wait {remaining:.1f}s",
                sharpness,
                self.stable_count,
                frame_motion,
                view_change,
            )
        if view_change < self.minimum_view_change:
            return AutoCaptureDecision(
                False,
                "move board to a new view",
                sharpness,
                self.stable_count,
                frame_motion,
                view_change,
            )
        return AutoCaptureDecision(
            True,
            "capture",
            sharpness,
            self.stable_count,
            frame_motion,
            view_change,
        )

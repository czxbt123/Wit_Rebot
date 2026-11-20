"""Motion, settling and pose-diversity gate for automatic hand-eye capture."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from ..geometry.transforms import rotation_error_deg, validate_transform
from .robot_pose import RobotPose


@dataclass(frozen=True)
class HandEyeCaptureDecision:
    ready: bool
    reason: str
    settled_s: float
    translation_change_m: float
    rotation_change_deg: float


def pose_separation(
    first: np.ndarray, second: np.ndarray
) -> tuple[float, float]:
    first_value = validate_transform(first)
    second_value = validate_transform(second)
    translation = float(
        np.linalg.norm(first_value[:3, 3] - second_value[:3, 3])
    )
    rotation = rotation_error_deg(
        first_value[:3, :3], second_value[:3, :3]
    )
    return translation, rotation


class HandEyeAutoCaptureGate:
    """Capture once after each meaningful move followed by a stable dwell."""

    def __init__(
        self,
        *,
        settle_seconds: float = 3.0,
        maximum_speed_rad_s: float = 0.02,
        maximum_joint_delta_rad: float = 0.003,
        maximum_settle_drift_rad: float = 0.002,
        rearm_translation_m: float = 0.01,
        rearm_rotation_deg: float = 3.0,
        minimum_translation_change_m: float = 0.03,
        minimum_rotation_change_deg: float = 10.0,
        required_runtime_state: str = "active",
    ) -> None:
        self.settle_seconds = float(settle_seconds)
        self.maximum_speed_rad_s = float(maximum_speed_rad_s)
        self.maximum_joint_delta_rad = float(maximum_joint_delta_rad)
        self.maximum_settle_drift_rad = float(maximum_settle_drift_rad)
        self.rearm_translation_m = float(rearm_translation_m)
        self.rearm_rotation_deg = float(rearm_rotation_deg)
        self.minimum_translation_change_m = float(minimum_translation_change_m)
        self.minimum_rotation_change_deg = float(minimum_rotation_change_deg)
        self.required_runtime_state = required_runtime_state
        self.previous: RobotPose | None = None
        self.last_captured: np.ndarray | None = None
        self.stable_since_s: float | None = None
        self.stable_anchor_joints: np.ndarray | None = None
        self.armed = True

    def seed_last_captured(self, base_from_gripper: np.ndarray) -> None:
        self.last_captured = validate_transform(base_from_gripper).copy()
        self.stable_since_s = None
        self.stable_anchor_joints = None
        self.armed = False

    def mark_captured(self, pose: RobotPose) -> None:
        self.last_captured = validate_transform(pose.base_from_gripper).copy()
        self.previous = pose
        self.stable_since_s = None
        self.stable_anchor_joints = None
        self.armed = False

    def update(self, pose: RobotPose, now_s: float) -> HandEyeCaptureDecision:
        translation_change = 0.0
        rotation_change = 0.0
        if self.last_captured is not None:
            translation_change, rotation_change = pose_separation(
                self.last_captured, pose.base_from_gripper
            )
            if (
                translation_change >= self.rearm_translation_m
                or rotation_change >= self.rearm_rotation_deg
            ):
                self.armed = True

        if pose.runtime_state != self.required_runtime_state:
            self.previous = pose
            self.stable_since_s = None
            self.stable_anchor_joints = None
            return HandEyeCaptureDecision(
                False,
                f"waiting runtime {self.required_runtime_state} (now {pose.runtime_state})",
                0.0,
                translation_change,
                rotation_change,
            )

        joint_delta = 0.0
        if self.previous is not None:
            joint_delta = float(
                np.max(np.abs(pose.joints_rad - self.previous.joints_rad))
            )
        self.previous = pose
        moving = (
            pose.maximum_speed_rad_s > self.maximum_speed_rad_s
            or joint_delta > self.maximum_joint_delta_rad
        )
        if moving:
            self.stable_since_s = None
            self.stable_anchor_joints = None
            return HandEyeCaptureDecision(
                False,
                "moving",
                0.0,
                translation_change,
                rotation_change,
            )

        if not self.armed:
            self.stable_since_s = None
            self.stable_anchor_joints = None
            return HandEyeCaptureDecision(
                False,
                "move arm to re-arm",
                0.0,
                translation_change,
                rotation_change,
            )

        if self.stable_since_s is None:
            self.stable_since_s = float(now_s)
            self.stable_anchor_joints = pose.joints_rad.copy()
        elif self.stable_anchor_joints is not None:
            settle_drift = float(
                np.max(np.abs(pose.joints_rad - self.stable_anchor_joints))
            )
            if settle_drift > self.maximum_settle_drift_rad:
                self.stable_since_s = float(now_s)
                self.stable_anchor_joints = pose.joints_rad.copy()
                return HandEyeCaptureDecision(
                    False,
                    (
                        "settling drift "
                        f"{settle_drift:.4f}rad; restart hold"
                    ),
                    0.0,
                    translation_change,
                    rotation_change,
                )
        settled_s = max(0.0, float(now_s) - self.stable_since_s)
        if settled_s < self.settle_seconds:
            return HandEyeCaptureDecision(
                False,
                f"hold still {settled_s:.1f}/{self.settle_seconds:.1f}s",
                settled_s,
                translation_change,
                rotation_change,
            )

        if self.last_captured is not None and (
            translation_change < self.minimum_translation_change_m
            and rotation_change < self.minimum_rotation_change_deg
        ):
            return HandEyeCaptureDecision(
                False,
                "pose too similar; move farther or rotate wrist",
                settled_s,
                translation_change,
                rotation_change,
            )

        return HandEyeCaptureDecision(
            True,
            "ready",
            settled_s,
            translation_change,
            rotation_change,
        )

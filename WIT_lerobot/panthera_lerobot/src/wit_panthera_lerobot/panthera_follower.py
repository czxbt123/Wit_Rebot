"""LeRobot follower backed by the canonical WITD MIT RPC interface."""

from __future__ import annotations

import logging
import math
import time
from dataclasses import dataclass, field
from functools import cached_property
from typing import Any

from lerobot.cameras import CameraConfig
from lerobot.cameras.utils import make_cameras_from_configs
from lerobot.robots.config import RobotConfig
from lerobot.robots.robot import Robot
from lerobot.utils.errors import DeviceAlreadyConnectedError, DeviceNotConnectedError

from .common import (
    ACTION_KEYS,
    action_positions,
    clip_follower_targets,
    positions_from_snapshot,
    positions_to_action,
    validate_vector,
    wait_for_startup_feedback,
)
from .rpc_client import WitRpcClient

logger = logging.getLogger(__name__)


@RobotConfig.register_subclass("wit_panthera_follower")
@dataclass
class PantheraFollowerConfig(RobotConfig):
    host: str = "127.0.0.1"
    port: int = 8767
    expected_instance_id: str | None = "panthera_follower"
    rpc_timeout_s: float = 0.5
    connect_feedback_age_ms: float = 150.0
    max_feedback_age_ms: float = 100.0
    control_confirmed: bool = False
    defer_control_until_action: bool = False
    hold_velocity_limit_rad_s: float = 0.2
    mit_kp: list[float] = field(
        default_factory=lambda: [40.0, 60.0, 100.0, 18.0, 15.0, 15.0, 15.0]
    )
    mit_kd: list[float] = field(
        default_factory=lambda: [3.0, 4.0, 5.0, 2.0, 0.2, 0.2, 0.2]
    )
    position_min_rad: list[float] = field(
        default_factory=lambda: [-2.4, 0.0, 0.0, -2.0943951023931953, -1.7, -2.5, 0.0]
    )
    position_max_rad: list[float] = field(
        default_factory=lambda: [2.4, 3.2, 4.0, 1.5707963267948966, 1.7, 2.5, 2.0]
    )
    max_relative_step_rad: list[float] = field(default_factory=lambda: [0.015] * 7)
    maximum_target_velocity_rad_s: list[float] = field(
        default_factory=lambda: [0.9, 0.9, 0.9, 0.9, 0.9, 0.9, 1.2]
    )
    velocity_filter_time_constant_s: float = 0.04
    cameras: dict[str, CameraConfig] = field(default_factory=dict)

    def __post_init__(self) -> None:
        super().__post_init__()
        kp = validate_vector("mit_kp", self.mit_kp)
        kd = validate_vector("mit_kd", self.mit_kd)
        minimum = validate_vector("position_min_rad", self.position_min_rad)
        maximum = validate_vector("position_max_rad", self.position_max_rad)
        step = validate_vector("max_relative_step_rad", self.max_relative_step_rad)
        velocity = validate_vector(
            "maximum_target_velocity_rad_s", self.maximum_target_velocity_rad_s
        )
        if any(value < 0 for value in (*kp, *kd)):
            raise ValueError("MIT gains must be non-negative")
        if any(lo >= hi for lo, hi in zip(minimum, maximum, strict=True)):
            raise ValueError("every lower limit must be below its upper limit")
        if any(value <= 0 for value in step):
            raise ValueError("max_relative_step_rad values must be positive")
        if any(value <= 0 for value in velocity):
            raise ValueError("maximum target velocities must be positive")
        if not math.isfinite(self.velocity_filter_time_constant_s) or not (
            0.0 < self.velocity_filter_time_constant_s <= 0.5
        ):
            raise ValueError("velocity_filter_time_constant_s must be in (0, 0.5]")
        if not math.isfinite(self.hold_velocity_limit_rad_s) or self.hold_velocity_limit_rad_s <= 0:
            raise ValueError("hold_velocity_limit_rad_s must be positive")
        for value in (self.connect_feedback_age_ms, self.max_feedback_age_ms):
            if not math.isfinite(value) or value <= 0:
                raise ValueError("feedback age limits must be positive")


class PantheraFollower(Robot):
    config_class = PantheraFollowerConfig
    name = "wit_panthera_follower"

    def __init__(self, config: PantheraFollowerConfig):
        super().__init__(config)
        self.config = config
        self.rpc = WitRpcClient(
            config.host,
            config.port,
            timeout_s=config.rpc_timeout_s,
            expected_instance_id=config.expected_instance_id,
        )
        self.cameras = make_cameras_from_configs(config.cameras)
        self._runtime_active = False
        self._connected = False
        self._last_target: tuple[float, ...] | None = None
        self._last_target_time: float | None = None
        self._filtered_velocity: tuple[float, ...] = (0.0,) * 7

    @cached_property
    def observation_features(self) -> dict[str, type | tuple]:
        motors: dict[str, type | tuple] = dict.fromkeys(ACTION_KEYS, float)
        cameras = {
            name: (self.config.cameras[name].height, self.config.cameras[name].width, 3)
            for name in self.cameras
        }
        return {**motors, **cameras}

    @cached_property
    def action_features(self) -> dict[str, type]:
        return dict.fromkeys(ACTION_KEYS, float)

    @property
    def is_connected(self) -> bool:
        return self.rpc.is_connected and self._connected and all(
            camera.is_connected for camera in self.cameras.values()
        )

    @property
    def is_calibrated(self) -> bool:
        return True

    def calibrate(self) -> None:
        logger.info("Panthera calibration is owned by the active WIT instance profile")

    def configure(self) -> None:
        pass

    def connect(self, calibrate: bool = True) -> None:
        del calibrate
        if self.rpc.is_connected:
            raise DeviceAlreadyConnectedError(f"{self} is already connected")
        connected_cameras = []
        self.rpc.connect()
        try:
            self.rpc.require_feature("follow_mit_v2")
            wait_for_startup_feedback(self.rpc.telemetry, self.config.connect_feedback_age_ms)
            for camera in self.cameras.values():
                camera.connect()
                connected_cameras.append(camera)
            if not self.config.control_confirmed:
                raise PermissionError(
                    "follower control gate is closed; set control_confirmed=true only after "
                    "zero, direction, limits, emergency stop and workspace are checked"
                )
            if not self.config.defer_control_until_action:
                self._acquire_mit_hold()
            self._connected = True
        except Exception:
            for camera in reversed(connected_cameras):
                try:
                    camera.disconnect()
                except Exception:
                    pass
            self._disable_and_close()
            raise

    def _acquire_mit_hold(self) -> None:
        held = self.rpc.hold(self.config.hold_velocity_limit_rad_s, mode="mit")
        self._last_target = positions_from_snapshot(held, self.config.max_feedback_age_ms)
        self._last_target_time = time.monotonic()
        self._filtered_velocity = (0.0,) * 7
        self._runtime_active = True

    def get_observation(self) -> dict[str, Any]:
        if not self.is_connected:
            raise DeviceNotConnectedError(f"{self} is not connected")
        snapshot = self.rpc.telemetry()
        observation: dict[str, Any] = positions_to_action(
            positions_from_snapshot(snapshot, self.config.max_feedback_age_ms)
        )
        for name, camera in self.cameras.items():
            observation[name] = camera.async_read()
        return observation

    def send_action(self, action: dict[str, Any]) -> dict[str, Any]:
        if not self.is_connected:
            raise DeviceNotConnectedError(f"{self} is not connected")
        try:
            if self._last_target is None:
                if not self.config.defer_control_until_action:
                    raise DeviceNotConnectedError(f"{self} has no active MIT target")
                self._acquire_mit_hold()
            assert self._last_target is not None
            target = clip_follower_targets(
                action_positions(action),
                self._last_target,
                self.config.position_min_rad,
                self.config.position_max_rad,
                self.config.max_relative_step_rad,
            )
            now = time.monotonic()
            dt = max(1.0e-4, now - (self._last_target_time or now))
            weight = dt / (self.config.velocity_filter_time_constant_s + dt)
            filtered = []
            for index, value in enumerate(target):
                raw = (value - self._last_target[index]) / dt
                limit = self.config.maximum_target_velocity_rad_s[index]
                raw = min(max(raw, -limit), limit)
                previous = self._filtered_velocity[index]
                filtered.append(previous + weight * (raw - previous))
            # WITD validates and latches all seven targets atomically, then
            # adds Pinocchio gravity feed-forward for J1..J6.
            self.rpc.follow_mit(target, filtered, self.config.mit_kp, self.config.mit_kd)
            self._last_target = target
            self._last_target_time = now
            self._filtered_velocity = tuple(filtered)
            return positions_to_action(target)
        except Exception:
            self._disable_and_close()
            raise

    def _disable_and_close(self) -> None:
        try:
            if self.rpc.is_connected and self._runtime_active:
                self.rpc.exit_disable()
        except Exception:
            pass
        self._runtime_active = False
        self._connected = False
        self._last_target = None
        self._last_target_time = None
        self._filtered_velocity = (0.0,) * 7
        self.rpc.close()

    def disconnect(self) -> None:
        self._disable_and_close()
        for camera in self.cameras.values():
            if camera.is_connected:
                camera.disconnect()

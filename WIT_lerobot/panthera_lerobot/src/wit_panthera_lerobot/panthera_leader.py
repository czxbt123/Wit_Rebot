"""LeRobot teleoperator backed by a leader-arm witd instance."""

from __future__ import annotations

import logging
import math
from dataclasses import dataclass, field
from typing import Any

from lerobot.utils.errors import DeviceAlreadyConnectedError, DeviceNotConnectedError
from lerobot.teleoperators.config import TeleoperatorConfig
from lerobot.teleoperators.teleoperator import Teleoperator

from .common import (
    ACTION_KEYS,
    BridgeDataError,
    map_leader_positions,
    positions_from_snapshot,
    positions_to_action,
    validate_vector,
    wait_for_startup_feedback,
)
from .rpc_client import WitRpcClient

logger = logging.getLogger(__name__)


@TeleoperatorConfig.register_subclass("wit_panthera_leader")
@dataclass
class PantheraLeaderConfig(TeleoperatorConfig):
    host: str = "127.0.0.1"
    port: int = 8766
    expected_instance_id: str | None = "panthera_leader"
    rpc_timeout_s: float = 0.5
    connect_feedback_age_ms: float = 150.0
    max_feedback_age_ms: float = 100.0
    gravity_mode: str = "free"
    gravity_motor_ids: list[int] = field(default_factory=lambda: [1, 2, 3, 4, 5, 6])
    gravity_csv: bool = False
    control_confirmed: bool = False
    defer_control_until_action: bool = False
    pair_signs: list[float] = field(default_factory=lambda: [1.0] * 7)
    pair_offsets_rad: list[float] = field(default_factory=lambda: [0.0] * 7)
    target_position_min_rad: list[float] = field(
        default_factory=lambda: [-2.4, 0.0, 0.0, -2.0943951023931953, -1.7, -2.5, 0.0]
    )
    target_position_max_rad: list[float] = field(
        default_factory=lambda: [2.4, 3.2, 4.0, 1.5707963267948966, 1.7, 2.5, 2.0]
    )

    def __post_init__(self) -> None:
        signs = validate_vector("pair_signs", self.pair_signs)
        validate_vector("pair_offsets_rad", self.pair_offsets_rad)
        minimum = validate_vector("target_position_min_rad", self.target_position_min_rad)
        maximum = validate_vector("target_position_max_rad", self.target_position_max_rad)
        if any(sign not in (-1.0, 1.0) for sign in signs):
            raise ValueError("pair_signs values must be -1 or 1")
        if any(lo >= hi for lo, hi in zip(minimum, maximum, strict=True)):
            raise ValueError("every target lower limit must be below its upper limit")
        age_limits = (self.connect_feedback_age_ms, self.max_feedback_age_ms)
        if not all(math.isfinite(value) and value > 0 for value in age_limits):
            raise ValueError("feedback age limits must be positive")
        if self.gravity_mode not in {"free", "damped", "velocity_lock"}:
            raise ValueError("gravity_mode must be free, damped or velocity_lock")


class PantheraLeader(Teleoperator):
    config_class = PantheraLeaderConfig
    name = "wit_panthera_leader"

    def __init__(self, config: PantheraLeaderConfig):
        super().__init__(config)
        self.config = config
        self.rpc = WitRpcClient(
            config.host,
            config.port,
            timeout_s=config.rpc_timeout_s,
            expected_instance_id=config.expected_instance_id,
        )
        self._gravity_started = False

    @property
    def action_features(self) -> dict[str, type]:
        return dict.fromkeys(ACTION_KEYS, float)

    @property
    def feedback_features(self) -> dict[str, type]:
        return {}

    @property
    def is_connected(self) -> bool:
        return self.rpc.is_connected and (
            self._gravity_started or self.config.defer_control_until_action
        )

    @property
    def is_calibrated(self) -> bool:
        return True

    def calibrate(self) -> None:
        logger.info("Panthera calibration is owned by the WIT runtime profile")

    def configure(self) -> None:
        pass

    def connect(self, calibrate: bool = True) -> None:
        del calibrate
        if self.rpc.is_connected:
            raise DeviceAlreadyConnectedError(f"{self} is already connected")
        self.rpc.connect()
        try:
            wait_for_startup_feedback(
                self.rpc.telemetry,
                self.config.connect_feedback_age_ms,
            )
            if not self.config.control_confirmed:
                raise PermissionError(
                    "leader control gate is closed; set control_confirmed=true only after support, "
                    "clear workspace, and emergency power-off are confirmed"
                )
            if not self.config.defer_control_until_action:
                self._start_gravity()
        except Exception:
            self.rpc.close()
            raise

    def _start_gravity(self) -> None:
        self.rpc.start_gravity(
            self.config.gravity_mode,
            self.config.gravity_motor_ids,
            self.config.gravity_csv,
        )
        self._gravity_started = True

    def get_action(self) -> dict[str, float]:
        if not self.is_connected:
            raise DeviceNotConnectedError(f"{self} is not connected")
        if not self._gravity_started:
            wait_for_startup_feedback(
                self.rpc.telemetry,
                self.config.connect_feedback_age_ms,
            )
            self._start_gravity()
        snapshot = self.rpc.snapshot()
        if snapshot.get("state") != "active":
            raise BridgeDataError(f"leader state={snapshot.get('state')}, fault={snapshot.get('fault')}")
        source = positions_from_snapshot(snapshot, self.config.max_feedback_age_ms)
        mapped = map_leader_positions(
            source,
            self.config.pair_signs,
            self.config.pair_offsets_rad,
            self.config.target_position_min_rad,
            self.config.target_position_max_rad,
        )
        return positions_to_action(mapped)

    def send_feedback(self, feedback: dict[str, Any]) -> None:
        if not self.is_connected:
            raise DeviceNotConnectedError(f"{self} is not connected")
        if feedback:
            logger.debug("Panthera leader force feedback is not implemented")

    def disconnect(self) -> None:
        if not self.rpc.is_connected:
            self._gravity_started = False
            return
        try:
            if self._gravity_started:
                self.rpc.stop_gravity()
        except Exception as error:
            logger.warning("leader disable request failed: %s", error)
            try:
                self.rpc.exit_disable()
            except Exception:
                pass
        finally:
            self._gravity_started = False
            self.rpc.close()

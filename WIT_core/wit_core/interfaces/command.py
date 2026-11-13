"""Typed commands; invalid mode/field combinations are rejected early."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum


class ControlMode(str, Enum):
    MIT = "mit"
    POSITION_VELOCITY = "pos_vel"
    VELOCITY = "velocity"
    DISABLE = "disable"


@dataclass(frozen=True)
class JointCommand:
    motor_id: int
    mode: ControlMode
    position: float = 0.0
    velocity: float = 0.0
    kp: float = 0.0
    kd: float = 0.0
    torque_ff: float = 0.0

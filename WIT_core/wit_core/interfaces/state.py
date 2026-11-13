"""Immutable state snapshots shared by Web, ROS, simulation and control."""

from __future__ import annotations

from dataclasses import dataclass, field


@dataclass(frozen=True)
class JointState:
    motor_id: int
    name: str
    position: float
    velocity: float
    torque: float
    enabled: bool
    timestamp: float
    driver_temperature_c: float | None = None
    motor_temperature_c: float | None = None
    fault: str | None = None


@dataclass(frozen=True)
class RobotState:
    timestamp: float
    joints: tuple[JointState, ...]
    connected: bool
    mode: str | None = None
    faults: tuple[str, ...] = field(default_factory=tuple)

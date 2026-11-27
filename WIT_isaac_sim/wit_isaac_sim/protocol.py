from __future__ import annotations

import json
import math
import time
from dataclasses import dataclass
from typing import Any

PROTOCOL_VERSION = 1
JOINT_COUNT = 6


def _six_finite(values: Any) -> tuple[float, ...]:
    result = tuple(float(value) for value in values)
    if len(result) != JOINT_COUNT:
        raise ValueError(f"expected {JOINT_COUNT} joint positions, got {len(result)}")
    if not all(math.isfinite(value) for value in result):
        raise ValueError("joint positions must be finite")
    return result


@dataclass(frozen=True)
class JointCommand:
    sequence: int
    joint_positions: tuple[float, ...]
    gripper_position: float | None = None
    timestamp: float = 0.0
    source: str = "unknown"

    def __post_init__(self) -> None:
        object.__setattr__(self, "joint_positions", _six_finite(self.joint_positions))
        if self.sequence < 0:
            raise ValueError("sequence must be non-negative")
        if self.gripper_position is not None and (
            not math.isfinite(self.gripper_position) or self.gripper_position < 0
        ):
            raise ValueError("gripper_position must be a finite non-negative value")

    def to_dict(self) -> dict[str, Any]:
        payload: dict[str, Any] = {
            "version": PROTOCOL_VERSION,
            "type": "joint_command",
            "source": self.source,
            "sequence": self.sequence,
            "timestamp": self.timestamp or time.time(),
            "joint_positions": list(self.joint_positions),
        }
        if self.gripper_position is not None:
            payload["gripper_position"] = self.gripper_position
        return payload


@dataclass(frozen=True)
class StateRequest:
    request_id: str

    def to_dict(self) -> dict[str, Any]:
        return {"version": PROTOCOL_VERSION, "type": "state_request", "request_id": self.request_id}


@dataclass(frozen=True)
class StateResponse:
    request_id: str
    joint_positions: tuple[float, ...]
    joint_velocities: tuple[float, ...] | None = None
    gripper_position: float | None = None
    simulation_time: float | None = None
    last_command_sequence: int | None = None

    def __post_init__(self) -> None:
        object.__setattr__(self, "joint_positions", _six_finite(self.joint_positions))
        if self.joint_velocities is not None:
            object.__setattr__(self, "joint_velocities", _six_finite(self.joint_velocities))

    def to_dict(self) -> dict[str, Any]:
        payload: dict[str, Any] = {
            "version": PROTOCOL_VERSION,
            "type": "state_response",
            "request_id": self.request_id,
            "timestamp": time.time(),
            "joint_positions": list(self.joint_positions),
        }
        if self.gripper_position is not None:
            payload["gripper_position"] = self.gripper_position
        if self.joint_velocities is not None:
            payload["joint_velocities"] = list(self.joint_velocities)
        if self.simulation_time is not None:
            payload["simulation_time"] = self.simulation_time
        if self.last_command_sequence is not None:
            payload["last_command_sequence"] = self.last_command_sequence
        return payload


Packet = JointCommand | StateRequest | StateResponse


def encode_packet(packet: Packet) -> bytes:
    return json.dumps(packet.to_dict(), separators=(",", ":")).encode("utf-8")


def decode_packet(data: bytes) -> Packet:
    payload = json.loads(data.decode("utf-8"))
    if payload.get("version", PROTOCOL_VERSION) != PROTOCOL_VERSION:
        raise ValueError(f"unsupported protocol version: {payload.get('version')}")
    packet_type = payload.get("type", "joint_command")
    if packet_type == "joint_command":
        return JointCommand(
            sequence=int(payload["sequence"]),
            timestamp=float(payload.get("timestamp", 0.0)),
            source=str(payload.get("source", "legacy")),
            joint_positions=tuple(payload["joint_positions"]),
            gripper_position=(
                None if payload.get("gripper_position") is None else float(payload["gripper_position"])
            ),
        )
    if packet_type in {"state_request", "feedback_request"}:
        return StateRequest(str(payload.get("request_id", "legacy")))
    if packet_type == "state_response":
        return StateResponse(
            request_id=str(payload["request_id"]),
            joint_positions=tuple(payload["joint_positions"]),
            joint_velocities=(
                None if payload.get("joint_velocities") is None else tuple(payload["joint_velocities"])
            ),
            gripper_position=(
                None if payload.get("gripper_position") is None else float(payload["gripper_position"])
            ),
            simulation_time=(
                None if payload.get("simulation_time") is None else float(payload["simulation_time"])
            ),
            last_command_sequence=(
                None
                if payload.get("last_command_sequence") is None
                else int(payload["last_command_sequence"])
            ),
        )
    raise ValueError(f"unknown packet type: {packet_type}")

"""Shared validation and joint-coordinate helpers."""

from __future__ import annotations

import math
import time
from collections.abc import Callable, Mapping, Sequence
from typing import Any

JOINT_NAMES = ("joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "gripper")
ACTION_KEYS = tuple(f"{name}.pos" for name in JOINT_NAMES)


class BridgeDataError(ValueError):
    """Runtime feedback or an action is incomplete or unsafe."""


def validate_vector(name: str, values: Sequence[float], size: int = 7) -> tuple[float, ...]:
    if len(values) != size:
        raise BridgeDataError(f"{name} must contain exactly {size} values")
    result = tuple(float(value) for value in values)
    if not all(math.isfinite(value) for value in result):
        raise BridgeDataError(f"{name} must contain only finite values")
    return result


def positions_from_snapshot(snapshot: Mapping[str, Any], max_feedback_age_ms: float) -> tuple[float, ...]:
    motors = snapshot.get("motors")
    if not isinstance(motors, list):
        raise BridgeDataError("witd snapshot does not contain a motor list")
    by_id = {
        int(motor["motor_id"]): motor
        for motor in motors
        if isinstance(motor, Mapping) and isinstance(motor.get("motor_id"), int)
    }
    positions: list[float] = []
    for motor_id in range(1, 8):
        motor = by_id.get(motor_id)
        if motor is None or not motor.get("online", False):
            raise BridgeDataError(f"J{motor_id} feedback is unavailable")
        try:
            position = float(motor["position"])
            age_ms = float(motor["feedback_age_ms"])
        except (KeyError, TypeError, ValueError) as error:
            raise BridgeDataError(f"J{motor_id} feedback is incomplete") from error
        if not math.isfinite(position) or not math.isfinite(age_ms) or age_ms < 0:
            raise BridgeDataError(f"J{motor_id} feedback is invalid")
        if age_ms > max_feedback_age_ms:
            raise BridgeDataError(
                f"J{motor_id} feedback is stale: {age_ms:.1f} ms > {max_feedback_age_ms:.1f} ms"
            )
        positions.append(position)
    return tuple(positions)


def map_leader_positions(positions, signs, offsets, lower, upper) -> tuple[float, ...]:
    q = validate_vector("leader positions", positions)
    direction = validate_vector("pair_signs", signs)
    bias = validate_vector("pair_offsets_rad", offsets)
    minimum = validate_vector("target_position_min_rad", lower)
    maximum = validate_vector("target_position_max_rad", upper)
    if any(value not in (-1.0, 1.0) for value in direction):
        raise BridgeDataError("pair_signs values must be -1 or 1")
    if any(lo >= hi for lo, hi in zip(minimum, maximum, strict=True)):
        raise BridgeDataError("every target lower limit must be below its upper limit")
    mapped = (direction[index] * q[index] + bias[index] for index in range(7))
    return tuple(min(max(value, minimum[i]), maximum[i]) for i, value in enumerate(mapped))


def action_positions(action: Mapping[str, Any]) -> tuple[float, ...]:
    missing = [key for key in ACTION_KEYS if key not in action]
    if missing:
        raise BridgeDataError(f"action is missing fields: {', '.join(missing)}")
    unknown = [key for key in action if key.endswith(".pos") and key not in ACTION_KEYS]
    if unknown:
        raise BridgeDataError(f"action contains unknown position fields: {', '.join(unknown)}")
    try:
        values = tuple(float(action[key]) for key in ACTION_KEYS)
    except (TypeError, ValueError) as error:
        raise BridgeDataError("action positions must be numeric") from error
    return validate_vector("action positions", values)


def clip_follower_targets(requested, previous, lower, upper, maximum_step) -> tuple[float, ...]:
    goal = validate_vector("requested targets", requested)
    prior = validate_vector("previous targets", previous)
    minimum = validate_vector("position_min_rad", lower)
    maximum = validate_vector("position_max_rad", upper)
    step = validate_vector("max_relative_step_rad", maximum_step)
    if any(lo >= hi for lo, hi in zip(minimum, maximum, strict=True)):
        raise BridgeDataError("every lower limit must be below its upper limit")
    if any(value <= 0 for value in step):
        raise BridgeDataError("max_relative_step_rad values must be positive")
    result = []
    for index, value in enumerate(goal):
        absolute = min(max(value, minimum[index]), maximum[index])
        delta = min(max(absolute - prior[index], -step[index]), step[index])
        result.append(min(max(prior[index] + delta, minimum[index]), maximum[index]))
    return tuple(result)


def positions_to_action(positions) -> dict[str, float]:
    return dict(zip(ACTION_KEYS, validate_vector("positions", positions), strict=True))


def wait_for_startup_feedback(
    read_snapshot: Callable[[], Mapping[str, Any]],
    max_age_ms: float,
    *,
    timeout_s: float = 2.0,
) -> None:
    """Wait for the first fresh, complete snapshot before requesting control."""
    deadline = time.monotonic() + timeout_s
    while True:
        snapshot = read_snapshot()
        state = snapshot.get("state")
        if state != "ready":
            detail = snapshot.get("fault") or state
            raise BridgeDataError(f"witd 未处于失能待机状态：{detail}")
        try:
            positions_from_snapshot(snapshot, max_age_ms)
        except BridgeDataError as error:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise BridgeDataError(
                    f"等待七轴启动反馈超时（{timeout_s:g} 秒）：{error}。"
                    "请检查供电、串口映射和 CAN 通信。"
                ) from error
            time.sleep(min(0.05, remaining))
            continue
        return

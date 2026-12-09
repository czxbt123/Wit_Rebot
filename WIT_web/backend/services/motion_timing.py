"""Dependency-free timing helpers shared by real ROS motion tests."""

from __future__ import annotations

import math
from collections.abc import Sequence


def cubic_segment_duration(
    positions: Sequence[float],
    measured: Sequence[float],
    max_velocities: Sequence[float],
    velocity_scaling: float,
    *,
    minimum: float = 0.25,
) -> float:
    """Time a zero-end-velocity cubic without exceeding physical speed.

    A two-endpoint cubic reaches 1.5 times its average velocity.  Accounting
    for that peak keeps the trajectory controller's desired state within the
    same velocity envelope as the underlying POS_VEL motor command.
    """
    if not (
        len(positions) == len(measured) == len(max_velocities)
        and positions
    ):
        raise ValueError("轨迹起点、终点和速度限位维度不一致")
    if not math.isfinite(velocity_scaling) or not 0.0 < velocity_scaling <= 1.0:
        raise ValueError("速度比例必须在 (0, 1] 范围内")
    durations = []
    for target, actual, limit in zip(positions, measured, max_velocities):
        if not all(math.isfinite(value) for value in (target, actual, limit)) or limit <= 0.0:
            raise ValueError("轨迹位置和速度限位必须为有限正值")
        durations.append(1.5 * abs(target - actual) / (limit * velocity_scaling))
    return max(float(minimum), *durations)

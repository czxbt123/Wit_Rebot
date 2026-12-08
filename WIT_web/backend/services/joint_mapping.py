"""Pure helpers shared by ROS bridge code and unit tests."""

from __future__ import annotations

import math
from collections.abc import Iterable


def map_named_joint_positions(
    names: Iterable[str], positions: Iterable[float], required: Iterable[str]
) -> list[float] | None:
    values = dict(zip(names, positions))
    required_names = list(required)
    if not all(
        name in values and math.isfinite(values[name]) for name in required_names
    ):
        return None
    return [float(values[name]) for name in required_names]



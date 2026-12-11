"""Read the robot selected by the target repository's active configuration."""

from __future__ import annotations

from copy import deepcopy
from functools import lru_cache
from pathlib import Path

import yaml


REPOSITORY_ROOT = Path(__file__).resolve().parents[2]


def _yaml(path: Path) -> dict:
    value = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    if not isinstance(value, dict):
        raise ValueError(f"{path} must contain a YAML mapping")
    return value


@lru_cache(maxsize=1)
def active_profile() -> dict:
    active = _yaml(REPOSITORY_ROOT / "configs/active.yaml")
    profile_path = (REPOSITORY_ROOT / str(active["robot_profile"])).resolve()
    calibration_path = (REPOSITORY_ROOT / str(active["calibration"])).resolve()
    profile = _yaml(profile_path)
    calibration = _yaml(calibration_path)
    if profile.get("robot_model") != active.get("product"):
        raise ValueError("active robot profile does not match configs/active.yaml")
    profile["_active"] = active
    profile["_calibration"] = calibration
    profile["_profile_path"] = str(profile_path)
    return profile


def joint_config(motor_id: int) -> dict:
    profile = active_profile()
    try:
        joint = next(
            item for item in profile.get("joints", ())
            if int(item.get("motor_id", -1)) == int(motor_id)
        )
    except StopIteration as error:
        raise KeyError(f"unknown motor ID {motor_id}") from error
    result = deepcopy(joint)
    result["model"] = result["motor_model"]
    result["protocol"] = profile.get("protocol", "unknown")
    calibration = profile["_calibration"].get("joints", {}).get(
        result["joint_name"], {}
    )
    result["direction"] = int(calibration.get("direction", 1))
    result["zero_offset"] = float(calibration.get("zero_offset_rad", 0.0))
    return result


def controller_config(name: str) -> dict:
    """Return one controller selected by configs/active.yaml.

    Web controls must consume the same controller facts as commissioning and
    the runtime generator; keeping a second set of MIT gains in JavaScript
    would silently diverge after tuning.
    """
    profile = active_profile()
    controllers = profile["_active"].get("controllers", {})
    path = controllers.get(name)
    if not path:
        raise KeyError(f"active controller is not configured: {name}")
    return deepcopy(_yaml((REPOSITORY_ROOT / str(path)).resolve()))

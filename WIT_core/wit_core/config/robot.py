"""Load the active robot product and calibration profiles."""

from __future__ import annotations

from copy import deepcopy
from functools import lru_cache
from importlib.resources import files
import os
from pathlib import Path
from typing import Any

import yaml


TRANSPORTS = {"DM_native": "DM_USB2CAN_SERIAL", "HIGH_TORQUE_native": "high_torque_sdk_serial"}


def _profile_path(env_name: str, source: str, packaged: str) -> Path:
    override = os.environ.get(env_name)
    if override:
        return Path(override).expanduser().resolve()
    monorepo = Path(__file__).resolve().parents[3]
    active = monorepo / "configs/active.yaml"
    if active.is_file():
        key = {"WIT_ROBOT_PROFILE": "robot_profile", "WIT_CALIBRATION_PROFILE": "calibration"}[env_name]
        return (monorepo / yaml.safe_load(active.read_text(encoding="utf-8"))[key]).resolve(strict=True)
    candidate = monorepo / source
    if candidate.is_file():
        return candidate
    return Path(str(files("wit_core.config").joinpath(packaged)))


def _default_profile_path() -> Path:
    return _profile_path(
        "WIT_ROBOT_PROFILE",
        "configs/robots/Wit_Rebot_DM_v1.yaml",
        "Wit_Rebot_DM_v1.yaml",
    )


def _default_calibration_path() -> Path:
    return _profile_path(
        "WIT_CALIBRATION_PROFILE",
        "configs/calibrations/Wit_Rebot_DM_arm.yaml",
        "Wit_Rebot_DM_arm.yaml",
    )


def load_calibration_profile(
    path: str | os.PathLike[str] | None = None,
) -> dict[str, Any]:
    profile_path = (
        Path(path).expanduser().resolve() if path else _default_calibration_path()
    )
    return _load_calibration(profile_path, profile_path.stat().st_mtime_ns)


@lru_cache(maxsize=4)
def _load_calibration(profile_path, revision):
    profile = yaml.safe_load(profile_path.read_text(encoding="utf-8"))
    if not isinstance(profile, dict) or not isinstance(profile.get("joints"), dict):
        raise ValueError("calibration profile must contain a joints mapping")
    for name, values in profile["joints"].items():
        if not isinstance(values, dict):
            raise ValueError(f"calibration for {name} must be a mapping")
        if int(values.get("direction", 0)) not in (-1, 1):
            raise ValueError(f"calibration direction for {name} must be -1 or 1")
        float(values["zero_offset_rad"])
    profile["_profile_path"] = str(profile_path)
    return profile


def load_robot_profile(path: str | os.PathLike[str] | None = None) -> dict[str, Any]:
    profile_path = Path(path).expanduser().resolve() if path else _default_profile_path()
    return _load_robot(profile_path, profile_path.stat().st_mtime_ns)


@lru_cache(maxsize=4)
def _load_robot(profile_path, revision):
    profile = yaml.safe_load(profile_path.read_text(encoding="utf-8"))
    if not isinstance(profile, dict):
        raise ValueError("robot profile must be a YAML mapping")
    if profile.get("protocol") not in TRANSPORTS:
        raise ValueError("unsupported robot protocol")
    description = profile.get("description")
    if not isinstance(description, dict) or not description.get("urdf"):
        raise ValueError("robot profile must define description.urdf")
    models = profile.get("motor_models")
    joints = profile.get("joints")
    if not isinstance(models, dict) or not models:
        raise ValueError("robot profile must define motor_models")
    if not isinstance(joints, list) or len(joints) != 7:
        raise ValueError("robot profile must contain exactly seven joints")
    by_id: dict[int, dict[str, Any]] = {}
    for item in joints:
        if not isinstance(item, dict):
            raise ValueError("every joint must be a YAML mapping")
        motor_id = int(item["motor_id"])
        if motor_id in by_id:
            raise ValueError(f"duplicate motor_id {motor_id}")
        model_name = str(item["motor_model"])
        if model_name not in models:
            raise ValueError(f"J{motor_id} references unknown motor_model {model_name!r}")
        limits = item.get("wire_limits")
        if not isinstance(limits, dict) or any(
            float(limits.get(key, 0.0)) <= 0.0
            for key in ("position_abs_max", "velocity_abs_max", "torque_abs_max")
        ):
            raise ValueError(f"J{motor_id} has invalid wire_limits")
        by_id[motor_id] = item
    if set(by_id) != set(range(1, 8)):
        raise ValueError("motor IDs must be exactly 1 through 7")
    profile["_joints_by_id"] = by_id
    profile["_profile_path"] = str(profile_path)
    return profile


def joint_config(motor_id: int) -> dict[str, Any]:
    """Return the resolved product view used by the Web client."""
    profile = load_robot_profile()
    item = profile["_joints_by_id"].get(int(motor_id))
    if item is None:
        raise KeyError(f"unknown motor ID {motor_id}")
    result = deepcopy(item)
    result["model"] = result["motor_model"]
    result["protocol"] = profile["protocol"]
    result["transport"] = TRANSPORTS[profile["protocol"]]
    result["sdk_model"] = result.get("compatibility_profile", "")
    instance = load_calibration_profile()
    if instance["profile"] != profile["robot_model"]:
        raise ValueError("calibration and product do not match")
    calibration = instance["joints"].get(result["joint_name"])
    if not isinstance(calibration, dict):
        raise ValueError(f"calibration for {result['joint_name']} is invalid")
    result["direction"] = int(calibration["direction"])
    result["zero_offset"] = float(calibration["zero_offset_rad"])
    return result


# Legacy import constants describe the product selected at process start.
PROTOCOL_NAME = load_robot_profile()["protocol"]
TRANSPORT_NAME = TRANSPORTS[PROTOCOL_NAME]

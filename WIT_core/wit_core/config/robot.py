"""Load and validate the single WIT robot and controller profiles."""

from __future__ import annotations

from copy import deepcopy
from functools import lru_cache
from importlib.resources import files
import os
from pathlib import Path
from typing import Any

import yaml


PROTOCOL_NAME = "WIT_compatible"
TRANSPORT_NAME = "DM_USB2CAN_SERIAL"


def _default_profile_path() -> Path:
    override = os.environ.get("WIT_ROBOT_PROFILE")
    if override:
        return Path(override).expanduser().resolve()
    monorepo = Path(__file__).resolve().parents[3]
    source_profile = monorepo / "configs/robots/wit_rebot_v1.yaml"
    if source_profile.is_file():
        return source_profile
    # PyInstaller copies the canonical source profile here at package time.
    return Path(str(files("wit_core.config").joinpath("wit_rebot_v1.yaml")))


def _default_motor_defaults_path() -> Path:
    override = os.environ.get("WIT_MOTOR_DEFAULTS")
    if override:
        return Path(override).expanduser().resolve()
    monorepo = Path(__file__).resolve().parents[3]
    source_profile = monorepo / "configs/controllers/motor_defaults.yaml"
    if source_profile.is_file():
        return source_profile
    return Path(str(files("wit_core.config").joinpath("motor_defaults.yaml")))


def _default_calibration_path() -> Path:
    override = os.environ.get("WIT_CALIBRATION_PROFILE")
    if override:
        return Path(override).expanduser().resolve()
    monorepo = Path(__file__).resolve().parents[3]
    source_profile = monorepo / "configs/calibrations/development_arm.yaml"
    if source_profile.is_file():
        return source_profile
    return Path(str(files("wit_core.config").joinpath("development_arm.yaml")))


@lru_cache(maxsize=4)
def load_calibration_profile(
    path: str | os.PathLike[str] | None = None,
) -> dict[str, Any]:
    """Load one robot instance's direction and zero-offset calibration."""
    profile_path = (
        Path(path).expanduser().resolve() if path else _default_calibration_path()
    )
    with profile_path.open("r", encoding="utf-8") as stream:
        profile = yaml.safe_load(stream)
    if not isinstance(profile, dict) or not isinstance(profile.get("joints"), dict):
        raise ValueError("WIT calibration profile must contain a joints mapping")
    for name, values in profile["joints"].items():
        if not isinstance(values, dict):
            raise ValueError(f"calibration for {name} must be a mapping")
        if int(values.get("direction", 0)) not in (-1, 1):
            raise ValueError(f"calibration direction for {name} must be -1 or 1")
        float(values["zero_offset_rad"])
    profile["_profile_path"] = str(profile_path)
    return profile


@lru_cache(maxsize=4)
def load_motor_defaults(
    path: str | os.PathLike[str] | None = None,
) -> dict[str, Any]:
    """Load non-authoritative, user-facing controller starting values."""
    profile_path = (
        Path(path).expanduser().resolve() if path else _default_motor_defaults_path()
    )
    with profile_path.open("r", encoding="utf-8") as stream:
        profile = yaml.safe_load(stream)
    if not isinstance(profile, dict) or not isinstance(profile.get("joints"), dict):
        raise ValueError("WIT motor defaults must contain a joints mapping")
    profile["_profile_path"] = str(profile_path)
    return profile


@lru_cache(maxsize=4)
def load_robot_profile(path: str | os.PathLike[str] | None = None) -> dict[str, Any]:
    """Load a product profile and reject ambiguous motor/protocol mappings."""
    profile_path = Path(path).expanduser().resolve() if path else _default_profile_path()
    with profile_path.open("r", encoding="utf-8") as stream:
        profile = yaml.safe_load(stream)
    if not isinstance(profile, dict):
        raise ValueError("WIT robot profile must be a YAML mapping")
    if profile.get("protocol") != PROTOCOL_NAME:
        raise ValueError(f"protocol must be {PROTOCOL_NAME!r}")

    motor_models = profile.get("motor_models")
    if not isinstance(motor_models, dict) or not motor_models:
        raise ValueError("WIT robot profile must define motor_models")

    description = profile.get("description")
    if not isinstance(description, dict) or not description.get("urdf"):
        raise ValueError("WIT robot profile must define description.urdf")

    joints = profile.get("joints")
    if not isinstance(joints, list) or len(joints) != 7:
        raise ValueError("WIT robot profile must contain exactly seven joints")
    by_id: dict[int, dict[str, Any]] = {}
    for item in joints:
        if not isinstance(item, dict):
            raise ValueError("every WIT joint must be a YAML mapping")
        motor_id = int(item["motor_id"])
        if motor_id in by_id:
            raise ValueError(f"duplicate WIT motor_id {motor_id}")
        model_name = item.get("motor_model")
        model = motor_models.get(model_name)
        if not isinstance(model, dict):
            raise ValueError(f"J{motor_id} references unknown motor_model {model_name!r}")
        if item.get("joint_name") not in model.get("assignment", []):
            raise ValueError(
                f"J{motor_id} is not assigned to motor_model {model_name!r}"
            )
        if item.get("protocol", profile["protocol"]) != PROTOCOL_NAME:
            raise ValueError(f"J{motor_id} protocol does not match the arm")
        wire_limits = item.get("wire_limits")
        if not isinstance(wire_limits, dict) or any(
            float(wire_limits.get(name, 0.0)) <= 0.0
            for name in (
                "position_abs_max",
                "velocity_abs_max",
                "torque_abs_max",
            )
        ):
            raise ValueError(f"J{motor_id} has invalid wire_limits")
        by_id[motor_id] = item
    if set(by_id) != set(range(1, 8)):
        raise ValueError("WIT motor IDs must be exactly 1 through 7")
    profile["_joints_by_id"] = by_id
    profile["_profile_path"] = str(profile_path)
    return profile


def joint_config(motor_id: int) -> dict[str, Any]:
    """Return a resolved Web view without duplicating product facts."""
    profile = load_robot_profile()
    item = profile["_joints_by_id"].get(int(motor_id))
    if item is None:
        raise KeyError(f"unknown WIT motor ID {motor_id}")
    result = deepcopy(item)
    result["model"] = result["motor_model"]
    result["protocol"] = profile["protocol"]
    result["transport"] = TRANSPORT_NAME
    # Kept only while the legacy MotorBridge compatibility path exists.
    result["sdk_model"] = result.get("compatibility_profile", "")
    calibration = load_calibration_profile().get("joints", {}).get(
        result["joint_name"], {}
    )
    if not isinstance(calibration, dict):
        raise ValueError(f"calibration for {result['joint_name']} is invalid")
    result["direction"] = int(calibration["direction"])
    result["zero_offset"] = float(calibration["zero_offset_rad"])
    defaults = load_motor_defaults().get("joints", {}).get(
        result["joint_name"], {}
    )
    if not isinstance(defaults, dict):
        raise ValueError(f"controller defaults for {result['joint_name']} are invalid")
    result.update(deepcopy(defaults))
    return result

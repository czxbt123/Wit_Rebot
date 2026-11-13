"""Convert WIT seven-motor angles to the eight-coordinate URDF model.

J1--J6 map one-to-one to the six arm joints.  The physical J7 gripper motor
drives both prismatic fingers, so it must never be treated as model q[6].
"""

from collections.abc import Mapping, Sequence

import numpy as np
import pinocchio as pin

from wit_pinocchio.kinematics.robot_model import (
    get_robot_profile,
    load_robot_model,
)


def _mapping(config: Mapping | None) -> tuple[Mapping, Mapping]:
    cfg = get_robot_profile() if config is None else config
    description = cfg.get("description")
    if not isinstance(description, Mapping):
        raise ValueError("Robot profile has no description mapping")
    gripper = description.get("gripper_mapping")
    if not isinstance(gripper, Mapping):
        raise ValueError("Robot description has no gripper_mapping")
    return cfg, gripper


def _finite_scalar(value: float, label: str) -> float:
    result = float(value)
    if not np.isfinite(result):
        raise ValueError(f"{label} must be finite")
    return result


def _interpolate(value: float, in_closed: float, in_open: float,
                 out_closed: float, out_open: float, label: str) -> float:
    low, high = sorted((in_closed, in_open))
    if value < low - 1e-9 or value > high + 1e-9:
        raise ValueError(f"{label} {value:.6f} is outside [{low:.6f}, {high:.6f}]")
    if np.isclose(in_open, in_closed):
        raise ValueError(f"{label} mapping has identical open and closed values")
    alpha = (value - in_closed) / (in_open - in_closed)
    return out_closed + alpha * (out_open - out_closed)


def gripper_motor_to_model_positions(
    motor_angle: float,
    config: Mapping | None = None,
) -> dict[str, float]:
    """Map WIT J7 radians to the two URDF finger positions in metres."""
    _, gripper = _mapping(config)
    angle = _finite_scalar(motor_angle, "gripper motor angle")
    motor_closed = _finite_scalar(gripper["motor_closed"], "motor_closed")
    motor_open = _finite_scalar(gripper["motor_open"], "motor_open")
    positions: dict[str, float] = {}
    for side in ("left", "right"):
        side_cfg = gripper.get(side)
        if not isinstance(side_cfg, Mapping):
            raise ValueError(f"gripper_mapping.{side} is missing")
        name = str(side_cfg["joint"])
        positions[name] = _interpolate(
            angle,
            motor_closed,
            motor_open,
            _finite_scalar(side_cfg["closed"], f"{side}.closed"),
            _finite_scalar(side_cfg["open"], f"{side}.open"),
            "gripper motor angle",
        )
    return positions


def model_gripper_to_motor_angle(
    finger_position: float,
    config: Mapping | None = None,
) -> float:
    """Map the URDF left-finger position in metres back to WIT J7 radians."""
    _, gripper = _mapping(config)
    left = gripper.get("left")
    if not isinstance(left, Mapping):
        raise ValueError("gripper_mapping.left is missing")
    position = _finite_scalar(finger_position, "left finger position")
    return _interpolate(
        position,
        _finite_scalar(left["closed"], "left.closed"),
        _finite_scalar(left["open"], "left.open"),
        _finite_scalar(gripper["motor_closed"], "motor_closed"),
        _finite_scalar(gripper["motor_open"], "motor_open"),
        "left finger position",
    )


def _set_model_joint(model: pin.Model, q: np.ndarray, name: str,
                     value: float) -> None:
    joint_id = model.getJointId(name)
    if joint_id == 0 or model.names[joint_id] != name:
        raise ValueError(f"URDF model has no joint named {name!r}")
    joint = model.joints[joint_id]
    if joint.nq != 1:
        raise ValueError(f"Joint {name!r} is not a scalar joint")
    index = joint.idx_q
    lower = float(model.lowerPositionLimit[index])
    upper = float(model.upperPositionLimit[index])
    if value < lower - 1e-9 or value > upper + 1e-9:
        raise ValueError(
            f"Joint {name!r} value {value:.6f} is outside "
            f"URDF limit [{lower:.6f}, {upper:.6f}]"
        )
    q[index] = value


def motor_positions_to_model_q(
    motor_positions: Sequence[float],
    model: pin.Model | None = None,
    config: Mapping | None = None,
) -> np.ndarray:
    """Convert WIT J1--J6 or J1--J7 radians into a Pinocchio q vector.

    Six values leave the gripper at its URDF neutral (closed) position.  A
    seventh value is converted to the two finger translations.
    """
    cfg, _ = _mapping(config)
    model = load_robot_model() if model is None else model
    description = cfg.get("description", {})
    arm_names = list(description.get("arm_joint_names", []))
    if not arm_names:
        raise ValueError("Robot description has no arm_joint_names")

    values = np.asarray(motor_positions, dtype=float)
    if values.ndim != 1 or len(values) not in (len(arm_names), len(arm_names) + 1):
        raise ValueError(
            f"Expected {len(arm_names)} arm angles or {len(arm_names) + 1} "
            f"angles including gripper, got shape {values.shape}"
        )
    if not np.all(np.isfinite(values)):
        raise ValueError("All motor positions must be finite")

    q = pin.neutral(model)
    for name, value in zip(arm_names, values[:len(arm_names)]):
        _set_model_joint(model, q, str(name), float(value))

    if len(values) == len(arm_names) + 1:
        for name, value in gripper_motor_to_model_positions(values[-1], cfg).items():
            _set_model_joint(model, q, name, value)
    return q

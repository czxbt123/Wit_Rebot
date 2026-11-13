#!/usr/bin/env python3
"""Generate the C++ runtime profile from canonical YAML configuration."""

from __future__ import annotations

import argparse
from pathlib import Path
from typing import Any

import yaml


def load_yaml(path: Path) -> dict[str, Any]:
    data = yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise ValueError(f"{path} must contain a YAML mapping")
    return data


def number(value: Any) -> str:
    rendered = repr(float(value))
    return rendered if any(char in rendered for char in ".eE") else rendered + ".0"


def numeric_vector(data: dict[str, Any], key: str, count: int) -> list[float]:
    values = data.get(key)
    if not isinstance(values, list) or len(values) != count:
        raise ValueError(f"{key} must contain exactly {count} values")
    return [float(value) for value in values]


def cpp_vector(values: list[float]) -> str:
    return "{" + ", ".join(number(value) for value in values) + "}"


def generate(
    robot: dict[str, Any],
    calibration: dict[str, Any],
    gravity: dict[str, Any],
    safety_cfg: dict[str, Any],
    deployment: dict[str, Any],
) -> str:
    joints = robot.get("joints")
    description = robot.get("description")
    if not isinstance(joints, list) or len(joints) != 7:
        raise ValueError("robot profile must contain seven joints")
    if not isinstance(description, dict):
        raise ValueError("robot profile must contain description")
    arm_names = description.get("arm_joint_names")
    if not isinstance(arm_names, list) or len(arm_names) != 6:
        raise ValueError("description.arm_joint_names must contain six names")

    by_name = {str(joint["joint_name"]): joint for joint in joints}
    if set(arm_names) - set(by_name):
        raise ValueError("arm_joint_names references an unknown joint")

    calibration_joints = calibration.get("joints")
    if calibration.get("profile") != robot.get("robot_model"):
        raise ValueError("calibration profile does not match robot_model")
    if not isinstance(calibration_joints, dict) or set(calibration_joints) != set(by_name):
        raise ValueError("calibration.joints must match every robot joint exactly")

    runtime = deployment.get("runtime")
    if not isinstance(runtime, dict):
        raise ValueError("deployment must contain a runtime mapping")
    device = str(runtime["device"])
    log_root = str(runtime["log_root"])
    baud = int(runtime["baud"])
    transport = runtime.get("transport", {})
    if not isinstance(transport, dict):
        raise ValueError("runtime.transport must be a mapping")
    transport_type = str(transport.get("type", "wit_usb2can_serial"))
    if transport_type != "wit_usb2can_serial":
        raise ValueError("runtime.transport.type is not supported")
    control_rate = float(runtime["control_rate_hz"])
    commissioning_rate = float(runtime["commissioning_rate_hz"])
    if baud <= 0 or control_rate <= 0 or commissioning_rate <= 0:
        raise ValueError("deployment baud and rates must be positive")

    enable_order = robot.get("arm_enable_order")
    if not isinstance(enable_order, list) or sorted(enable_order) != [1, 2, 3, 4, 5, 6]:
        raise ValueError("arm_enable_order must be a permutation of J1..J6")

    driver_temp = number(safety_cfg["driver_temperature_limit_c"])
    motor_temp = number(safety_cfg["motor_temperature_limit_c"])
    hard_speed = number(safety_cfg["hard_speed_limit_rad_s"])
    default_tolerance = float(safety_cfg["position_limit_tolerance_rad"])
    overrides = safety_cfg.get("joint_overrides", {})

    profile_lines: list[str] = []
    for joint in sorted(joints, key=lambda item: int(item["motor_id"])):
        name = str(joint["joint_name"])
        limits = joint.get("wire_limits")
        if not isinstance(limits, dict):
            raise ValueError(f"{name}.wire_limits must be a mapping")
        tolerance = default_tolerance
        override = overrides.get(name, {}) if isinstance(overrides, dict) else {}
        if isinstance(override, dict):
            tolerance = float(
                override.get("position_limit_tolerance_rad", tolerance)
            )
        joint_calibration = calibration_joints[name]
        if not isinstance(joint_calibration, dict):
            raise ValueError(f"calibration for {name} must be a mapping")
        direction = int(joint_calibration["direction"])
        if direction not in (-1, 1):
            raise ValueError(f"calibration direction for {name} must be -1 or 1")
        zero_offset = float(joint_calibration["zero_offset_rad"])
        profile_lines.append(
            "      {"
            f"{int(joint['motor_id'])}, \"{name}\", \"{joint['motor_model']}\", "
            f"{direction}, {number(zero_offset)}, "
            "{"
            f"{number(limits['position_abs_max'])}, "
            f"{number(limits['velocity_abs_max'])}, "
            f"{number(limits['torque_abs_max'])}"
            "}, "
            f"safety({number(joint['position_min'])}, "
            f"{number(joint['position_max'])}, {number(tolerance)})"
            "},"
        )

    kp = numeric_vector(gravity, "kp", 6)
    kd = numeric_vector(gravity, "kd", 6)
    scales = numeric_vector(gravity, "tau_scale", 6)
    torque_limits = numeric_vector(gravity, "torque_limit_nm", 6)
    j4_index = arm_names.index("joint4")

    return f'''// Generated by WIT_runtime/tools/generate_wit_profile.py.
// Source of truth: configs/robots and configs/controllers. Do not edit.

#include "wit/runtime/wit_profile.hpp"

namespace wit::runtime {{
namespace {{

constexpr double kDriverTemperatureLimitC = {driver_temp};
constexpr double kMotorTemperatureLimitC = {motor_temp};
constexpr double kHardSpeedLimitRadS = {hard_speed};

JointSafetyLimit safety(
    double lower, double upper, double position_tolerance_rad) {{
  return JointSafetyLimit{{lower, upper, kHardSpeedLimitRadS,
                          kDriverTemperatureLimitC,
                          kMotorTemperatureLimitC,
                          position_tolerance_rad}};
}}

}}  // namespace

const std::vector<WitJointProfile>& witAllJointProfiles() {{
  static const std::vector<WitJointProfile> profiles{{
{chr(10).join(profile_lines)}
  }};
  return profiles;
}}

std::vector<WitJointProfile> witArmJointProfiles() {{
  const auto& all = witAllJointProfiles();
  return {{all.begin(), all.begin() + 6}};
}}

std::vector<std::uint8_t> witArmMotorIds() {{
  return {{{", ".join(str(int(by_name[name]['motor_id'])) for name in arm_names)}}};
}}

std::vector<std::uint8_t> witArmEnableOrder() {{
  return {{{", ".join(str(int(value)) for value in enable_order)}}};
}}

wit::control::GravityClosedLoopConfig witGravityControllerConfig() {{
  wit::control::GravityClosedLoopConfig config;
  config.kp = {cpp_vector(kp)};
  config.kd = {cpp_vector(kd)};
  config.target_scales = {cpp_vector(scales)};
  config.torque_limits = {cpp_vector(torque_limits)};
  config.j4_index = {j4_index};
  config.target_j4_bias_nm = {number(gravity['j4_torque_bias_nm'])};
  return config;
}}

WitDeploymentProfile witDeploymentProfile() {{
  return {{"{transport_type}", "{device}", {baud}, {number(control_rate)},
           {number(commissioning_rate)}, "{log_root}"}};
}}

}}  // namespace wit::runtime
'''


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument("--robot", type=Path, required=True)
    parser.add_argument("--calibration", type=Path, required=True)
    parser.add_argument("--gravity", type=Path, required=True)
    parser.add_argument("--safety", type=Path, required=True)
    parser.add_argument("--deployment", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    output = generate(
        load_yaml(args.robot),
        load_yaml(args.calibration),
        load_yaml(args.gravity),
        load_yaml(args.safety),
        load_yaml(args.deployment),
    )
    args.output.parent.mkdir(parents=True, exist_ok=True)
    if not args.output.exists() or args.output.read_text(encoding="utf-8") != output:
        args.output.write_text(output, encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

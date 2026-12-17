#!/usr/bin/env python3
"""Generate the C++ runtime profile from canonical YAML configuration."""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Any

import yaml


# Deployment transports are product choices.  Keep this validation here so a
# misspelled transport cannot silently fall back to a different hardware path.
SUPPORTED_TRANSPORT_TYPES = {
    "dm_usb2can_serial",
    "high_torque_sdk_serial",
}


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
    mit: dict[str, Any],
    posvel: dict[str, Any],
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

    gripper = description.get("gripper_mapping")
    if not isinstance(gripper, dict) or gripper.get("motor_joint") not in by_name:
        raise ValueError("gripper_mapping must name the configured gripper")
    gripper_joint = by_name[gripper["motor_joint"]]
    gripper_closed = float(gripper["motor_closed"])
    gripper_open = float(gripper["motor_open"])
    if (
        gripper_joint["motor_id"] != 7
        or gripper_closed == gripper_open
        or not all(
            float(gripper_joint["position_min"])
            <= position
            <= float(gripper_joint["position_max"])
            for position in (gripper_closed, gripper_open)
        )
    ):
        raise ValueError("gripper_mapping endpoints must be distinct and inside J7 limits")

    calibration_joints = calibration.get("joints")
    if not isinstance(robot.get("robot_model"), str) or not robot["robot_model"].strip():
        raise ValueError("robot_model must be a non-empty string")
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
    transport_type = str(transport.get("type", "dm_usb2can_serial"))
    if transport_type not in SUPPORTED_TRANSPORT_TYPES:
        raise ValueError(
            "runtime.transport.type is not supported: " + transport_type
        )
    vendor_config = str(transport.get("vendor_config", ""))
    if transport_type == "high_torque_sdk_serial" and not vendor_config:
        raise ValueError(
            "high_torque_sdk_serial requires runtime.transport.vendor_config"
        )
    control_rate = float(runtime["control_rate_hz"])
    commissioning_rate = float(runtime["commissioning_rate_hz"])
    feedback_timeout_ms = int(runtime.get("feedback_timeout_ms", 50))
    if (
        baud <= 0
        or control_rate <= 0
        or commissioning_rate <= 0
        or feedback_timeout_ms <= 0
    ):
        raise ValueError("deployment baud, rates and feedback timeout must be positive")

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
        command_velocity_max = float(joint["velocity_max"])
        if not math.isfinite(command_velocity_max) or command_velocity_max <= 0.0:
            raise ValueError(f"{name}.velocity_max must be positive")
        if command_velocity_max > float(limits["velocity_abs_max"]):
            raise ValueError(
                f"{name}.velocity_max exceeds its wire velocity limit"
            )
        profile_lines.append(
            "      {"
            f"{int(joint['motor_id'])}, {int(joint['feedback_id'])}, "
            f"\"{name}\", \"{joint['motor_model']}\", "
            f"{direction}, {number(zero_offset)}, "
            "{"
            f"{number(limits['position_abs_max'])}, "
            f"{number(limits['velocity_abs_max'])}, "
            f"{number(limits['torque_abs_max'])}"
            "}, "
            f"safety({number(joint['position_min'])}, "
            f"{number(joint['position_max'])}, {number(tolerance)}, "
            f"{number(command_velocity_max)})"
            "},"
        )

    if gravity.get("profile") != robot.get("robot_model"):
        raise ValueError("gravity profile does not match robot_model")
    if safety_cfg.get("profile") != robot.get("robot_model"):
        raise ValueError("safety profile does not match robot_model")

    kp = numeric_vector(gravity, "kp", 6)
    kd = numeric_vector(gravity, "kd", 6)
    scales = numeric_vector(gravity, "tau_scale", 6)
    torque_limits = numeric_vector(gravity, "torque_limit_nm", 6)
    gravity_preload = gravity.get("preload_full_gravity", False)
    if not isinstance(gravity_preload, bool):
        raise ValueError("gravity preload_full_gravity must be a boolean")
    gravity_startup_ramp_s = float(gravity.get("startup_ramp_s", 2.0))
    if not math.isfinite(gravity_startup_ramp_s) or gravity_startup_ramp_s <= 0.0:
        raise ValueError("gravity startup_ramp_s must be a finite positive number")
    gravity_j4_auto_lock = gravity.get("j4_auto_lock", True)
    if not isinstance(gravity_j4_auto_lock, bool):
        raise ValueError("gravity j4_auto_lock must be a boolean")
    j4_index = arm_names.index("joint4")
    mit_kp = numeric_vector(mit, "kp", 6)
    mit_kd = numeric_vector(mit, "kd", 6)
    mit_scales = numeric_vector(mit, "tau_scale", 6)
    mit_pd_execution = str(mit.get("pd_execution", "drive_side"))
    if mit_pd_execution not in {"drive_side", "host_side"}:
        raise ValueError(
            "MIT pd_execution must be drive_side or host_side"
        )
    mit_negative_bias = numeric_vector(
        mit, "negative_direction_bias_nm", 6
    )
    mit_positive_bias = numeric_vector(
        mit, "positive_direction_bias_nm", 6
    )
    mit_direction_deadband = float(
        mit["direction_velocity_deadband_rad_s"]
    )
    mit_bias_ramp = float(mit["bias_ramp_nm_per_s"])
    mit_hold_integral_ki = numeric_vector(
        mit, "hold_integral_ki_nm_per_rad_s", 6
    )
    mit_hold_integral_limit = numeric_vector(
        mit, "hold_integral_limit_nm", 6
    )
    mit_hold_error_deadband = float(
        mit["hold_integral_error_deadband_rad"]
    )
    mit_hold_velocity_threshold = float(
        mit["hold_integral_velocity_threshold_rad_s"]
    )
    mit_hold_integral_decay = float(
        mit["hold_integral_decay_nm_per_s"]
    )
    mit_positive_breakaway_peak = numeric_vector(
        mit, "positive_breakaway_peak_nm", 6
    )
    mit_positive_breakaway_error_threshold = float(
        mit["positive_breakaway_error_threshold_rad"]
    )
    mit_positive_breakaway_velocity_threshold = float(
        mit["positive_breakaway_velocity_threshold_rad_s"]
    )
    mit_positive_breakaway_ramp = float(
        mit["positive_breakaway_ramp_s"]
    )
    mit_positive_breakaway_max_duration = float(
        mit["positive_breakaway_max_duration_s"]
    )
    if mit.get("profile") != robot.get("robot_model"):
        raise ValueError("MIT profile does not match robot_model")
    if (
        mit_direction_deadband < 0.0
        or mit_bias_ramp <= 0.0
        or mit_hold_error_deadband < 0.0
        or mit_hold_velocity_threshold < 0.0
        or mit_hold_integral_decay <= 0.0
        or mit_positive_breakaway_error_threshold < 0.0
        or mit_positive_breakaway_velocity_threshold < 0.0
        or mit_positive_breakaway_ramp <= 0.0
        or mit_positive_breakaway_max_duration <= 0.0
        or any(value < 0.0 for value in mit_hold_integral_ki)
        or any(value < 0.0 for value in mit_hold_integral_limit)
        or any(
            value < 0.0 or value > 28.0
            for value in mit_positive_breakaway_peak
        )
    ):
        raise ValueError("MIT direction/hold compensation is invalid")

    posvel_bias = numeric_vector(posvel, "position_bias_rad", 6)
    posvel_fade_start = numeric_vector(
        posvel, "fade_start_abs_position_rad", 6
    )
    posvel_fade_full = numeric_vector(
        posvel, "fade_full_abs_position_rad", 6
    )
    gravity_position_ff = posvel.get("gravity_position_feedforward", {})
    if not isinstance(gravity_position_ff, dict):
        raise ValueError("POS_VEL gravity_position_feedforward must be a mapping")
    gravity_position_ff_enabled = bool(gravity_position_ff.get("enabled", False))
    if gravity_position_ff_enabled:
        posvel_gravity_compliance = numeric_vector(
            gravity_position_ff, "compliance_rad_per_nm", 6
        )
        posvel_gravity_limit = numeric_vector(
            gravity_position_ff, "maximum_offset_rad", 6
        )
    else:
        posvel_gravity_compliance = [0.0] * 6
        posvel_gravity_limit = [0.0] * 6
    continuous_tracking = posvel.get("continuous_tracking_compensation", {})
    if not isinstance(continuous_tracking, dict):
        raise ValueError(
            "POS_VEL continuous_tracking_compensation must be a mapping"
        )
    continuous_tracking_enabled = bool(
        continuous_tracking.get("enabled", False)
    )
    continuous_tracking_motor_ids = [
        int(value) for value in continuous_tracking.get("motor_ids", [])
    ]
    continuous_tracking_rate = float(
        continuous_tracking.get("rate_hz", 200.0)
    )
    continuous_tracking_gain = float(
        continuous_tracking.get("gain", 0.01)
    )
    continuous_tracking_step = float(
        continuous_tracking.get("maximum_step_rad", 0.0001)
    )
    continuous_tracking_streamed_step = float(
        continuous_tracking.get("streamed_maximum_step_rad", continuous_tracking_step)
    )
    continuous_tracking_total = float(
        continuous_tracking.get("maximum_total_rad", 0.1)
    )
    continuous_tracking_deadbands = numeric_vector(
        continuous_tracking,
        "correction_deadband_rad",
        6,
    ) if continuous_tracking_enabled else [0.0] * 6
    continuous_tracking_delay = float(
        continuous_tracking.get("delay_s", 0.0)
    )
    continuous_tracking_start_fraction = float(
        continuous_tracking.get("start_fraction", 0.0)
    )
    continuous_tracking_velocity_gate = float(
        continuous_tracking.get("velocity_gate_rad_s", 0.05)
    )
    if (
        continuous_tracking_rate <= 0.0
        or continuous_tracking_gain <= 0.0
        or continuous_tracking_gain > 1.0
        or continuous_tracking_step <= 0.0
        or not math.isfinite(continuous_tracking_streamed_step)
        or continuous_tracking_streamed_step <= 0.0
        or continuous_tracking_total <= 0.0
        or continuous_tracking_step > continuous_tracking_total
        or continuous_tracking_streamed_step > continuous_tracking_total
        or continuous_tracking_delay < 0.0
        or continuous_tracking_start_fraction < 0.0
        or continuous_tracking_start_fraction > 1.0
        or continuous_tracking_velocity_gate < 0.0
        or any(value < 0.0 for value in continuous_tracking_deadbands)
        or any(value < 1 or value > 6 for value in continuous_tracking_motor_ids)
        or len(set(continuous_tracking_motor_ids)) != len(continuous_tracking_motor_ids)
    ):
        raise ValueError("POS_VEL continuous tracking compensation is invalid")
    streamed_velocity = posvel.get("streamed_velocity_feedforward", {})
    if not isinstance(streamed_velocity, dict):
        raise ValueError("POS_VEL streamed_velocity_feedforward must be a mapping")
    streamed_positive_lead = numeric_vector(
        streamed_velocity, "positive_lead_s", 6
    ) if streamed_velocity else [0.0] * 6
    streamed_negative_lead = numeric_vector(
        streamed_velocity, "negative_lead_s", 6
    ) if streamed_velocity else [0.0] * 6
    streamed_velocity_offset = numeric_vector(
        streamed_velocity, "maximum_offset_rad", 6
    ) if streamed_velocity else [0.0] * 6
    streamed_velocity_filter = float(streamed_velocity.get("filter_time_constant_s", 0.035))
    if (
        not math.isfinite(streamed_velocity_filter) or streamed_velocity_filter <= 0.0
        or any(not math.isfinite(value) or value < 0.0 for value in (
            streamed_positive_lead + streamed_negative_lead + streamed_velocity_offset
        ))
    ):
        raise ValueError("POS_VEL streamed velocity feedforward is invalid")
    adaptive_timing = posvel.get("adaptive_trajectory_timing", {})
    if not isinstance(adaptive_timing, dict):
        raise ValueError("POS_VEL adaptive_trajectory_timing must be a mapping")
    adaptive_timing_enabled = bool(adaptive_timing.get("enabled", False))
    adaptive_full_speed_error = float(
        adaptive_timing.get("full_speed_error_rad", 0.006)
    )
    adaptive_minimum_speed_error = float(
        adaptive_timing.get("minimum_speed_error_rad", 0.020)
    )
    adaptive_minimum_scale = float(
        adaptive_timing.get("minimum_scale", 0.30)
    )
    adaptive_scale_slew = float(
        adaptive_timing.get("scale_slew_per_s", 1.5)
    )
    adaptive_start_fraction = float(
        adaptive_timing.get("start_fraction", 0.65)
    )
    adaptive_maximum_window = float(
        adaptive_timing.get("maximum_window_rad", 0.20)
    )
    if (
        not math.isfinite(adaptive_full_speed_error)
        or not math.isfinite(adaptive_minimum_speed_error)
        or not math.isfinite(adaptive_minimum_scale)
        or not math.isfinite(adaptive_scale_slew)
        or adaptive_full_speed_error < 0.0
        or adaptive_minimum_speed_error <= adaptive_full_speed_error
        or adaptive_minimum_speed_error > 0.10
        or adaptive_minimum_scale <= 0.0
        or adaptive_minimum_scale > 1.0
        or adaptive_scale_slew <= 0.0
        or adaptive_scale_slew > 10.0
        or adaptive_start_fraction < 0.0
        or adaptive_start_fraction >= 1.0
        or adaptive_maximum_window <= 0.0
        or adaptive_maximum_window > 1.0
    ):
        raise ValueError("POS_VEL adaptive trajectory timing is invalid")
    quantized_endpoint = posvel.get("quantized_endpoint_selection", {})
    if not isinstance(quantized_endpoint, dict):
        raise ValueError("POS_VEL quantized_endpoint_selection must be a mapping")
    quantized_endpoint_enabled = bool(quantized_endpoint.get("enabled", False))
    if quantized_endpoint_enabled:
        posvel_feedback_quantum = numeric_vector(
            quantized_endpoint, "feedback_quantum_rad", 6
        )
        quantized_search_radius = int(
            quantized_endpoint.get("search_radius_counts", 1)
        )
        quantized_max_orientation = float(
            quantized_endpoint.get("maximum_orientation_error_rad", 0.01)
        )
        quantized_min_vertical = float(
            quantized_endpoint.get("minimum_vertical_error_m", -0.00005)
        )
    else:
        posvel_feedback_quantum = [0.0] * 6
        quantized_search_radius = 1
        quantized_max_orientation = 0.01
        quantized_min_vertical = -0.00005
    endpoint_vertical_guard = posvel.get("endpoint_vertical_guard", {})
    if not isinstance(endpoint_vertical_guard, dict):
        raise ValueError("POS_VEL endpoint_vertical_guard must be a mapping")
    endpoint_vertical_guard_enabled = bool(
        endpoint_vertical_guard.get("enabled", False)
    )
    endpoint_vertical_guard_clearance = float(
        endpoint_vertical_guard.get("clearance_m", 0.0)
    )
    endpoint_vertical_guard_horizon = float(
        endpoint_vertical_guard.get("prediction_horizon_s", 0.08)
    )
    endpoint_vertical_guard_landing_velocity = float(
        endpoint_vertical_guard.get("landing_velocity_limit_rad_s", 0.05)
    )
    endpoint_vertical_guard_landing_acceleration = float(
        endpoint_vertical_guard.get(
            "landing_acceleration_limit_rad_s2", 0.10
        )
    )
    endpoint_vertical_guard_landing_jerk = float(
        endpoint_vertical_guard.get("landing_jerk_limit_rad_s3", 0.50)
    )
    endpoint_vertical_guard_landing_duration = float(
        endpoint_vertical_guard.get("landing_minimum_duration_s", 0.80)
    )
    if (
        endpoint_vertical_guard_clearance < 0.0
        or endpoint_vertical_guard_clearance > 0.005
        or endpoint_vertical_guard_horizon <= 0.0
        or endpoint_vertical_guard_horizon > 0.5
        or endpoint_vertical_guard_landing_velocity <= 0.0
        or endpoint_vertical_guard_landing_velocity > 1.0
        or endpoint_vertical_guard_landing_acceleration <= 0.0
        or endpoint_vertical_guard_landing_acceleration > 2.0
        or endpoint_vertical_guard_landing_jerk <= 0.0
        or endpoint_vertical_guard_landing_jerk > 10.0
        or endpoint_vertical_guard_landing_duration <= 0.0
        or endpoint_vertical_guard_landing_duration > 5.0
    ):
        raise ValueError("POS_VEL endpoint vertical guard is invalid")
    if posvel.get("profile") != robot.get("robot_model"):
        raise ValueError("POS_VEL profile does not match robot_model")
    for bias, start, full in zip(
        posvel_bias, posvel_fade_start, posvel_fade_full
    ):
        if start < 0.0 or full < 0.0 or (bias != 0.0 and full <= start):
            raise ValueError("POS_VEL compensation profile is invalid")
    for compliance, limit in zip(
        posvel_gravity_compliance, posvel_gravity_limit
    ):
        if compliance < 0.0 or limit < 0.0 or (compliance > 0.0 and limit <= 0.0):
            raise ValueError("POS_VEL gravity position feed-forward is invalid")
    if (
        quantized_search_radius < 0
        or quantized_search_radius > 2
        or quantized_max_orientation < 0.0
        or quantized_min_vertical > 0.0
        or any(value < 0.0 for value in posvel_feedback_quantum)
    ):
        raise ValueError("POS_VEL quantized endpoint selection is invalid")

    return f'''// Generated by WIT_runtime/cmake/generate_wit_profile.py.
// Source of truth: configs/robots and configs/controllers. Do not edit.

#include "wit/runtime/wit_profile.hpp"

namespace wit::runtime {{
namespace {{

constexpr double kDriverTemperatureLimitC = {driver_temp};
constexpr double kMotorTemperatureLimitC = {motor_temp};
constexpr double kHardSpeedLimitRadS = {hard_speed};

JointSafetyLimit safety(
    double lower, double upper, double position_tolerance_rad,
    double command_velocity_max_rad_s) {{
  return JointSafetyLimit{{lower, upper, kHardSpeedLimitRadS,
                          kDriverTemperatureLimitC,
                          kMotorTemperatureLimitC,
                          position_tolerance_rad,
                          command_velocity_max_rad_s}};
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

double witGripperClosedPositionRad() {{ return {number(gripper_closed)}; }}
double witGripperOpenPositionRad() {{ return {number(gripper_open)}; }}

wit::control::GravityClosedLoopConfig witGravityControllerConfig() {{
  wit::control::GravityClosedLoopConfig config;
  config.kp = {cpp_vector(kp)};
  config.kd = {cpp_vector(kd)};
  config.target_scales = {cpp_vector(scales)};
  config.torque_limits = {cpp_vector(torque_limits)};
  config.preload_target_scales = {str(gravity_preload).lower()};
  config.scale_ramp_per_s = {number(1.0 / gravity_startup_ramp_s)};
  config.j4_index = {j4_index};
  config.target_j4_bias_nm = {number(gravity['j4_torque_bias_nm'])};
  config.j4_auto_lock = {str(gravity_j4_auto_lock).lower()};
  return config;
}}

const MitTrajectoryProfile& witMitTrajectoryProfile() {{
  static const MitTrajectoryProfile profile{{
      wit::control::JointPdExecution::{mit_pd_execution},
      {cpp_vector(mit_kp)},
      {cpp_vector(mit_kd)},
      {cpp_vector(mit_scales)},
      {cpp_vector(mit_negative_bias)},
      {cpp_vector(mit_positive_bias)},
      {number(mit_direction_deadband)},
      {number(mit_bias_ramp)},
      {cpp_vector(mit_hold_integral_ki)},
      {cpp_vector(mit_hold_integral_limit)},
      {number(mit_hold_error_deadband)},
      {number(mit_hold_velocity_threshold)},
      {number(mit_hold_integral_decay)},
      {cpp_vector(mit_positive_breakaway_peak)},
      {number(mit_positive_breakaway_error_threshold)},
      {number(mit_positive_breakaway_velocity_threshold)},
      {number(mit_positive_breakaway_ramp)},
      {number(mit_positive_breakaway_max_duration)}}};
  return profile;
}}

const PosVelCompensationProfile& witPosVelCompensationProfile() {{
  static const PosVelCompensationProfile profile{{
      {cpp_vector(posvel_bias)},
      {cpp_vector(posvel_fade_start)},
      {cpp_vector(posvel_fade_full)},
      {cpp_vector(posvel_gravity_compliance)},
      {cpp_vector(posvel_gravity_limit)},
      {str(continuous_tracking_enabled).lower()},
      {{{", ".join(str(value) for value in continuous_tracking_motor_ids)}}},
      {number(continuous_tracking_rate)},
      {number(continuous_tracking_gain)},
      {number(continuous_tracking_step)},
      {number(continuous_tracking_streamed_step)},
      {number(continuous_tracking_total)},
      {cpp_vector(continuous_tracking_deadbands)},
      {number(continuous_tracking_delay)},
      {number(continuous_tracking_start_fraction)},
      {number(continuous_tracking_velocity_gate)},
      {cpp_vector(streamed_positive_lead)},
      {cpp_vector(streamed_negative_lead)},
      {cpp_vector(streamed_velocity_offset)},
      {number(streamed_velocity_filter)},
      {str(adaptive_timing_enabled).lower()},
      {number(adaptive_full_speed_error)},
      {number(adaptive_minimum_speed_error)},
      {number(adaptive_minimum_scale)},
      {number(adaptive_scale_slew)},
      {number(adaptive_start_fraction)},
      {number(adaptive_maximum_window)},
      {str(quantized_endpoint_enabled).lower()},
      {cpp_vector(posvel_feedback_quantum)},
      {quantized_search_radius},
      {number(quantized_max_orientation)},
      {number(quantized_min_vertical)},
      {str(endpoint_vertical_guard_enabled).lower()},
      {number(endpoint_vertical_guard_clearance)},
      {number(endpoint_vertical_guard_horizon)},
      {number(endpoint_vertical_guard_landing_velocity)},
      {number(endpoint_vertical_guard_landing_acceleration)},
      {number(endpoint_vertical_guard_landing_jerk)},
      {number(endpoint_vertical_guard_landing_duration)}}};
  return profile;
}}

WitDeploymentProfile witDeploymentProfile() {{
  return {{"{transport_type}", "{vendor_config}", "{device}", {baud}, {number(control_rate)},
           {number(commissioning_rate)}, {feedback_timeout_ms}, "{log_root}",
           {json.dumps(robot["robot_model"])}}};
}}

}}  // namespace wit::runtime
'''


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument("--robot", type=Path, required=True)
    parser.add_argument("--calibration", type=Path, required=True)
    parser.add_argument("--gravity", type=Path, required=True)
    parser.add_argument("--mit", type=Path, required=True)
    parser.add_argument("--posvel", type=Path, required=True)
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
        load_yaml(args.mit),
        load_yaml(args.posvel),
        load_yaml(args.safety),
        load_yaml(args.deployment),
    )
    args.output.parent.mkdir(parents=True, exist_ok=True)
    if not args.output.exists() or args.output.read_text(encoding="utf-8") != output:
        args.output.write_text(output, encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

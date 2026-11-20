#include "wit/control/kinematics/cartesian_endpoint_trim.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace wit::control {

CartesianEndpointTrim::CartesianEndpointTrim(
    CartesianEndpointTrimConfig config)
    : config_(config)
{
  if (!std::isfinite(config_.gain) || config_.gain <= 0.0 ||
      config_.gain > 1.0 ||
      !std::isfinite(config_.maximum_step_rad) ||
      config_.maximum_step_rad <= 0.0 ||
      !std::isfinite(config_.maximum_total_rad) ||
      config_.maximum_total_rad <= 0.0 ||
      config_.maximum_step_rad > config_.maximum_total_rad ||
      !std::isfinite(config_.correction_deadband_rad) ||
      config_.correction_deadband_rad < 0.0)
  {
    throw std::invalid_argument("invalid Cartesian endpoint trim config");
  }
}

void CartesianEndpointTrim::reset(std::size_t axes)
{
  if (axes == 0)
  {
    throw std::invalid_argument("Cartesian endpoint trim requires axes");
  }
  trim_.assign(axes, 0.0);
}

const std::vector<double>& CartesianEndpointTrim::trim() const noexcept
{
  return trim_;
}

CartesianEndpointTrimResult CartesianEndpointTrim::update(
    IKinematicsModel& model,
    const std::vector<double>& nominal_target,
    const std::vector<double>& actual_position,
    const CartesianPose& target_pose,
    const std::vector<double>& lower_position_limits,
    const std::vector<double>& upper_position_limits)
{
  const auto axes = nominal_target.size();
  if (axes == 0 || actual_position.size() != axes ||
      lower_position_limits.size() != axes ||
      upper_position_limits.size() != axes)
  {
    throw std::invalid_argument("Cartesian endpoint trim axis layout mismatch");
  }
  if (trim_.empty())
  {
    reset(axes);
  }
  if (trim_.size() != axes)
  {
    throw std::logic_error("Cartesian endpoint trim was reset for another arm");
  }

  // 从实测构型重新求目标位姿。结果与实测值之差就是本轮局部关节修正量。
  const auto ik = model.solvePose(
      actual_position, target_pose, 50, 1.0e-4, 1.0e-6, 0.5);
  CartesianEndpointTrimResult result;
  result.ik_success = ik.success;
  result.ik_iterations = ik.iterations;
  if (!ik.success || ik.position.size() != axes)
  {
    return result;
  }

  for (std::size_t index = 0; index < axes; ++index)
  {
    if (!std::isfinite(nominal_target[index]) ||
        !std::isfinite(actual_position[index]) ||
        !std::isfinite(ik.position[index]) ||
        !std::isfinite(lower_position_limits[index]) ||
        !std::isfinite(upper_position_limits[index]) ||
        lower_position_limits[index] > upper_position_limits[index])
    {
      throw std::invalid_argument("Cartesian endpoint trim received invalid values");
    }

    const auto correction = ik.position[index] - actual_position[index];
    result.maximum_correction_rad = std::max(
        result.maximum_correction_rad, std::abs(correction));
    if (std::abs(correction) <= config_.correction_deadband_rad)
    {
      continue;
    }

    const auto requested_step = std::clamp(
        config_.gain * correction,
        -config_.maximum_step_rad,
        config_.maximum_step_rad);
    const auto lower_trim = std::max(
        -config_.maximum_total_rad,
        lower_position_limits[index] - nominal_target[index]);
    const auto upper_trim = std::min(
        config_.maximum_total_rad,
        upper_position_limits[index] - nominal_target[index]);
    const auto previous_trim = trim_[index];
    trim_[index] = std::clamp(
        previous_trim + requested_step, lower_trim, upper_trim);
    const auto applied_step = trim_[index] - previous_trim;
    result.maximum_applied_step_rad = std::max(
        result.maximum_applied_step_rad, std::abs(applied_step));
    result.updated = result.updated || std::abs(applied_step) > 0.0;
  }
  return result;
}

}  // namespace wit::control

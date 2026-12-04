#include "wit/control/kinematics/cartesian_endpoint_trim.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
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
  for (const auto deadband : config_.correction_deadbands_rad)
  {
    if (!std::isfinite(deadband) || deadband < 0.0)
    {
      throw std::invalid_argument(
          "invalid per-axis Cartesian endpoint trim deadband");
    }
  }
}

void CartesianEndpointTrim::reset(std::size_t axes)
{
  if (axes == 0)
  {
    throw std::invalid_argument("Cartesian endpoint trim requires axes");
  }
  if (!config_.correction_deadbands_rad.empty() &&
      config_.correction_deadbands_rad.size() != axes)
  {
    throw std::invalid_argument(
        "Cartesian endpoint trim deadband axis layout mismatch");
  }
  trim_.assign(axes, 0.0);
}

const std::vector<double>& CartesianEndpointTrim::trim() const noexcept
{
  return trim_;
}

void CartesianEndpointTrim::limitTrimToCommandBounds(
    const std::vector<double>& base_command,
    const std::vector<double>& lower_position_limits,
    const std::vector<double>& upper_position_limits)
{
  const auto axes = trim_.size();
  if (base_command.size() != axes || lower_position_limits.size() != axes ||
      upper_position_limits.size() != axes)
  {
    throw std::invalid_argument("tracking command limits axis layout mismatch");
  }
  for (std::size_t index = 0; index < axes; ++index)
  {
    // A base already in saturation can still be pulled toward the legal range.
    const auto minimum = std::min(0.0, lower_position_limits[index] - base_command[index]);
    const auto maximum = std::max(0.0, upper_position_limits[index] - base_command[index]);
    trim_[index] = std::clamp(trim_[index], minimum, maximum);
  }
}

void CartesianEndpointTrim::applySelectedDelta(
    const std::vector<double>& nominal_target,
    const std::vector<double>& delta,
    const std::vector<double>& lower_position_limits,
    const std::vector<double>& upper_position_limits)
{
  const auto axes = nominal_target.size();
  if (axes == 0 || delta.size() != axes ||
      lower_position_limits.size() != axes ||
      upper_position_limits.size() != axes || trim_.size() != axes)
  {
    throw std::invalid_argument("selected endpoint delta axis layout mismatch");
  }
  for (std::size_t index = 0; index < axes; ++index)
  {
    if (!std::isfinite(delta[index]))
    {
      throw std::invalid_argument("selected endpoint delta is not finite");
    }
    if (!config_.enabled_axes.empty() && !config_.enabled_axes[index])
    {
      continue;
    }
    // Joint safety is applied by the runtime after nominal target, gravity
    // feed-forward and every trim term have been composed. Clamping a trim
    // against the nominal target here is incorrect at a joint limit: a
    // negative trim may be required only to cancel a positive gravity offset.
    trim_[index] = std::clamp(
        trim_[index] + delta[index],
        -config_.maximum_total_rad,
        config_.maximum_total_rad);
  }
}

namespace {

double positionError(
    const CartesianPose& actual, const CartesianPose& target)
{
  double squared = 0.0;
  for (std::size_t index = 0; index < 3; ++index)
  {
    const auto error = actual.translation[index] - target.translation[index];
    squared += error * error;
  }
  return std::sqrt(squared);
}

double orientationError(
    const CartesianPose& actual, const CartesianPose& target)
{
  // trace(R_target^T R_actual) without introducing a matrix dependency.
  double trace = 0.0;
  for (std::size_t row = 0; row < 3; ++row)
  {
    for (std::size_t column = 0; column < 3; ++column)
    {
      trace += target.rotation[column * 3 + row] *
               actual.rotation[column * 3 + row];
    }
  }
  return std::acos(std::clamp((trace - 1.0) * 0.5, -1.0, 1.0));
}

}  // namespace

QuantizedEndpointResult optimizeQuantizedEndpoint(
    IKinematicsModel& model,
    const QuantizedEndpointConfig& config,
    const std::vector<double>& actual_position,
    const CartesianPose& target_pose,
    const std::vector<double>& lower_position_limits,
    const std::vector<double>& upper_position_limits)
{
  const auto axes = actual_position.size();
  if (axes == 0 || config.feedback_quantum_rad.size() != axes ||
      lower_position_limits.size() != axes ||
      upper_position_limits.size() != axes ||
      config.search_radius_counts < 0 ||
      !std::isfinite(config.maximum_orientation_error_rad) ||
      config.maximum_orientation_error_rad < 0.0 ||
      !std::isfinite(config.minimum_vertical_error_m))
  {
    throw std::invalid_argument("invalid quantized endpoint configuration");
  }
  for (const auto quantum : config.feedback_quantum_rad)
  {
    if (!std::isfinite(quantum) || quantum < 0.0)
    {
      throw std::invalid_argument("invalid endpoint feedback quantum");
    }
  }

  const auto actual_pose = model.forward(actual_position);
  const auto baseline_error = positionError(actual_pose, target_pose);
  QuantizedEndpointResult best{
      actual_position, false, baseline_error,
      orientationError(actual_pose, target_pose)};
  auto candidate = actual_position;
  std::function<void(std::size_t)> search = [&](std::size_t index) {
    if (index == axes)
    {
      const auto pose = model.forward(candidate);
      const auto vertical_error =
          pose.translation[2] - target_pose.translation[2];
      const auto orientation_error = orientationError(pose, target_pose);
      if (vertical_error < config.minimum_vertical_error_m ||
          orientation_error > config.maximum_orientation_error_rad)
      {
        return;
      }
      const auto position_error = positionError(pose, target_pose);
      if (position_error + 1.0e-12 < best.position_error_m ||
          (std::abs(position_error - best.position_error_m) <= 1.0e-12 &&
           orientation_error < best.orientation_error_rad))
      {
        best.position = candidate;
        best.position_error_m = position_error;
        best.orientation_error_rad = orientation_error;
      }
      return;
    }

    const auto quantum = config.feedback_quantum_rad[index];
    const auto radius = quantum > 0.0 ? config.search_radius_counts : 0;
    for (int count = -radius; count <= radius; ++count)
    {
      candidate[index] = actual_position[index] + quantum * count;
      if (candidate[index] < lower_position_limits[index] ||
          candidate[index] > upper_position_limits[index])
      {
        continue;
      }
      search(index + 1);
    }
    candidate[index] = actual_position[index];
  };
  search(0);
  best.improved = best.position_error_m + 1.0e-9 < baseline_error;
  return best;
}

CartesianEndpointTrimResult CartesianEndpointTrim::updateJointTracking(
    const std::vector<double>& nominal_target,
    const std::vector<double>& actual_position,
    const std::vector<double>& lower_position_limits,
    const std::vector<double>& upper_position_limits)
{
  const auto axes = nominal_target.size();
  if (axes == 0 || actual_position.size() != axes ||
      lower_position_limits.size() != axes ||
      upper_position_limits.size() != axes)
  {
    throw std::invalid_argument(
        "joint tracking compensation axis layout mismatch");
  }
  if (trim_.empty())
  {
    reset(axes);
  }
  if (trim_.size() != axes)
  {
    throw std::logic_error(
        "joint tracking compensation was reset for another arm");
  }
  if (!config_.enabled_axes.empty() && config_.enabled_axes.size() != axes)
  {
    throw std::invalid_argument(
        "joint tracking compensation enabled-axis mask mismatch");
  }

  CartesianEndpointTrimResult result;
  // Compatibility field: this path does not require IK, so it is always
  // available once its input layout has passed validation.
  result.ik_success = true;
  for (std::size_t index = 0; index < axes; ++index)
  {
    if (!std::isfinite(nominal_target[index]) ||
        !std::isfinite(actual_position[index]) ||
        !std::isfinite(lower_position_limits[index]) ||
        !std::isfinite(upper_position_limits[index]) ||
        lower_position_limits[index] > upper_position_limits[index])
    {
      throw std::invalid_argument(
          "joint tracking compensation received invalid values");
    }
    if (!config_.enabled_axes.empty() && !config_.enabled_axes[index])
    {
      continue;
    }

    const auto correction = nominal_target[index] - actual_position[index];
    result.maximum_correction_rad = std::max(
        result.maximum_correction_rad, std::abs(correction));
    const auto deadband = config_.correction_deadbands_rad.empty()
        ? config_.correction_deadband_rad
        : config_.correction_deadbands_rad[index];
    if (std::abs(correction) <= deadband)
    {
      continue;
    }

    const auto requested_step = std::clamp(
        config_.gain * correction,
        -config_.maximum_step_rad,
        config_.maximum_step_rad);
    const auto previous_trim = trim_[index];
    trim_[index] = std::clamp(
        previous_trim + requested_step,
        -config_.maximum_total_rad,
        config_.maximum_total_rad);
    const auto applied_step = trim_[index] - previous_trim;
    result.maximum_applied_step_rad = std::max(
        result.maximum_applied_step_rad, std::abs(applied_step));
    result.updated = result.updated || std::abs(applied_step) > 0.0;
  }
  return result;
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
  if (!config_.enabled_axes.empty() && config_.enabled_axes.size() != axes)
  {
    throw std::invalid_argument(
        "Cartesian endpoint trim enabled-axis mask mismatch");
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
    if (!config_.enabled_axes.empty() && !config_.enabled_axes[index])
    {
      continue;
    }

    const auto correction = ik.position[index] - actual_position[index];
    result.maximum_correction_rad = std::max(
        result.maximum_correction_rad, std::abs(correction));
    const auto deadband = config_.correction_deadbands_rad.empty()
        ? config_.correction_deadband_rad
        : config_.correction_deadbands_rad[index];
    if (std::abs(correction) <= deadband)
    {
      continue;
    }

    const auto requested_step = std::clamp(
        config_.gain * correction,
        -config_.maximum_step_rad,
        config_.maximum_step_rad);
    const auto previous_trim = trim_[index];
    trim_[index] = std::clamp(
        previous_trim + requested_step,
        -config_.maximum_total_rad,
        config_.maximum_total_rad);
    const auto applied_step = trim_[index] - previous_trim;
    result.maximum_applied_step_rad = std::max(
        result.maximum_applied_step_rad, std::abs(applied_step));
    result.updated = result.updated || std::abs(applied_step) > 0.0;
  }
  return result;
}

}  // namespace wit::control

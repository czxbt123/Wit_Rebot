#include "wit/control/impedance/joint_impedance.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <utility>

namespace wit::control {
namespace {

void requireFiniteSize(
    const std::vector<double>& values,
    std::size_t expected,
    const char* label)
{
  if (values.size() != expected ||
      !std::all_of(
          values.begin(), values.end(),
          [](double value) { return std::isfinite(value); }))
  {
    throw std::invalid_argument(std::string(label) + " is invalid");
  }
}

}  // namespace

JointImpedanceController::JointImpedanceController(
    JointImpedanceConfig config)
    : config_(std::move(config))
{
  const auto count = config_.kp.size();
  requireFiniteSize(config_.kd, count, "joint impedance Kd");
  requireFiniteSize(
      config_.torque_limits_nm, count, "joint impedance torque limits");
  requireFiniteSize(config_.kp, count, "joint impedance Kp");
  if (count == 0 ||
      std::any_of(
          config_.kp.begin(), config_.kp.end(),
          [](double value) { return value < 0.0; }) ||
      std::any_of(
          config_.kd.begin(), config_.kd.end(),
          [](double value) { return value < 0.0; }) ||
      std::any_of(
          config_.torque_limits_nm.begin(), config_.torque_limits_nm.end(),
          [](double value) { return value <= 0.0; }))
  {
    throw std::invalid_argument("joint impedance configuration is invalid");
  }
}

const JointImpedanceConfig& JointImpedanceController::config() const noexcept
{
  return config_;
}

std::size_t JointImpedanceController::size() const noexcept
{
  return config_.kp.size();
}

JointImpedanceOutput JointImpedanceController::compute(
    const JointImpedanceInput& input) const
{
  requireFiniteSize(input.position, size(), "joint position");
  requireFiniteSize(input.velocity, size(), "joint velocity");
  requireFiniteSize(
      input.target_position, size(), "target joint position");
  requireFiniteSize(
      input.target_velocity, size(), "target joint velocity");
  requireFiniteSize(
      input.model_feedforward_nm, size(), "model feed-forward");
  requireFiniteSize(
      input.auxiliary_feedforward_nm, size(), "auxiliary feed-forward");

  JointImpedanceOutput output;
  output.target_position = input.target_position;
  output.target_velocity = input.target_velocity;
  output.kp.assign(size(), 0.0);
  output.kd.assign(size(), 0.0);
  output.torque_ff_nm.resize(size());
  output.pd_torque_nm.resize(size());
  output.estimated_total_torque_nm.resize(size());

  if (config_.pd_execution == JointPdExecution::drive_side)
  {
    output.kp = config_.kp;
    output.kd = config_.kd;
  }

  for (std::size_t index = 0; index < size(); ++index)
  {
    const auto limit = config_.torque_limits_nm[index];
    const auto pd =
        config_.kp[index] *
            (input.target_position[index] - input.position[index]) +
        config_.kd[index] *
            (input.target_velocity[index] - input.velocity[index]);
    const auto model_and_auxiliary =
        input.model_feedforward_nm[index] +
        input.auxiliary_feedforward_nm[index];
    const auto total = model_and_auxiliary + pd;
    output.pd_torque_nm[index] = pd;
    output.estimated_total_torque_nm[index] =
        std::clamp(total, -limit, limit);
    output.torque_ff_nm[index] = config_.pd_execution ==
            JointPdExecution::host_side
        ? output.estimated_total_torque_nm[index]
        : std::clamp(model_and_auxiliary, -limit, limit);
  }
  return output;
}

}  // namespace wit::control

#include "wit/control/dynamics/friction_compensation.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace wit::control {
namespace {

bool finiteNonNegative(const std::vector<double>& values)
{
  return std::all_of(
      values.begin(),
      values.end(),
      [](double value)
      {
        return std::isfinite(value) && value >= 0.0;
      });
}

}  // namespace

FrictionCompensator::FrictionCompensator(FrictionCompensationConfig config)
    : config_(std::move(config))
{
  const auto count = config_.coulomb_nm.size();
  if (count == 0 || config_.viscous_nm_per_rad_s.size() != count ||
      config_.smoothing_velocity_rad_s.size() != count ||
      config_.torque_limit_nm.size() != count ||
      !finiteNonNegative(config_.coulomb_nm) ||
      !finiteNonNegative(config_.viscous_nm_per_rad_s) ||
      !finiteNonNegative(config_.smoothing_velocity_rad_s) ||
      !finiteNonNegative(config_.torque_limit_nm) ||
      std::any_of(
          config_.smoothing_velocity_rad_s.begin(),
          config_.smoothing_velocity_rad_s.end(),
          [](double value) { return value <= 0.0; }))
  {
    throw std::invalid_argument("friction compensation configuration is invalid");
  }
}

const FrictionCompensationConfig& FrictionCompensator::config() const noexcept
{
  return config_;
}

std::vector<double> FrictionCompensator::compute(
    const std::vector<double>& velocity_rad_s) const
{
  if (velocity_rad_s.size() != config_.coulomb_nm.size() ||
      !std::all_of(
          velocity_rad_s.begin(),
          velocity_rad_s.end(),
          [](double value) { return std::isfinite(value); }))
  {
    throw std::invalid_argument("friction compensation velocity is invalid");
  }

  std::vector<double> result(velocity_rad_s.size());
  for (std::size_t index = 0; index < result.size(); ++index)
  {
    const auto velocity = velocity_rad_s[index];
    const auto smooth_direction = std::tanh(
        velocity / config_.smoothing_velocity_rad_s[index]);
    const auto unconstrained =
        config_.coulomb_nm[index] * smooth_direction +
        config_.viscous_nm_per_rad_s[index] * velocity;
    result[index] = std::clamp(
        unconstrained,
        -config_.torque_limit_nm[index],
        config_.torque_limit_nm[index]);
  }
  return result;
}

}  // namespace wit::control

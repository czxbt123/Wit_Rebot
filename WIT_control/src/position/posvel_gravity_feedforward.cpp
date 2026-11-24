#include "wit/control/position/posvel_gravity_feedforward.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace wit::control {

PosVelGravityFeedforward::PosVelGravityFeedforward(
    PosVelGravityFeedforwardConfig config)
    : config_(std::move(config))
{
  if (config_.compliance_rad_per_nm.empty() ||
      config_.compliance_rad_per_nm.size() !=
          config_.maximum_offset_rad.size())
  {
    throw std::invalid_argument(
        "POS_VEL gravity feed-forward axis layout is invalid");
  }
  for (std::size_t index = 0;
       index < config_.compliance_rad_per_nm.size(); ++index)
  {
    if (!std::isfinite(config_.compliance_rad_per_nm[index]) ||
        config_.compliance_rad_per_nm[index] < 0.0 ||
        !std::isfinite(config_.maximum_offset_rad[index]) ||
        config_.maximum_offset_rad[index] < 0.0 ||
        (config_.compliance_rad_per_nm[index] > 0.0 &&
         config_.maximum_offset_rad[index] <= 0.0))
    {
      throw std::invalid_argument(
          "POS_VEL gravity feed-forward parameters are invalid");
    }
  }
}

std::vector<double> PosVelGravityFeedforward::compute(
    const std::vector<double>& gravity_torque_nm) const
{
  if (gravity_torque_nm.size() != config_.compliance_rad_per_nm.size())
  {
    throw std::invalid_argument(
        "POS_VEL gravity feed-forward input layout is invalid");
  }
  std::vector<double> result(gravity_torque_nm.size(), 0.0);
  for (std::size_t index = 0; index < result.size(); ++index)
  {
    if (!std::isfinite(gravity_torque_nm[index]))
    {
      throw std::invalid_argument(
          "POS_VEL gravity feed-forward received non-finite torque");
    }
    const auto limit = config_.maximum_offset_rad[index];
    result[index] = std::clamp(
        config_.compliance_rad_per_nm[index] * gravity_torque_nm[index],
        -limit, limit);
  }
  return result;
}

}  // namespace wit::control

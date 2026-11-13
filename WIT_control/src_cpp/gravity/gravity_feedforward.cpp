#include "wit/control/gravity/gravity_feedforward.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace wit::control {

GravityFeedforwardController::GravityFeedforwardController(
    std::vector<double> torque_limits, std::size_t j4_index)
    : torque_limits_(std::move(torque_limits)), j4_index_(j4_index) {
  if (torque_limits_.empty() || j4_index_ >= torque_limits_.size()) {
    throw std::invalid_argument("invalid feedforward axis layout");
  }
  for (const auto limit : torque_limits_) {
    if (!std::isfinite(limit) || limit <= 0.0) {
      throw std::invalid_argument("torque limits must be finite and positive");
    }
  }
}

std::size_t GravityFeedforwardController::size() const noexcept {
  return torque_limits_.size();
}

std::vector<double> GravityFeedforwardController::compute(
    const std::vector<double>& model_gravity,
    const std::vector<double>& applied_scales,
    double j4_effective_bias,
    double j4_hold_integral) const {
  if (model_gravity.size() != size() || applied_scales.size() != size()) {
    throw std::invalid_argument("feedforward vector size mismatch");
  }
  if (!std::isfinite(j4_effective_bias) || !std::isfinite(j4_hold_integral)) {
    throw std::invalid_argument("J4 compensation must be finite");
  }

  std::vector<double> torque(size());
  for (std::size_t index = 0; index < size(); ++index) {
    if (!std::isfinite(model_gravity[index]) ||
        !std::isfinite(applied_scales[index])) {
      throw std::invalid_argument("feedforward input must be finite");
    }
    torque[index] = std::clamp(
        model_gravity[index] * applied_scales[index],
        -torque_limits_[index], torque_limits_[index]);
  }
  torque[j4_index_] = std::clamp(
      torque[j4_index_] + j4_effective_bias + j4_hold_integral,
      -torque_limits_[j4_index_], torque_limits_[j4_index_]);
  return torque;
}

}  // namespace wit::control

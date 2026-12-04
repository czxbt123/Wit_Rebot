#include "wit/control/transition/minimum_jerk.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <utility>

namespace wit::control {
namespace {

void requireFinite(const std::vector<double>& values, const char* label) {
  if (!std::all_of(values.begin(), values.end(),
                   [](double value) { return std::isfinite(value); })) {
    throw std::invalid_argument(std::string(label) + " must be finite");
  }
}

}  // namespace

MinimumJerkTransition::MinimumJerkTransition(
    std::vector<double> start,
    std::vector<double> target,
    double duration_s)
    : start_(std::move(start)),
      target_(std::move(target)),
      duration_s_(duration_s) {
  if (start_.empty() || start_.size() != target_.size()) {
    throw std::invalid_argument("joint transition size mismatch");
  }
  requireFinite(start_, "transition start");
  requireFinite(target_, "transition target");
  if (!std::isfinite(duration_s_) || duration_s_ <= 0.0) {
    throw std::invalid_argument("transition duration must be positive");
  }
}

std::size_t MinimumJerkTransition::size() const noexcept {
  return start_.size();
}

double MinimumJerkTransition::duration() const noexcept {
  return duration_s_;
}

JointTransitionSample MinimumJerkTransition::sample(double elapsed_s) const {
  if (!std::isfinite(elapsed_s)) {
    throw std::invalid_argument("transition elapsed time must be finite");
  }
  const auto phase = std::clamp(elapsed_s / duration_s_, 0.0, 1.0);
  const auto phase2 = phase * phase;
  const auto phase3 = phase2 * phase;
  const auto phase4 = phase3 * phase;
  const auto phase5 = phase4 * phase;
  const auto blend = 10.0 * phase3 - 15.0 * phase4 + 6.0 * phase5;
  const auto blend_velocity =
      (30.0 * phase2 - 60.0 * phase3 + 30.0 * phase4) / duration_s_;

  JointTransitionSample result;
  result.position.resize(size());
  result.velocity.resize(size());
  for (std::size_t index = 0; index < size(); ++index) {
    const auto delta = target_[index] - start_[index];
    result.position[index] = start_[index] + blend * delta;
    result.velocity[index] = blend_velocity * delta;
  }
  result.complete = elapsed_s >= duration_s_;
  return result;
}

double MinimumJerkTransition::requiredDuration(
    const std::vector<double>& start,
    const std::vector<double>& target,
    const std::vector<double>& velocity_limits_rad_s,
    double minimum_duration_s) {
  return requiredDuration(start, target, velocity_limits_rad_s, minimum_duration_s, std::nullopt);
}

double MinimumJerkTransition::requiredDuration(
    const std::vector<double>& start,
    const std::vector<double>& target,
    const std::vector<double>& velocity_limits_rad_s,
    double minimum_duration_s,
    std::optional<double> acceleration_limit_rad_s2) {
  if (start.empty() || start.size() != target.size() ||
      start.size() != velocity_limits_rad_s.size()) {
    throw std::invalid_argument("transition limit size mismatch");
  }
  requireFinite(start, "transition start");
  requireFinite(target, "transition target");
  requireFinite(velocity_limits_rad_s, "transition velocity limits");
  if (!std::isfinite(minimum_duration_s) || minimum_duration_s < 0.0) {
    throw std::invalid_argument("minimum transition duration is invalid");
  }
  if (acceleration_limit_rad_s2 &&
      (!std::isfinite(*acceleration_limit_rad_s2) || *acceleration_limit_rad_s2 <= 0.0)) {
    throw std::invalid_argument("transition acceleration limit must be finite and positive");
  }
  // The normalized quintic has a maximum absolute second derivative of 10/sqrt(3).
  const double peak_blend_acceleration = 10.0 / std::sqrt(3.0);
  auto duration = minimum_duration_s;
  for (std::size_t index = 0; index < start.size(); ++index) {
    if (velocity_limits_rad_s[index] <= 0.0) {
      throw std::invalid_argument("transition velocity limits must be positive");
    }
    const auto distance = std::abs(target[index] - start[index]);
    duration = std::max(duration, 1.875 * distance / velocity_limits_rad_s[index]);
    if (acceleration_limit_rad_s2) {
      duration = std::max(
          duration, std::sqrt(peak_blend_acceleration * distance / *acceleration_limit_rad_s2));
    }
  }
  return duration;
}

}  // namespace wit::control

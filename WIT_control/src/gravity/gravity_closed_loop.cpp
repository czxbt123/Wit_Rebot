#include "wit/control/gravity/gravity_closed_loop.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <utility>

namespace wit::control {
namespace {

void requireSize(const std::vector<double>& value, std::size_t size,
                 const char* name) {
  if (value.size() != size) {
    throw std::invalid_argument(std::string(name) + " size mismatch");
  }
  for (const auto item : value) {
    if (!std::isfinite(item)) {
      throw std::invalid_argument(std::string(name) + " must be finite");
    }
  }
}

}  // namespace

GravityClosedLoopController::GravityClosedLoopController(
    GravityClosedLoopConfig config,
    std::unique_ptr<IGravityModel> gravity_model)
    : config_(std::move(config)),
      gravity_model_(std::move(gravity_model)),
      feedforward_(config_.torque_limits, config_.j4_index),
      applied_scales_(config_.target_scales.size(), 0.0) {
  if (!gravity_model_ || config_.kp.empty()) {
    throw std::invalid_argument("gravity controller requires a model and axes");
  }
  const auto count = config_.kp.size();
  requireSize(config_.kd, count, "kd");
  requireSize(config_.target_scales, count, "target_scales");
  requireSize(config_.torque_limits, count, "torque_limits");
  if (config_.j4_index >= count || gravity_model_->degreesOfFreedom() < count) {
    throw std::invalid_argument("gravity-controller axis layout is invalid");
  }
  for (const auto scale : config_.target_scales) {
    if (scale < 0.0 || scale > 1.5) {
      throw std::invalid_argument("gravity scales must be within [0, 1.5]");
    }
  }
  if (config_.scale_ramp_per_s <= 0.0 ||
      config_.bias_ramp_nm_per_s <= 0.0 ||
      config_.bias_zero_crossing_blend_nm <= 0.0 ||
      config_.unlock_confirm_samples == 0) {
    throw std::invalid_argument("gravity-controller timing is invalid");
  }
}

std::size_t GravityClosedLoopController::size() const noexcept {
  return config_.kp.size();
}

const GravityClosedLoopConfig& GravityClosedLoopController::config() const noexcept {
  return config_;
}

void GravityClosedLoopController::reset(
    const std::vector<double>& position) {
  requireSize(position, size(), "position");
  if (config_.preload_target_scales) {
    applied_scales_ = config_.target_scales;
  } else {
    std::fill(applied_scales_.begin(), applied_scales_.end(), 0.0);
  }
  applied_j4_bias_nm_ = 0.0;
  j4_hold_active_ = false;
  j4_hold_target_rad_ = position[config_.j4_index];
  j4_hold_blend_ = 0.0;
  j4_hold_integral_nm_ = 0.0;
  j4_quiet_duration_s_ = 0.0;
  j4_unlock_samples_ = 0;
  initialized_ = true;
}

double GravityClosedLoopController::approach(
    double value, double target, double max_change) {
  if (value < target) {
    return std::min(target, value + max_change);
  }
  return std::max(target, value - max_change);
}

double GravityClosedLoopController::directionSafeJ4Bias(
    double requested, double model_torque) const {
  if (requested == 0.0 || model_torque == 0.0 ||
      std::signbit(requested) != std::signbit(model_torque)) {
    return 0.0;
  }
  const auto gate = std::min(
      1.0, std::abs(model_torque) / config_.bias_zero_crossing_blend_nm);
  return requested * gate;
}

GravityClosedLoopOutput GravityClosedLoopController::update(
    const std::vector<double>& position,
    const std::vector<double>& velocity,
    double dt_s,
    double elapsed_s) {
  requireSize(position, size(), "position");
  requireSize(velocity, size(), "velocity");
  if (!std::isfinite(dt_s) || !std::isfinite(elapsed_s) || dt_s < 0.0) {
    throw std::invalid_argument("gravity-controller time is invalid");
  }
  dt_s = std::min(dt_s, 0.05);
  if (!initialized_) {
    reset(position);
  }

  for (std::size_t index = 0; index < size(); ++index) {
    applied_scales_[index] = approach(
        applied_scales_[index], config_.target_scales[index],
        config_.scale_ramp_per_s * dt_s);
  }
  applied_j4_bias_nm_ = approach(
      applied_j4_bias_nm_, config_.target_j4_bias_nm,
      config_.bias_ramp_nm_per_s * dt_s);

  const auto j4 = config_.j4_index;
  const bool scale_ready =
      std::abs(applied_scales_[j4] - config_.target_scales[j4]) <= 0.005;
  if (config_.j4_auto_lock && scale_ready &&
      elapsed_s >= config_.lock_transition_delay_s) {
    if (j4_hold_active_) {
      const bool unlock_evidence =
          std::abs(velocity[j4]) > config_.unlock_speed_rad_s ||
          std::abs(position[j4] - j4_hold_target_rad_) >
              config_.unlock_position_error_rad;
      j4_unlock_samples_ = unlock_evidence ? j4_unlock_samples_ + 1 : 0;
      if (j4_unlock_samples_ >= config_.unlock_confirm_samples) {
        j4_hold_active_ = false;
        j4_quiet_duration_s_ = 0.0;
        j4_unlock_samples_ = 0;
      }
    } else if (std::abs(velocity[j4]) <=
               config_.lock_quiet_speed_rad_s) {
      j4_quiet_duration_s_ += dt_s;
      if (j4_quiet_duration_s_ >= config_.lock_quiet_duration_s) {
        j4_hold_active_ = true;
        j4_hold_target_rad_ = position[j4];
        j4_quiet_duration_s_ = 0.0;
        j4_unlock_samples_ = 0;
      }
    } else {
      j4_quiet_duration_s_ = 0.0;
      j4_unlock_samples_ = 0;
    }
  } else {
    j4_hold_active_ = false;
    j4_quiet_duration_s_ = 0.0;
    j4_unlock_samples_ = 0;
  }

  if (!j4_hold_active_) {
    j4_hold_target_rad_ = position[j4];
  }
  j4_hold_blend_ = approach(
      j4_hold_blend_, j4_hold_active_ ? 1.0 : 0.0,
      config_.lock_blend_rate_per_s * dt_s);
  if (j4_hold_active_) {
    j4_hold_integral_nm_ = std::clamp(
        j4_hold_integral_nm_ + config_.lock_integral_ki *
            (j4_hold_target_rad_ - position[j4]) * dt_s,
        -config_.lock_integral_limit_nm,
        config_.lock_integral_limit_nm);
  } else {
    j4_hold_integral_nm_ = approach(
        j4_hold_integral_nm_, 0.0,
        config_.lock_integral_decay_nm_per_s * dt_s);
  }

  std::vector<double> model_position(
      gravity_model_->degreesOfFreedom(), 0.0);
  std::copy(position.begin(), position.end(), model_position.begin());
  const auto full_gravity = gravity_model_->gravity(model_position);
  if (full_gravity.size() < size()) {
    throw std::runtime_error("gravity model returned too few axes");
  }
  std::vector<double> model_gravity(
      full_gravity.begin(), full_gravity.begin() + size());
  const auto effective_bias = directionSafeJ4Bias(
      applied_j4_bias_nm_, model_gravity[j4]);
  auto torque_ff = feedforward_.compute(
      model_gravity, applied_scales_, effective_bias,
      j4_hold_integral_nm_);

  GravityClosedLoopOutput output;
  output.target_position = position;
  output.target_position[j4] = j4_hold_target_rad_;
  output.target_velocity.assign(size(), 0.0);
  output.kp = config_.kp;
  output.kd = config_.kd;
  output.kp[j4] += j4_hold_blend_ * (config_.lock_kp - config_.kp[j4]);
  output.kd[j4] += j4_hold_blend_ * (config_.lock_kd - config_.kd[j4]);
  output.torque_ff = std::move(torque_ff);
  output.model_gravity = std::move(model_gravity);
  output.applied_scales = applied_scales_;
  output.applied_j4_bias_nm = applied_j4_bias_nm_;
  output.effective_j4_bias_nm = effective_bias;
  output.j4_hold_active = j4_hold_active_;
  output.j4_hold_target_rad = j4_hold_target_rad_;
  output.j4_hold_blend = j4_hold_blend_;
  output.j4_hold_integral_nm = j4_hold_integral_nm_;
  return output;
}

}  // namespace wit::control

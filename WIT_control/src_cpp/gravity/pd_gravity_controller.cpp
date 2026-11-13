#include "wit/control/gravity/pd_gravity_controller.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace wit::control {
namespace {

void requireSize(const std::vector<double>& values, std::size_t expected,
                 const char* name) {
  if (values.size() != expected) {
    throw std::invalid_argument(std::string(name) + " size mismatch");
  }
}

}  // namespace

PdGravityController::PdGravityController(PdGravityConfig config)
    : config_(std::move(config)) {
  if (config_.kp.empty()) {
    throw std::invalid_argument("controller requires at least one joint");
  }
  const auto count = config_.kp.size();
  requireSize(config_.kd, count, "kd");
  requireSize(config_.torque_limit, count, "torque_limit");
  if (config_.torque_bias.empty()) {
    config_.torque_bias.assign(count, 0.0);
  }
  requireSize(config_.torque_bias, count, "torque_bias");
  for (const auto limit : config_.torque_limit) {
    if (!std::isfinite(limit) || limit <= 0.0) {
      throw std::invalid_argument("torque limits must be finite and positive");
    }
  }
  setGravityScale(config_.gravity_scale);
}

std::size_t PdGravityController::size() const noexcept {
  return config_.kp.size();
}

const PdGravityConfig& PdGravityController::config() const noexcept {
  return config_;
}

void PdGravityController::setGravityScale(double scale) {
  if (!std::isfinite(scale) || scale < 0.0 || scale > 1.5) {
    throw std::invalid_argument("gravity scale must be within [0, 1.5]");
  }
  config_.gravity_scale = scale;
}

std::vector<double> PdGravityController::compute(
    const std::vector<double>& position,
    const std::vector<double>& velocity,
    const std::vector<double>& target_position,
    const std::vector<double>& target_velocity,
    const std::vector<double>& gravity_torque) const {
  const auto count = size();
  requireSize(position, count, "position");
  requireSize(velocity, count, "velocity");
  requireSize(target_position, count, "target_position");
  requireSize(target_velocity, count, "target_velocity");
  requireSize(gravity_torque, count, "gravity_torque");

  std::vector<double> output(count);
  for (std::size_t i = 0; i < count; ++i) {
    const auto raw =
        config_.kp[i] * (target_position[i] - position[i]) +
        config_.kd[i] * (target_velocity[i] - velocity[i]) +
        config_.gravity_scale * gravity_torque[i] +
        config_.torque_bias[i];
    output[i] = std::clamp(
        raw, -config_.torque_limit[i], config_.torque_limit[i]);
  }
  return output;
}

}  // namespace wit::control

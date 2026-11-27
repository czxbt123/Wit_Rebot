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
    std::unique_ptr<IGravityModel> gravity_model,
    std::unique_ptr<IKinematicsModel> kinematics_model,
    std::unique_ptr<IDynamicsModel> dynamics_model)
    : config_(std::move(config)),
      gravity_model_(std::move(gravity_model)),
      kinematics_model_(std::move(kinematics_model)),
      dynamics_model_(std::move(dynamics_model)),
      feedforward_(config_.torque_limits, config_.j4_index),
      applied_scales_(config_.target_scales.size(), 0.0),
      velocity_lock_target_(config_.target_scales.size(), 0.0),
      velocity_lock_integral_nm_(config_.target_scales.size(), 0.0),
      filtered_velocity_(config_.target_scales.size(), 0.0),
      previous_filtered_velocity_(config_.target_scales.size(), 0.0),
      filtered_acceleration_(config_.target_scales.size(), 0.0),
      external_torque_residual_nm_(config_.target_scales.size(), 0.0),
      external_torque_bias_nm_(config_.target_scales.size(), 0.0),
      previous_position_(config_.target_scales.size(), 0.0) {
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
  if (config_.velocity_lock_enabled) {
    if (!kinematics_model_ ||
        kinematics_model_->controlledAxes() < count) {
      throw std::invalid_argument(
          "velocity lock requires a matching kinematics model");
    }
    requireSize(config_.velocity_lock_ki, count, "velocity_lock_ki");
    requireSize(config_.velocity_lock_integral_limits_nm, count,
                "velocity_lock_integral_limits_nm");
    if (config_.velocity_lock_bias_preload_scales.empty()) {
      config_.velocity_lock_bias_preload_scales.assign(count, 0.0);
    }
    requireSize(config_.velocity_lock_bias_preload_scales, count,
                "velocity_lock_bias_preload_scales");
    if (config_.velocity_lock_braking_kd.empty()) {
      config_.velocity_lock_braking_kd = config_.kd;
    }
    requireSize(config_.velocity_lock_braking_kd, count,
                "velocity_lock_braking_kd");
    if (config_.velocity_lock_joint_relock_speed_limits_rad_s.empty()) {
      config_.velocity_lock_joint_relock_speed_limits_rad_s.assign(
          count, 0.03);
    }
    requireSize(config_.velocity_lock_joint_relock_speed_limits_rad_s, count,
                "velocity_lock_joint_relock_speed_limits_rad_s");
    if (config_.external_contact_detection_enabled) {
      if (!dynamics_model_ || dynamics_model_->controlledAxes() != count) {
        throw std::invalid_argument(
            "external contact detection requires matching full dynamics");
      }
      requireSize(config_.external_contact_thresholds_nm, count,
                  "external_contact_thresholds_nm");
      requireSize(config_.external_contact_bias_limits_nm, count,
                  "external_contact_bias_limits_nm");
    }
    if (config_.velocity_lock_linear_release_m_s <=
            config_.velocity_lock_linear_relock_m_s ||
        config_.velocity_lock_angular_release_rad_s <=
            config_.velocity_lock_angular_relock_rad_s ||
        config_.velocity_lock_linear_relock_m_s < 0.0 ||
        config_.velocity_lock_angular_relock_rad_s < 0.0 ||
        config_.velocity_lock_settle_duration_s < 0.0 ||
        config_.velocity_lock_braking_settle_duration_s < 0.0 ||
        config_.velocity_lock_braking_max_duration_s <= 0.0 ||
        config_.velocity_lock_filter_time_constant_s <= 0.0 ||
        config_.velocity_lock_startup_duration_s < 0.0 ||
        config_.velocity_lock_max_follow_duration_s <= 0.0 ||
        config_.velocity_lock_minimum_hold_duration_s < 0.0 ||
        config_.external_contact_release_ratio < 0.0 ||
        config_.external_contact_release_ratio >= 1.0 ||
        config_.external_contact_on_duration_s < 0.0 ||
        config_.external_contact_off_duration_s < 0.0 ||
        config_.external_contact_residual_filter_time_constant_s <= 0.0 ||
        config_.external_contact_acceleration_filter_time_constant_s <= 0.0 ||
        config_.external_contact_bias_adaptation_time_constant_s <= 0.0) {
      throw std::invalid_argument(
          "velocity-lock thresholds or timing are invalid");
    }
    for (std::size_t index = 0; index < count; ++index) {
      if (config_.velocity_lock_ki[index] < 0.0 ||
          config_.velocity_lock_integral_limits_nm[index] < 0.0 ||
          config_.velocity_lock_bias_preload_scales[index] < 0.0 ||
          config_.velocity_lock_bias_preload_scales[index] > 2.0 ||
          config_.velocity_lock_braking_kd[index] < 0.0 ||
          config_.velocity_lock_joint_relock_speed_limits_rad_s[index] <=
              0.0 ||
          (config_.external_contact_detection_enabled &&
           (config_.external_contact_thresholds_nm[index] <= 0.0 ||
            config_.external_contact_bias_limits_nm[index] < 0.0))) {
        throw std::invalid_argument(
            "velocity-lock integral/contact parameters are invalid");
      }
    }
    impedance_controller_ = std::make_unique<JointImpedanceController>(
        JointImpedanceConfig{config_.pd_execution, config_.kp, config_.kd,
                             config_.torque_limits});
    braking_impedance_controller_ =
        std::make_unique<JointImpedanceController>(
            JointImpedanceConfig{
                config_.pd_execution,
                std::vector<double>(count, 0.0),
                config_.velocity_lock_braking_kd,
                config_.torque_limits});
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
  velocity_lock_target_ = position;
  std::fill(velocity_lock_integral_nm_.begin(),
            velocity_lock_integral_nm_.end(), 0.0);
  std::fill(filtered_velocity_.begin(), filtered_velocity_.end(), 0.0);
  std::fill(previous_filtered_velocity_.begin(),
            previous_filtered_velocity_.end(), 0.0);
  std::fill(filtered_acceleration_.begin(),
            filtered_acceleration_.end(), 0.0);
  std::fill(external_torque_residual_nm_.begin(),
            external_torque_residual_nm_.end(), 0.0);
  std::fill(external_torque_bias_nm_.begin(),
            external_torque_bias_nm_.end(), 0.0);
  previous_position_ = position;
  velocity_lock_following_ = false;
  velocity_lock_braking_ = false;
  velocity_lock_startup_ = config_.velocity_lock_enabled;
  velocity_lock_quiet_duration_s_ = 0.0;
  velocity_lock_state_duration_s_ = 0.0;
  external_contact_active_ = false;
  external_contact_valid_ = false;
  external_contact_on_duration_s_ = 0.0;
  external_contact_off_duration_s_ = 0.0;
  external_contact_score_ = 0.0;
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
  return update(position, velocity, {}, dt_s, elapsed_s);
}

GravityClosedLoopOutput GravityClosedLoopController::update(
    const std::vector<double>& position,
    const std::vector<double>& velocity,
    const std::vector<double>& measured_torque_nm,
    double dt_s,
    double elapsed_s) {
  requireSize(position, size(), "position");
  requireSize(velocity, size(), "velocity");
  if (config_.external_contact_detection_enabled) {
    requireSize(measured_torque_nm, size(), "measured_torque_nm");
  } else if (!measured_torque_nm.empty()) {
    requireSize(measured_torque_nm, size(), "measured_torque_nm");
  }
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
  output.target_velocity.assign(size(), 0.0);
  if (impedance_controller_) {
    const auto filter_alpha = dt_s <= 0.0
        ? 0.0
        : 1.0 - std::exp(
              -dt_s / config_.velocity_lock_filter_time_constant_s);
    for (std::size_t index = 0; index < size(); ++index) {
      // HT feedback velocity contains occasional quantized spikes even while
      // position is nearly stationary. Match the reference implementation by
      // estimating the release signal from position differences, then filter
      // it before applying the end-effector Jacobian.
      const auto position_difference_velocity = dt_s > 0.0
          ? (position[index] - previous_position_[index]) / dt_s
          : 0.0;
      filtered_velocity_[index] +=
          filter_alpha *
          (position_difference_velocity - filtered_velocity_[index]);
    }
    previous_position_ = position;

    const auto acceleration_filter_alpha = dt_s <= 0.0
        ? 0.0
        : 1.0 - std::exp(
              -dt_s /
              config_.external_contact_acceleration_filter_time_constant_s);
    for (std::size_t index = 0; index < size(); ++index) {
      const auto raw_acceleration = dt_s > 0.0
          ? (filtered_velocity_[index] -
             previous_filtered_velocity_[index]) / dt_s
          : 0.0;
      filtered_acceleration_[index] +=
          acceleration_filter_alpha *
          (raw_acceleration - filtered_acceleration_[index]);
    }
    previous_filtered_velocity_ = filtered_velocity_;

    const auto jacobian = kinematics_model_->jacobian(position);
    if (jacobian.columns < size() ||
        jacobian.values.size() < 6 * jacobian.columns) {
      throw std::runtime_error(
          "kinematics model returned an invalid velocity-lock Jacobian");
    }
    std::array<double, 6> end_velocity{};
    for (std::size_t row = 0; row < end_velocity.size(); ++row) {
      for (std::size_t index = 0; index < size(); ++index) {
        end_velocity[row] +=
            jacobian.at(row, index) * filtered_velocity_[index];
      }
    }
    const auto linear_speed = std::hypot(
        end_velocity[0], end_velocity[1], end_velocity[2]);
    const auto angular_speed = std::hypot(
        end_velocity[3], end_velocity[4], end_velocity[5]);

    external_contact_valid_ =
        config_.external_contact_detection_enabled &&
        measured_torque_nm.size() == size();
    if (external_contact_valid_) {
      const auto expected_motor_torque = dynamics_model_->inverseDynamics(
          position, filtered_velocity_, filtered_acceleration_);
      if (expected_motor_torque.size() != size()) {
        throw std::runtime_error(
            "dynamics model returned invalid external-contact torque");
      }
      const auto residual_filter_alpha = dt_s <= 0.0
          ? 0.0
          : 1.0 - std::exp(
                -dt_s /
                config_.external_contact_residual_filter_time_constant_s);
      for (std::size_t index = 0; index < size(); ++index) {
        // Joint equation: M(q)qdd + C(q,dq)dq + g(q) = tau_motor + tau_ext.
        // The motor-current estimate supplies tau_motor; the remainder is the
        // generalized external torque seen at that joint.
        const auto raw_residual =
            expected_motor_torque[index] - measured_torque_nm[index];
        external_torque_residual_nm_[index] +=
            residual_filter_alpha *
            (raw_residual - external_torque_residual_nm_[index]);
      }

      // Learn only a static, locked bias. This absorbs URDF/current-sensor
      // offsets and a fixed tool payload without learning away a moving hand.
      const bool bias_learning_allowed =
          !velocity_lock_startup_ && !velocity_lock_following_ &&
          !velocity_lock_braking_ &&
          velocity_lock_state_duration_s_ >=
              config_.velocity_lock_minimum_hold_duration_s &&
          linear_speed <= config_.velocity_lock_linear_relock_m_s &&
          angular_speed <= config_.velocity_lock_angular_relock_rad_s;
      if (bias_learning_allowed) {
        const auto bias_alpha = dt_s <= 0.0
            ? 0.0
            : 1.0 - std::exp(
                  -dt_s /
                  config_.external_contact_bias_adaptation_time_constant_s);
        for (std::size_t index = 0; index < size(); ++index) {
          external_torque_bias_nm_[index] = std::clamp(
              external_torque_bias_nm_[index] +
                  bias_alpha *
                  (external_torque_residual_nm_[index] -
                   external_torque_bias_nm_[index]),
              -config_.external_contact_bias_limits_nm[index],
              config_.external_contact_bias_limits_nm[index]);
        }
      }

      external_contact_score_ = 0.0;
      for (std::size_t index = 0; index < size(); ++index) {
        const auto normalized = std::abs(
            external_torque_residual_nm_[index] -
            external_torque_bias_nm_[index]) /
            config_.external_contact_thresholds_nm[index];
        external_contact_score_ = std::max(
            external_contact_score_, normalized);
      }

      if (velocity_lock_startup_) {
        external_contact_active_ = false;
        external_contact_on_duration_s_ = 0.0;
        external_contact_off_duration_s_ = 0.0;
      } else if (external_contact_active_) {
        if (external_contact_score_ <=
            config_.external_contact_release_ratio) {
          external_contact_off_duration_s_ += dt_s;
          if (external_contact_off_duration_s_ >=
              config_.external_contact_off_duration_s) {
            external_contact_active_ = false;
            external_contact_on_duration_s_ = 0.0;
            external_contact_off_duration_s_ = 0.0;
          }
        } else {
          external_contact_off_duration_s_ = 0.0;
        }
      } else {
        if (external_contact_score_ >= 1.0) {
          external_contact_on_duration_s_ += dt_s;
          if (external_contact_on_duration_s_ >=
              config_.external_contact_on_duration_s) {
            external_contact_active_ = true;
            external_contact_on_duration_s_ = 0.0;
            external_contact_off_duration_s_ = 0.0;
          }
        } else {
          external_contact_on_duration_s_ = 0.0;
        }
      }
    } else {
      external_contact_active_ = false;
      external_contact_score_ = 0.0;
      external_contact_on_duration_s_ = 0.0;
      external_contact_off_duration_s_ = 0.0;
    }

    velocity_lock_state_duration_s_ += dt_s;
    bool joints_nearly_stopped = true;
    for (std::size_t index = 0; index < size(); ++index) {
      if (std::abs(filtered_velocity_[index]) >
          config_.velocity_lock_joint_relock_speed_limits_rad_s[index]) {
        joints_nearly_stopped = false;
        break;
      }
    }
    if (velocity_lock_startup_) {
      // The initial gravity/feedforward transition can move the arm a few
      // encoder counts.  Follow that transition without treating it as a
      // manual push, then capture the settled position as the first lock.
      velocity_lock_target_ = position;
      std::fill(velocity_lock_integral_nm_.begin(),
                velocity_lock_integral_nm_.end(), 0.0);
      if (velocity_lock_state_duration_s_ >=
          config_.velocity_lock_startup_duration_s) {
        velocity_lock_startup_ = false;
        velocity_lock_state_duration_s_ = 0.0;
        velocity_lock_quiet_duration_s_ = 0.0;
        velocity_lock_target_ = position;
        std::fill(filtered_velocity_.begin(), filtered_velocity_.end(), 0.0);
      }
    } else if (velocity_lock_following_) {
      // In FOLLOW the reference moves with the arm, so Kp does not pull it
      // back to the pose at which the controller was started.
      velocity_lock_target_ = position;
      std::fill(velocity_lock_integral_nm_.begin(),
                velocity_lock_integral_nm_.end(), 0.0);
      if (external_contact_valid_ && !external_contact_active_) {
        // Contact has disappeared, but the arm may still carry substantial
        // inertia. Enter damping-only BRAKING instead of freezing a spring
        // reference here; freezing now would pull the arm back after it stops.
        velocity_lock_following_ = false;
        velocity_lock_braking_ = true;
        velocity_lock_quiet_duration_s_ = 0.0;
        velocity_lock_state_duration_s_ = 0.0;
        velocity_lock_target_ = position;
        std::fill(filtered_acceleration_.begin(),
                  filtered_acceleration_.end(), 0.0);
      } else if (!external_contact_valid_ &&
                 linear_speed <= config_.velocity_lock_linear_relock_m_s &&
                 angular_speed <= config_.velocity_lock_angular_relock_rad_s &&
                 joints_nearly_stopped) {
        velocity_lock_quiet_duration_s_ += dt_s;
        if (velocity_lock_quiet_duration_s_ >=
            config_.velocity_lock_settle_duration_s) {
          velocity_lock_following_ = false;
          velocity_lock_quiet_duration_s_ = 0.0;
          velocity_lock_state_duration_s_ = 0.0;
          velocity_lock_target_ = position;
        }
      } else {
        velocity_lock_quiet_duration_s_ = 0.0;
      }

      // A small unknown payload may make the arm drift continuously after the
      // operator lets go, so the low-speed condition above may never become
      // true.  Periodically capture the current pose and hold it for a short
      // protected interval. If the operator is still pushing, normal release
      // detection resumes afterwards; if not, PD and the bounded integral
      // stop the drift and retain the new pose.
      if (velocity_lock_following_ &&
          velocity_lock_state_duration_s_ >=
              config_.velocity_lock_max_follow_duration_s) {
        velocity_lock_following_ = false;
        velocity_lock_braking_ = true;
        velocity_lock_quiet_duration_s_ = 0.0;
        velocity_lock_state_duration_s_ = 0.0;
        velocity_lock_target_ = position;
      }
    } else if (velocity_lock_braking_) {
      // Damping-only stop: Kp is zero and the position reference follows the
      // feedback.  Kd removes residual velocity without storing spring energy.
      velocity_lock_target_ = position;
      std::fill(velocity_lock_integral_nm_.begin(),
                velocity_lock_integral_nm_.end(), 0.0);

      if (external_contact_valid_ && external_contact_active_ &&
          velocity_lock_state_duration_s_ >=
              config_.velocity_lock_minimum_hold_duration_s) {
        // The operator resumed pushing before the arm stopped.
        velocity_lock_braking_ = false;
        velocity_lock_following_ = true;
        velocity_lock_quiet_duration_s_ = 0.0;
        velocity_lock_state_duration_s_ = 0.0;
      } else {
        const bool nearly_stopped =
            linear_speed <= config_.velocity_lock_linear_relock_m_s &&
            angular_speed <= config_.velocity_lock_angular_relock_rad_s &&
            joints_nearly_stopped;
        velocity_lock_quiet_duration_s_ = nearly_stopped
            ? velocity_lock_quiet_duration_s_ + dt_s
            : 0.0;
        const bool settled =
            velocity_lock_quiet_duration_s_ >=
            config_.velocity_lock_braking_settle_duration_s;
        const bool timed_out =
            velocity_lock_state_duration_s_ >=
            config_.velocity_lock_braking_max_duration_s;
        if (settled) {
          velocity_lock_braking_ = false;
          velocity_lock_quiet_duration_s_ = 0.0;
          velocity_lock_state_duration_s_ = 0.0;
          velocity_lock_target_ = position;
          // external_torque_bias is the slowly learned, static part of
          // (model torque - measured motor torque).  The holding command must
          // therefore use the opposite sign.  Preload only at the actual
          // BRAKING -> LOCKED transition; FOLLOW/BRAKING remain free of this
          // stored torque so manual dragging stays predictable.
          for (std::size_t index = 0; index < size(); ++index) {
            velocity_lock_integral_nm_[index] = std::clamp(
                -config_.velocity_lock_bias_preload_scales[index] *
                    external_torque_bias_nm_[index],
                -config_.velocity_lock_integral_limits_nm[index],
                config_.velocity_lock_integral_limits_nm[index]);
          }
        } else if (timed_out) {
          // A timeout is only an observation-window boundary.  Never freeze
          // a still-moving arm: keep damping and start a fresh window until
          // both TCP and all six joint speeds have actually settled.
          velocity_lock_quiet_duration_s_ = 0.0;
          velocity_lock_state_duration_s_ = 0.0;
        }
      }
    } else {
      const bool minimum_hold_complete =
          velocity_lock_state_duration_s_ >=
          config_.velocity_lock_minimum_hold_duration_s;
      const bool release_contact_confirmed =
          !external_contact_valid_ || external_contact_active_;
      if (minimum_hold_complete &&
          release_contact_confirmed &&
          (linear_speed >= config_.velocity_lock_linear_release_m_s ||
           angular_speed >= config_.velocity_lock_angular_release_rad_s)) {
        velocity_lock_following_ = true;
        velocity_lock_quiet_duration_s_ = 0.0;
        velocity_lock_state_duration_s_ = 0.0;
        velocity_lock_target_ = position;
        std::fill(velocity_lock_integral_nm_.begin(),
                  velocity_lock_integral_nm_.end(), 0.0);
      }

      // Integrate only while the lock remains active. On the release cycle
      // the accumulator has already been cleared above.
      if (!velocity_lock_following_ && !velocity_lock_braking_) {
        for (std::size_t index = 0; index < size(); ++index) {
          velocity_lock_integral_nm_[index] = std::clamp(
              velocity_lock_integral_nm_[index] +
                  config_.velocity_lock_ki[index] *
                  (velocity_lock_target_[index] - position[index]) * dt_s,
              -config_.velocity_lock_integral_limits_nm[index],
              config_.velocity_lock_integral_limits_nm[index]);
        }
      }
    }

    const auto& active_impedance = velocity_lock_braking_
        ? braking_impedance_controller_
        : impedance_controller_;
    const auto impedance = active_impedance->compute(
        JointImpedanceInput{position,
                            velocity,
                            velocity_lock_target_,
                            output.target_velocity,
                            torque_ff,
                            velocity_lock_integral_nm_});
    output.target_position = impedance.target_position;
    output.target_velocity = impedance.target_velocity;
    output.kp = impedance.kp;
    output.kd = impedance.kd;
    output.torque_ff = impedance.torque_ff_nm;
    output.velocity_lock_following = velocity_lock_following_;
    output.velocity_lock_braking = velocity_lock_braking_;
    output.velocity_lock_startup = velocity_lock_startup_;
    output.end_linear_speed_m_s = linear_speed;
    output.end_angular_speed_rad_s = angular_speed;
    output.external_contact_detection_enabled =
        config_.external_contact_detection_enabled;
    output.external_contact_active = external_contact_active_;
    output.external_contact_score = external_contact_score_;
    output.external_torque_residual_nm = external_torque_residual_nm_;
    output.external_torque_bias_nm = external_torque_bias_nm_;
    output.velocity_lock_integral_nm = velocity_lock_integral_nm_;
  } else {
    output.target_position = position;
    output.target_position[j4] = j4_hold_target_rad_;
    output.kp = config_.kp;
    output.kd = config_.kd;
    output.kp[j4] += j4_hold_blend_ * (config_.lock_kp - config_.kp[j4]);
    output.kd[j4] += j4_hold_blend_ * (config_.lock_kd - config_.kd[j4]);
    output.torque_ff = std::move(torque_ff);
    output.velocity_lock_integral_nm.assign(size(), 0.0);
    output.external_torque_residual_nm.assign(size(), 0.0);
    output.external_torque_bias_nm.assign(size(), 0.0);
  }
  output.model_gravity = std::move(model_gravity);
  output.applied_scales = applied_scales_;
  output.velocity_lock_enabled = config_.velocity_lock_enabled;
  output.applied_j4_bias_nm = applied_j4_bias_nm_;
  output.effective_j4_bias_nm = effective_bias;
  output.j4_hold_active = j4_hold_active_;
  output.j4_hold_target_rad = j4_hold_target_rad_;
  output.j4_hold_blend = j4_hold_blend_;
  output.j4_hold_integral_nm = j4_hold_integral_nm_;
  return output;
}

}  // namespace wit::control

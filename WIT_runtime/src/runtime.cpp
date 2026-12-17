#include "wit/runtime/runtime.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace wit::runtime {
namespace {

bool isCommandingState(RuntimeState state) noexcept {
  return state == RuntimeState::active ||
         state == RuntimeState::transitioning;
}

bool isPoweredState(RuntimeState state) noexcept {
  return isCommandingState(state) || state == RuntimeState::protective_hold;
}

}  // namespace

RuntimeCore::RuntimeCore(
    RuntimeConfig config,
    std::unique_ptr<wit::core::IMotorBackend> hardware)
    : config_(config),
      hardware_(std::move(hardware)),
      control_loop_(config.control_rate_hz,
                    [this](Clock::time_point now) { runControlCycle(now); }) {
  if (config_.watchdog_timeout.count() <= 0) {
    throw std::invalid_argument("watchdog timeout must be positive");
  }
  if (!std::isfinite(config_.control_rate_hz) ||
      config_.control_rate_hz <= 0.0) {
    throw std::invalid_argument("control rate must be positive");
  }
  if (config_.feedback_timeout.count() <= 0 ||
      config_.feedback_startup_grace.count() <= 0 ||
      config_.max_receive_frames_per_cycle == 0 ||
      config_.speed_confirmation_samples == 0) {
    throw std::invalid_argument("feedback timing must be positive");
  }
}

RuntimeCore::~RuntimeCore() { shutdown(); }

void RuntimeCore::start() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (state_ != RuntimeState::stopped) {
      throw std::logic_error("runtime has already started");
    }
    if (config_.hardware_enabled && (!hardware_ || !hardware_->isOpen())) {
      throw std::runtime_error("hardware mode requires an open motor backend");
    }
    state_ = RuntimeState::ready;
    next_idle_feedback_request_ = Clock::time_point{};
    fault_.clear();
  }
  try {
    control_loop_.start();
  } catch (...) {
    std::lock_guard<std::mutex> lock(mutex_);
    state_ = RuntimeState::stopped;
    throw;
  }
}

void RuntimeCore::configureJoint(
    std::uint8_t motor_id,
    std::uint16_t feedback_id,
    const wit::core::MotionLimits& motion_limits,
    const JointSafetyLimit& safety_limits,
    const JointCalibration& calibration) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (isPoweredState(state_)) {
    throw std::logic_error("cannot reconfigure an active runtime");
  }
  if (motor_id == 0 || feedback_id == 0 ||
      !(motion_limits.position_max > 0.0) ||
      !(motion_limits.velocity_max > 0.0) ||
      !(motion_limits.torque_max > 0.0) ||
      !(safety_limits.position_min < safety_limits.position_max) ||
      !(safety_limits.hard_speed_rad_s > 0.0) ||
      !(safety_limits.driver_temperature_limit_c > 0.0) ||
      !(safety_limits.motor_temperature_limit_c > 0.0) ||
      !(safety_limits.position_tolerance_rad >= 0.0) ||
      !(safety_limits.command_velocity_max_rad_s > 0.0) ||
      (std::isfinite(safety_limits.command_velocity_max_rad_s) &&
       safety_limits.command_velocity_max_rad_s > motion_limits.velocity_max) ||
      (calibration.direction != -1 && calibration.direction != 1) ||
      !std::isfinite(calibration.zero_offset_rad)) {
    throw std::invalid_argument("invalid joint runtime configuration");
  }
  const auto raw_lower = calibration.zero_offset_rad +
      calibration.direction * safety_limits.position_min;
  const auto raw_upper = calibration.zero_offset_rad +
      calibration.direction * safety_limits.position_max;
  if (std::abs(raw_lower) > motion_limits.position_max ||
      std::abs(raw_upper) > motion_limits.position_max) {
    throw std::invalid_argument(
        "calibrated joint limits exceed the motor wire range");
  }
  if (hardware_) {
    hardware_->configureMotor(motor_id, feedback_id, motion_limits);
  }
  motion_limits_[motor_id] = motion_limits;
  safety_limits_[motor_id] = safety_limits;
  calibrations_[motor_id] = calibration;
}

void RuntimeCore::configurePositionVelocityCompensation(
    std::uint8_t motor_id,
    const PositionVelocityCompensation& compensation) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (isPoweredState(state_)) {
    throw std::logic_error(
        "cannot configure POS_VEL compensation while active");
  }
  if (motion_limits_.find(motor_id) == motion_limits_.end()) {
    throw std::logic_error(
        "POS_VEL compensation requires a configured joint");
  }
  const auto bias = compensation.position_bias_rad;
  const auto start = compensation.fade_start_abs_position_rad;
  const auto full = compensation.fade_full_abs_position_rad;
  if (!std::isfinite(bias) || !std::isfinite(start) ||
      !std::isfinite(full) || start < 0.0 || full < 0.0 ||
      (bias != 0.0 && !(full > start))) {
    throw std::invalid_argument("invalid POS_VEL compensation profile");
  }
  position_velocity_compensations_[motor_id] = compensation;
}

void RuntimeCore::attachGravityController(
    std::unique_ptr<wit::control::GravityClosedLoopController> controller,
    const std::vector<std::uint8_t>& motor_ids) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (isPoweredState(state_)) {
    throw std::logic_error("cannot attach a controller while active");
  }
  if (!controller || motor_ids.empty() ||
      controller->size() != motor_ids.size()) {
    throw std::invalid_argument("gravity controller axis mapping is invalid");
  }
  std::vector<std::uint8_t> unique;
  for (const auto motor_id : motor_ids) {
    if (std::find(unique.begin(), unique.end(), motor_id) != unique.end()) {
      throw std::invalid_argument("gravity controller has duplicate motor ids");
    }
    unique.push_back(motor_id);
  }
  gravity_controller_ = std::move(controller);
  gravity_motor_ids_ = unique;
  last_gravity_output_.reset();
  gravity_control_enabled_ = true;
}

std::map<std::uint8_t, RuntimeFeedback> RuntimeCore::probeDisabledFeedback(
    const std::vector<std::uint8_t>& motor_ids,
    std::chrono::milliseconds timeout) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (state_ != RuntimeState::ready || !config_.hardware_enabled ||
      !hardware_ || !hardware_->isOpen()) {
    throw std::logic_error("hardware runtime must be ready before probing");
  }
  if (motor_ids.empty()) {
    throw std::invalid_argument("feedback probe requires at least one motor");
  }
  return probeDisabledFeedbackLocked(motor_ids, timeout);
}

std::map<std::uint8_t, RuntimeFeedback> RuntimeCore::prepareGravityControl(
    std::chrono::milliseconds timeout,
    const std::vector<std::uint8_t>& auxiliary_motor_ids) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (state_ != RuntimeState::ready || !config_.hardware_enabled ||
      !hardware_ || !hardware_->isOpen()) {
    throw std::logic_error("hardware runtime must be ready before preparation");
  }
  if (!gravity_controller_ || gravity_motor_ids_.empty()) {
    throw std::logic_error("gravity controller is not attached");
  }
  auto probe_motor_ids = gravity_motor_ids_;
  for (const auto motor_id : auxiliary_motor_ids) {
    if (std::find(probe_motor_ids.begin(), probe_motor_ids.end(), motor_id) !=
        probe_motor_ids.end()) {
      throw std::invalid_argument(
          "gravity auxiliary motor IDs must be unique and separate");
    }
    probe_motor_ids.push_back(motor_id);
  }
  const auto result = probeDisabledFeedbackLocked(probe_motor_ids, timeout);
  std::vector<double> positions;
  std::vector<double> velocities;
  std::vector<double> torques;
  positions.reserve(gravity_motor_ids_.size());
  velocities.reserve(gravity_motor_ids_.size());
  torques.reserve(gravity_motor_ids_.size());
  for (const auto motor_id : gravity_motor_ids_) {
    const auto& sample = result.at(motor_id);
    positions.push_back(sample.motion.position);
    velocities.push_back(sample.motion.velocity);
    torques.push_back(sample.motion.torque);
  }
  gravity_controller_->reset(positions);
  gravity_control_enabled_ = true;
  const auto output = gravity_controller_->update(
      positions, velocities, torques, 0.0, 0.0);
  last_gravity_output_ = output;
  for (std::size_t index = 0; index < gravity_motor_ids_.size(); ++index) {
    const auto motor_id = gravity_motor_ids_[index];
    wit::core::JointCommand command;
    command.motor_id = motor_id;
    command.mode = wit::core::ControlMode::mit;
    command.position = output.target_position[index];
    command.velocity = output.target_velocity[index];
    command.kp = output.kp[index];
    command.kd = output.kd[index];
    command.torque_ff = output.torque_ff[index];
    validateCommandLocked(command, motion_limits_.at(motor_id));
    latched_commands_[motor_id] =
        LatchedCommand{command, motion_limits_.at(motor_id)};
  }
  // Auxiliary actuators share the vendor packet but are not arm gravity
  // degrees of freedom. Own them explicitly with a zero-effort MIT command
  // instead of relying on zero-filled packet padding.
  for (const auto motor_id : auxiliary_motor_ids) {
    const auto limits = motion_limits_.find(motor_id);
    if (limits == motion_limits_.end()) {
      throw std::logic_error(
          "gravity auxiliary motor has no configured motion limits");
    }
    wit::core::JointCommand command;
    command.motor_id = motor_id;
    command.mode = wit::core::ControlMode::mit;
    command.position = result.at(motor_id).motion.position;
    command.velocity = 0.0;
    command.kp = 0.0;
    command.kd = 0.0;
    command.torque_ff = 0.0;
    validateCommandLocked(command, limits->second);
    latched_commands_[motor_id] = LatchedCommand{command, limits->second};
  }
  return result;
}

void RuntimeCore::activate(const std::vector<std::uint8_t>& motor_ids,
                           CommandLossPolicy command_loss_policy) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (state_ != RuntimeState::ready && state_ != RuntimeState::active) {
    throw std::logic_error("runtime must be ready or active before activation");
  }
  if (!config_.hardware_enabled) {
    throw std::logic_error("C++ hardware activation gate is closed");
  }
  if (!hardware_ || !hardware_->isOpen()) {
    throw std::runtime_error("WIT hardware is not available");
  }
  if (motor_ids.empty()) {
    throw std::invalid_argument("activation requires at least one motor");
  }

  std::vector<std::uint8_t> unique_ids;
  unique_ids.reserve(motor_ids.size());
  for (const auto motor_id : motor_ids) {
    if (std::find(unique_ids.begin(), unique_ids.end(), motor_id) !=
        unique_ids.end()) {
      throw std::invalid_argument("activation contains a duplicate motor id");
    }
    if (latched_commands_.find(motor_id) == latched_commands_.end()) {
      throw std::logic_error(
          "every motor requires a preloaded command before activation");
    }
    if (std::find(active_motors_.begin(), active_motors_.end(), motor_id) ==
        active_motors_.end()) {
      unique_ids.push_back(motor_id);
    }
  }

  if (unique_ids.empty()) {
    last_heartbeat_ = Clock::now();
    return;
  }

  try {
    // Preload every target while the drives are disabled. This prevents an
    // enable-before-target transient on a supported arm.
    for (const auto motor_id : unique_ids) {
      dispatchLatchedLocked(motor_id);
    }
    for (const auto motor_id : unique_ids) {
      hardware_->enable(motor_id);
      active_motors_.push_back(motor_id);
      reported_overspeed_counts_[motor_id] = 0;
      derived_overspeed_counts_[motor_id] = 0;
    }
    hardware_->flushCommands();
  } catch (...) {
    enterFaultLocked("motor activation failed");
    throw;
  }
  last_heartbeat_ = Clock::now();
  active_since_ = last_heartbeat_;
  gravity_started_ = last_heartbeat_;
  last_gravity_update_ = last_heartbeat_;
  command_loss_policy_ = command_loss_policy;
  state_ = RuntimeState::active;
}

void RuntimeCore::beginControlledTransition() {
  std::lock_guard<std::mutex> lock(mutex_);
  if ((state_ != RuntimeState::active && state_ != RuntimeState::protective_hold) ||
      active_motors_.empty()) {
    throw std::logic_error(
        "controlled transition requires an active motor group");
  }
  gravity_control_enabled_ = false;
  state_ = RuntimeState::transitioning;
  last_heartbeat_ = Clock::now();
}

void RuntimeCore::completeControlledTransition() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (state_ != RuntimeState::transitioning || active_motors_.empty()) {
    throw std::logic_error(
        "only an active controlled transition can be completed");
  }
  state_ = RuntimeState::active;
  last_heartbeat_ = Clock::now();
}

bool RuntimeCore::tryProtectiveHold() {
  std::lock_guard<std::mutex> lock(mutex_);
  return tryHoldPositionLocked(Clock::now());
}

void RuntimeCore::deactivate(const std::vector<std::uint8_t>& motor_ids) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (state_ != RuntimeState::ready && !isPoweredState(state_) &&
      state_ != RuntimeState::fault) {
    throw std::logic_error("runtime is not available for deactivation");
  }
  for (auto requested = motor_ids.rbegin(); requested != motor_ids.rend();
       ++requested) {
    const auto active = std::find(
        active_motors_.begin(), active_motors_.end(), *requested);
    if (active == active_motors_.end()) {
      continue;
    }
    if (hardware_ && hardware_->isOpen()) {
      hardware_->disable(*requested);
    }
    active_motors_.erase(active);
    latched_commands_.erase(*requested);
    feedback_.erase(*requested);
    reported_overspeed_counts_.erase(*requested);
    derived_overspeed_counts_.erase(*requested);
  }
  if (hardware_ && hardware_->isOpen()) {
    hardware_->flushCommands();
  }
  if (active_motors_.empty() && isPoweredState(state_)) {
    command_loss_policy_ = CommandLossPolicy::disable;
    state_ = RuntimeState::ready;
  }
}

void RuntimeCore::deactivateAll() {
  std::lock_guard<std::mutex> lock(mutex_);
  disableActiveLocked();
  latched_commands_.clear();
  feedback_.clear();
  reported_overspeed_counts_.clear();
  derived_overspeed_counts_.clear();
  if (isPoweredState(state_)) {
    state_ = RuntimeState::ready;
  }
}

void RuntimeCore::stopGravityControl() {
  std::lock_guard<std::mutex> lock(mutex_);
  // The control loop takes this same lock. Disable gravity generation before
  // touching the active group so no later cycle can recreate MIT commands
  // after the drives have been stopped.
  gravity_control_enabled_ = false;
  disableActiveLocked();
  latched_commands_.clear();
  gravity_controller_.reset();
  last_gravity_output_.reset();
  gravity_motor_ids_.clear();
  gravity_started_ = Clock::time_point{};
  last_gravity_update_ = Clock::time_point{};
  // Keep feedback_ intact: the ready-state polling loop refreshes it as
  // disabled feedback, so ROS/Web monitoring remains available until the
  // operator explicitly enables POS_VEL again.
  if (isPoweredState(state_)) {
    state_ = RuntimeState::ready;
  }
}

void RuntimeCore::heartbeat(Clock::time_point now) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (isCommandingState(state_)) {
    last_heartbeat_ = now;
  }
}

void RuntimeCore::sendMit(
    std::uint8_t motor_id, const wit::core::JointCommand& command,
    const wit::core::MotionLimits& limits) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (state_ != RuntimeState::ready && !isCommandingState(state_)) {
    throw std::logic_error("runtime is not ready for a MIT command");
  }
  if (command.mode != wit::core::ControlMode::mit) {
    throw std::invalid_argument("runtime only latches MIT commands here");
  }
  if (isCommandingState(state_) &&
      std::find(active_motors_.begin(), active_motors_.end(), motor_id) ==
          active_motors_.end()) {
    throw std::logic_error("motor is not part of the active command group");
  }
  validateCommandLocked(command, limits);
  latched_commands_[motor_id] = LatchedCommand{command, limits};
  if (isCommandingState(state_)) {
    last_heartbeat_ = Clock::now();
  }
}

void RuntimeCore::sendMitGroup(
    const std::vector<wit::core::JointCommand>& commands,
    const std::vector<wit::core::MotionLimits>& limits) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (commands.empty() || commands.size() != limits.size()) {
    throw std::invalid_argument("MIT command group has an invalid layout");
  }
  if (state_ != RuntimeState::ready && !isCommandingState(state_)) {
    throw std::logic_error("runtime is not ready for a MIT command group");
  }

  std::vector<std::uint8_t> seen;
  seen.reserve(commands.size());
  for (std::size_t index = 0; index < commands.size(); ++index) {
    const auto& command = commands[index];
    if (command.mode != wit::core::ControlMode::mit) {
      throw std::invalid_argument("MIT command group contains another mode");
    }
    if (std::find(seen.begin(), seen.end(), command.motor_id) != seen.end()) {
      throw std::invalid_argument("MIT command group contains a duplicate motor");
    }
    if (isCommandingState(state_) &&
        std::find(active_motors_.begin(), active_motors_.end(),
                  command.motor_id) == active_motors_.end()) {
      throw std::logic_error("MIT group motor is not active");
    }
    validateCommandLocked(command, limits[index]);
    seen.push_back(command.motor_id);
  }

  for (std::size_t index = 0; index < commands.size(); ++index) {
    latched_commands_[commands[index].motor_id] =
        LatchedCommand{commands[index], limits[index]};
  }
  if (isCommandingState(state_)) {
    last_heartbeat_ = Clock::now();
  }
}

void RuntimeCore::sendPositionVelocity(
    std::uint8_t motor_id, double position, double velocity_limit) {
  sendPositionVelocity(motor_id, position, velocity_limit, std::nullopt);
}

void RuntimeCore::sendPositionVelocity(
    std::uint8_t motor_id, double position, double velocity_limit,
    std::optional<double> torque_limit_nm) {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto command = preparePositionVelocityLocked(
      motor_id, position, velocity_limit, torque_limit_nm, false);
  latched_commands_[motor_id] = command;
  if (isCommandingState(state_)) {
    last_heartbeat_ = Clock::now();
  }
}

void RuntimeCore::sendArmPositionVelocity(
    const std::vector<double>& positions,
    const std::vector<double>& velocity_limits,
    bool measured_hold) {
  std::lock_guard<std::mutex> lock(mutex_);
  std::array<LatchedCommand, 6> staged{};
  if (state_ != RuntimeState::active ||
      positions.size() != staged.size() || velocity_limits.size() != staged.size()) {
    throw std::logic_error("arm POS_VEL requires six active joints");
  }
  for (std::size_t index = 0; index < staged.size(); ++index) {
    const auto id = static_cast<std::uint8_t>(index + 1);
    const auto& previous = latched_commands_.at(id).command;
    if (previous.mode != wit::core::ControlMode::position_velocity) {
      throw std::logic_error("arm POS_VEL requires an existing POS_VEL hold");
    }
    staged[index] = preparePositionVelocityLocked(
        id, positions[index], velocity_limits[index],
        previous.posvel_torque_limit_nm, measured_hold);
  }
  for (const auto& joint : staged) {
    latched_commands_.at(joint.command.motor_id) = joint;
  }
}

RuntimeCore::LatchedCommand RuntimeCore::preparePositionVelocityLocked(
    std::uint8_t motor_id, double position, double velocity_limit,
    std::optional<double> torque_limit_nm, bool measured_hold) const {
  if (state_ != RuntimeState::ready && !isCommandingState(state_)) {
    throw std::logic_error("runtime is not ready for a POS_VEL command");
  }
  if (isCommandingState(state_) &&
      std::find(active_motors_.begin(), active_motors_.end(), motor_id) ==
          active_motors_.end()) {
    throw std::logic_error("motor is not part of the active command group");
  }
  const auto limits = motion_limits_.find(motor_id);
  if (limits == motion_limits_.end()) {
    throw std::logic_error("POS_VEL motor has no configured motion limits");
  }
  if (torque_limit_nm &&
      (!hardware_->capabilities().posvel_torque_limit ||
       !std::isfinite(*torque_limit_nm) || *torque_limit_nm <= 0.0 ||
       *torque_limit_nm > limits->second.torque_max)) {
    throw std::invalid_argument("unsupported or invalid POS_VEL torque limit");
  }
  wit::core::JointCommand command;
  command.motor_id = motor_id;
  command.mode = wit::core::ControlMode::position_velocity;
  command.posvel_torque_limit_nm = torque_limit_nm;
  command.position = position;
  const auto compensation =
      position_velocity_compensations_.find(motor_id);
  if (!measured_hold && compensation != position_velocity_compensations_.end() &&
      compensation->second.position_bias_rad != 0.0) {
    const auto& profile = compensation->second;
    const auto normalized = std::clamp(
        (std::abs(position) - profile.fade_start_abs_position_rad) /
            (profile.fade_full_abs_position_rad -
             profile.fade_start_abs_position_rad),
        0.0, 1.0);
    const auto blend = normalized * normalized * normalized *
        (10.0 - 15.0 * normalized +
         6.0 * normalized * normalized);
    const auto safety = safety_limits_.find(motor_id);
    if (safety == safety_limits_.end()) {
      throw std::logic_error(
          "POS_VEL compensation requires configured safety limits");
    }
    command.position = std::clamp(
        position + profile.position_bias_rad * blend,
        safety->second.position_min, safety->second.position_max);
  }
  // The compact POS_VEL frame stores its positive velocity limit in the
  // generic command velocity field.
  command.velocity = velocity_limit;
  validateCommandLocked(command, limits->second);
  return LatchedCommand{command, limits->second};
}

void RuntimeCore::sendVelocity(std::uint8_t motor_id, double velocity) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (state_ != RuntimeState::ready && !isCommandingState(state_)) {
    throw std::logic_error("runtime is not ready for a velocity command");
  }
  if (isCommandingState(state_) &&
      std::find(active_motors_.begin(), active_motors_.end(), motor_id) ==
          active_motors_.end()) {
    throw std::logic_error("motor is not part of the active command group");
  }
  const auto limits = motion_limits_.find(motor_id);
  if (limits == motion_limits_.end()) {
    throw std::logic_error("velocity motor has no configured motion limits");
  }
  wit::core::JointCommand command;
  command.motor_id = motor_id;
  command.mode = wit::core::ControlMode::velocity;
  command.velocity = velocity;
  validateCommandLocked(command, limits->second);
  latched_commands_[motor_id] = LatchedCommand{command, limits->second};
  if (isCommandingState(state_)) {
    last_heartbeat_ = Clock::now();
  }
}

void RuntimeCore::clearMotorError(std::uint8_t motor_id) {
  std::lock_guard<std::mutex> lock(mutex_);
  // Some vendor transports aggregate all motors on one packet. A reset for
  // one axis changes that shared packet's mode, so no other axis may remain
  // active while clearing an error.
  const bool resettable_state =
      state_ == RuntimeState::ready || state_ == RuntimeState::fault;
  if (!resettable_state || !active_motors_.empty()) {
    throw std::logic_error(
        "all motors must be disabled before clearing errors");
  }
  if (!hardware_ || !hardware_->isOpen()) {
    throw std::runtime_error("WIT hardware is not available");
  }
  hardware_->clearError(motor_id);
  hardware_->flushCommands();
}

void RuntimeCore::setMotorZero(std::uint8_t motor_id) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (state_ != RuntimeState::ready || !active_motors_.empty()) {
    throw std::logic_error("all motors must be disabled before setting zero");
  }
  hardware_->setZero(motor_id);
  hardware_->flushCommands();
  feedback_.erase(motor_id);
}

void RuntimeCore::setAllMotorZeros(
    const std::vector<std::uint8_t>& motor_ids) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (state_ != RuntimeState::ready || !active_motors_.empty()) {
    throw std::logic_error("all motors must be disabled before setting zero");
  }
  if (motor_ids.empty()) {
    throw std::invalid_argument("all-motor zero requires at least one motor");
  }
  hardware_->setAllZeros(motor_ids);
  hardware_->flushCommands();
  for (const auto motor_id : motor_ids) {
    feedback_.erase(motor_id);
  }
}

void RuntimeCore::storeMotorParameters(std::uint8_t motor_id) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (state_ != RuntimeState::ready || !active_motors_.empty()) {
    throw std::logic_error("all motors must be disabled before storing parameters");
  }
  hardware_->storeParameters(motor_id);
  hardware_->flushCommands();
}

void RuntimeCore::recoverFromFault() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (state_ != RuntimeState::fault) {
    return;
  }
  if (!active_motors_.empty() || !hardware_ || !hardware_->isOpen()) {
    throw std::logic_error("faulted runtime cannot be recovered safely");
  }
  latched_commands_.clear();
  feedback_.clear();
  fault_.clear();
  state_ = RuntimeState::ready;
}

void RuntimeCore::validateCommandLocked(
    const wit::core::JointCommand& command,
    const wit::core::MotionLimits& limits) const {
  const auto safety = safety_limits_.find(command.motor_id);
  if (safety == safety_limits_.end()) {
    throw std::logic_error("command motor has no configured safety limits");
  }
  if (command.mode != wit::core::ControlMode::velocity &&
      (!std::isfinite(command.position) ||
       command.position < safety->second.position_min ||
       command.position > safety->second.position_max)) {
    throw std::invalid_argument("command position is outside the joint limit");
  }
  if (command.mode == wit::core::ControlMode::mit) {
    if (!std::isfinite(command.velocity) ||
        std::abs(command.velocity) > limits.velocity_max ||
        !std::isfinite(command.kp) || command.kp < 0.0 ||
        command.kp > 500.0 || !std::isfinite(command.kd) ||
        command.kd < 0.0 || command.kd > 5.0 ||
        !std::isfinite(command.torque_ff) ||
        std::abs(command.torque_ff) > limits.torque_max) {
      throw std::invalid_argument("MIT command exceeds its wire limits");
    }
    return;
  }
  if (command.mode == wit::core::ControlMode::position_velocity) {
    if (!std::isfinite(command.velocity) || command.velocity <= 0.0 ||
        command.velocity > limits.velocity_max) {
      throw std::invalid_argument("POS_VEL velocity limit is invalid");
    }
    return;
  }
  if (command.mode == wit::core::ControlMode::velocity) {
    if (!std::isfinite(command.velocity) ||
        std::abs(command.velocity) > limits.velocity_max) {
      throw std::invalid_argument("velocity command exceeds its wire limits");
    }
    return;
  }
  throw std::invalid_argument("runtime command mode is not implemented");
}

void RuntimeCore::dispatchLatchedLocked(std::uint8_t motor_id) {
  const auto found = latched_commands_.find(motor_id);
  if (found == latched_commands_.end()) {
    throw std::logic_error("motor has no latched command");
  }
  const auto& latched = found->second;
  const auto hardware_command = toHardwareCommandLocked(latched.command);
  if (latched.command.mode == wit::core::ControlMode::mit) {
    hardware_->sendMit(motor_id, hardware_command, latched.limits);
  } else if (latched.command.mode ==
             wit::core::ControlMode::position_velocity) {
    hardware_->sendPositionVelocity(motor_id, hardware_command);
  } else if (latched.command.mode == wit::core::ControlMode::velocity) {
    hardware_->sendVelocity(motor_id, hardware_command);
  } else {
    throw std::logic_error("latched command mode is not implemented");
  }
}

wit::core::JointCommand RuntimeCore::toHardwareCommandLocked(
    const wit::core::JointCommand& command) const {
  const auto found = calibrations_.find(command.motor_id);
  if (found == calibrations_.end()) {
    throw std::logic_error("command motor has no joint calibration");
  }
  const auto& calibration = found->second;
  auto result = command;
  if (command.mode != wit::core::ControlMode::velocity) {
    result.position = calibration.zero_offset_rad +
        calibration.direction * command.position;
  }
  if (command.mode != wit::core::ControlMode::position_velocity) {
    result.velocity = calibration.direction * command.velocity;
  }
  if (command.mode == wit::core::ControlMode::mit) {
    result.torque_ff = calibration.direction * command.torque_ff;
  }
  return result;
}

void RuntimeCore::tick(Clock::time_point now) {
  std::lock_guard<std::mutex> lock(mutex_);
  tickLocked(now);
}

void RuntimeCore::tickLocked(Clock::time_point now) noexcept {
  if (!isCommandingState(state_)) {
    return;
  }
  if (now - last_heartbeat_ > config_.watchdog_timeout) {
    if (state_ == RuntimeState::active && tryHoldPositionLocked(now)) {
      return;
    }
    enterFaultLocked("command watchdog expired");
  }
}

bool RuntimeCore::tryHoldPositionLocked(Clock::time_point now) noexcept {
  if (state_ == RuntimeState::protective_hold) {
    return true;
  }
  if (!isCommandingState(state_) ||
      command_loss_policy_ != CommandLossPolicy::hold_position ||
      !hardware_ || !hardware_->isOpen() || active_motors_.empty()) {
    return false;
  }
  try {
    validateFeedbackLocked(now);
  } catch (...) {
    return false;
  }
  // Even during startup grace the handoff needs fresh, enabled feedback on every axis.
  for (const auto motor_id : active_motors_) {
    const auto sample = feedback_.find(motor_id);
    const auto latched = latched_commands_.find(motor_id);
    if (sample == feedback_.end() || sample->second.motion.status_code != 1 ||
        now - sample->second.received_at > config_.feedback_timeout ||
        !std::isfinite(sample->second.motion.position) ||
        latched == latched_commands_.end() ||
        latched->second.command.mode != wit::core::ControlMode::position_velocity) {
      return false;
    }
  }
  // Discard the interrupted trajectory. Freeze targets once, in calibrated joint coordinates.
  for (const auto motor_id : active_motors_) {
    latched_commands_.at(motor_id).command.position = feedback_.at(motor_id).motion.position;
  }
  gravity_control_enabled_ = false;
  state_ = RuntimeState::protective_hold;
  return true;
}

void RuntimeCore::runControlCycle(Clock::time_point now) noexcept {
  std::lock_guard<std::mutex> lock(mutex_);
  tickLocked(now);
  if (!hardware_) {
    return;
  }
  if (!isPoweredState(state_)) {
    if (state_ == RuntimeState::ready && config_.idle_feedback_interval.count() > 0 &&
        hardware_->isOpen()) {
      try {
        if (now >= next_idle_feedback_request_) {
          next_idle_feedback_request_ = now + config_.idle_feedback_interval;
          hardware_->requestFeedback();
        }
        drainFeedbackLocked(now);
      } catch (const std::exception& error) {
        enterFaultLocked(std::string("idle feedback failed: ") + error.what());
      } catch (...) {
        enterFaultLocked("idle feedback failed");
      }
    }
    return;
  }
  try {
    hardware_->requestFeedback();
    drainFeedbackLocked(now);
    validateFeedbackLocked(now);
    updateGravityControlLocked(now);
    for (const auto motor_id : active_motors_) {
      const auto found = latched_commands_.find(motor_id);
      if (found == latched_commands_.end()) {
        enterFaultLocked("active motor has no latched command");
        return;
      }
      dispatchLatchedLocked(motor_id);
    }
    hardware_->flushCommands();
  } catch (const std::exception& error) {
    enterFaultLocked(std::string("control-cycle transport failure: ") +
                     error.what());
  } catch (...) {
    enterFaultLocked("control-cycle transport failure");
  }
}

void RuntimeCore::drainFeedbackLocked(Clock::time_point now) {
  for (std::size_t count = 0;
       count < config_.max_receive_frames_per_cycle; ++count) {
    const auto feedback =
        hardware_->receiveFeedback(std::chrono::milliseconds(0));
    if (!feedback.has_value()) {
      return;
    }
    consumeFeedbackLocked(*feedback, now);
  }
}

double RuntimeCore::unwrapPositionLocked(
    std::uint8_t motor_id, double raw_position) const {
  const auto safety = safety_limits_.find(motor_id);
  if (safety == safety_limits_.end()) {
    throw std::runtime_error("feedback has no joint safety mapping");
  }
  const auto calibration = calibrations_.find(motor_id);
  if (calibration == calibrations_.end()) {
    throw std::runtime_error("feedback has no joint calibration mapping");
  }
  const auto model_position = calibration->second.direction *
      (raw_position - calibration->second.zero_offset_rad);
  constexpr double two_pi = 6.28318530717958647692;
  const auto lower = safety->second.position_min;
  const auto upper = safety->second.position_max;
  const auto tolerance = safety->second.position_tolerance_rad;
  const auto center = (lower + upper) * 0.5;
  std::optional<double> best;
  for (int turns = -4; turns <= 4; ++turns) {
    const auto candidate = model_position + turns * two_pi;
    if (candidate < lower - tolerance || candidate > upper + tolerance) {
      continue;
    }
    if (!best.has_value() ||
        std::abs(candidate - center) < std::abs(*best - center)) {
      best = candidate;
    }
  }
  if (!best.has_value()) {
    std::ostringstream message;
    message << "J" << static_cast<int>(motor_id)
            << " raw feedback " << raw_position << " cannot map into ["
            << lower << ", " << upper << "]";
    throw std::runtime_error(message.str());
  }
  return std::clamp(*best, lower, upper);
}

void RuntimeCore::consumeFeedbackLocked(
    const wit::core::MotionFeedback& feedback, Clock::time_point now) {
  const auto motor_id = feedback.motor_id;
  if (motor_id == 0 || motion_limits_.find(motor_id) == motion_limits_.end()) {
    return;
  }
  auto motion = feedback;
  motion.position = unwrapPositionLocked(motor_id, motion.position);
  const auto direction = calibrations_.at(motor_id).direction;
  motion.velocity *= direction;
  motion.torque *= direction;
  double derived_velocity = 0.0;
  double received_interval = 0.0;
  double source_interval = 0.0;
  const auto previous = feedback_.find(motor_id);
  if (previous != feedback_.end()) {
    received_interval = std::chrono::duration<double>(
        now - previous->second.received_at).count();
    if (motion.sample_time_s > 0.0 &&
        previous->second.motion.sample_time_s > 0.0) {
      source_interval =
          motion.sample_time_s - previous->second.motion.sample_time_s;
    }
    const auto velocity_interval = source_interval >= 0.001
        ? source_interval
        : received_interval;
    if (velocity_interval >= 0.001) {
      derived_velocity =
          (motion.position - previous->second.motion.position) /
          velocity_interval;
    }
  }
  const auto active = std::find(
      active_motors_.begin(), active_motors_.end(), motor_id);
  auto& reported_overspeed_count = reported_overspeed_counts_[motor_id];
  auto& derived_overspeed_count = derived_overspeed_counts_[motor_id];
  if (active != active_motors_.end() &&
      std::abs(motion.velocity) >
          safety_limits_.at(motor_id).hard_speed_rad_s) {
    ++reported_overspeed_count;
  }
  else {
    reported_overspeed_count = 0;
  }
  if (active != active_motors_.end() &&
      std::abs(derived_velocity) >
          safety_limits_.at(motor_id).hard_speed_rad_s) {
    ++derived_overspeed_count;
  }
  else {
    derived_overspeed_count = 0;
  }
  const auto selected_velocity =
      std::abs(derived_velocity) > std::abs(motion.velocity)
          ? derived_velocity
          : motion.velocity;
  feedback_[motor_id] = RuntimeFeedback{
      motion, derived_velocity, std::abs(selected_velocity), now,
      received_interval, source_interval, reported_overspeed_count,
      derived_overspeed_count, feedback.position};
}

void RuntimeCore::validateFeedbackLocked(Clock::time_point now) {
  const bool grace_finished =
      state_ == RuntimeState::protective_hold ||
      now - active_since_ > config_.feedback_startup_grace;
  for (const auto motor_id : active_motors_) {
    const auto found = feedback_.find(motor_id);
    if (found == feedback_.end()) {
      if (grace_finished) {
        throw std::runtime_error(
            "J" + std::to_string(motor_id) +
            " missing motion feedback while active");
      }
      continue;
    }
    const auto& sample = found->second;
    const auto& safety = safety_limits_.at(motor_id);
    if (sample.motion.status_code >= 0x8) {
      throw std::runtime_error(
          "J" + std::to_string(motor_id) + " reported motion fault " +
          std::to_string(sample.motion.status_code));
    }
    if (sample.motion.mos_temperature_c >
        safety.driver_temperature_limit_c) {
      std::ostringstream message;
      message << "J" << static_cast<int>(motor_id)
              << " driver temperature limit exceeded: "
              << sample.motion.mos_temperature_c << " C > "
              << safety.driver_temperature_limit_c << " C";
      throw std::runtime_error(message.str());
    }
    if (sample.motion.motor_temperature_c >
        safety.motor_temperature_limit_c) {
      std::ostringstream message;
      message << "J" << static_cast<int>(motor_id)
              << " motor temperature limit exceeded: "
              << sample.motion.motor_temperature_c << " C > "
              << safety.motor_temperature_limit_c << " C";
      throw std::runtime_error(message.str());
    }
    // A large encoder displacement must still fail closed on its first
    // sample. Near the threshold, require persistence because one encoder
    // quantum over a 4-5 ms interval can look like approximately 0.157 rad/s.
    const bool severe_derived_overspeed =
        std::abs(sample.derived_velocity_rad_s) >=
        safety.hard_speed_rad_s * 2.0;
    const bool confirmed_derived_overspeed =
        sample.derived_overspeed_samples >=
        config_.speed_confirmation_samples;
    const bool confirmed_reported_overspeed =
        sample.reported_overspeed_samples >=
        config_.speed_confirmation_samples;
    if (severe_derived_overspeed || confirmed_derived_overspeed ||
        confirmed_reported_overspeed) {
      std::ostringstream message;
      message << "J" << static_cast<int>(motor_id)
              << " hard-speed limit exceeded: q=" << sample.motion.position
              << " rad, reported=" << sample.motion.velocity
              << " rad/s, derived=" << sample.derived_velocity_rad_s
              << " rad/s, limit=" << safety.hard_speed_rad_s
              << " rad/s, reported_count="
              << sample.reported_overspeed_samples << "/"
              << config_.speed_confirmation_samples
              << ", derived_count="
              << sample.derived_overspeed_samples << "/"
              << config_.speed_confirmation_samples
              << ", runtime_dt_ms=" << sample.received_interval_s * 1000
              << ", sdk_dt_ms=" << sample.source_interval_s * 1000;
      throw std::runtime_error(message.str());
    }
    if (grace_finished) {
      if (sample.motion.status_code != 1) {
        throw std::runtime_error(
            "J" + std::to_string(motor_id) +
            " left enabled motion state");
      }
      if (now - sample.received_at > config_.feedback_timeout) {
        throw std::runtime_error(
            "J" + std::to_string(motor_id) +
            " motion feedback became stale");
      }
    }
  }
}

void RuntimeCore::updateGravityControlLocked(Clock::time_point now) {
  if (!gravity_control_enabled_ || !gravity_controller_ ||
      gravity_motor_ids_.empty()) {
    return;
  }
  std::vector<double> positions;
  std::vector<double> velocities;
  std::vector<double> torques;
  positions.reserve(gravity_motor_ids_.size());
  velocities.reserve(gravity_motor_ids_.size());
  torques.reserve(gravity_motor_ids_.size());
  for (const auto motor_id : gravity_motor_ids_) {
    const auto found = feedback_.find(motor_id);
    if (found == feedback_.end()) {
      return;
    }
    const bool active =
        std::find(active_motors_.begin(), active_motors_.end(), motor_id) !=
        active_motors_.end();
    if ((active && found->second.motion.status_code != 1) ||
        (!active && found->second.motion.status_code != 0)) {
      return;
    }
    positions.push_back(found->second.motion.position);
    const auto& feedback = found->second;
    velocities.push_back(active
        ? (std::abs(feedback.derived_velocity_rad_s) >
                   std::abs(feedback.motion.velocity)
               ? feedback.derived_velocity_rad_s
               : feedback.motion.velocity)
        : 0.0);
    torques.push_back(feedback.motion.torque);
  }
  const auto dt = std::max(
      0.0, std::chrono::duration<double>(now - last_gravity_update_).count());
  const auto elapsed = std::max(
      0.0, std::chrono::duration<double>(now - gravity_started_).count());
  const auto output = gravity_controller_->update(
      positions, velocities, torques, dt, elapsed);
  last_gravity_output_ = output;
  last_gravity_update_ = now;
  for (std::size_t index = 0; index < gravity_motor_ids_.size(); ++index) {
    const auto motor_id = gravity_motor_ids_[index];
    wit::core::JointCommand command;
    command.motor_id = motor_id;
    command.mode = wit::core::ControlMode::mit;
    command.position = output.target_position[index];
    command.velocity = output.target_velocity[index];
    command.kp = output.kp[index];
    command.kd = output.kd[index];
    command.torque_ff = output.torque_ff[index];
    validateCommandLocked(command, motion_limits_.at(motor_id));
    latched_commands_[motor_id] =
        LatchedCommand{command, motion_limits_.at(motor_id)};
  }
}

std::map<std::uint8_t, RuntimeFeedback>
RuntimeCore::probeDisabledFeedbackLocked(
    const std::vector<std::uint8_t>& motor_ids,
    std::chrono::milliseconds timeout) {
  if (timeout.count() <= 0) {
    throw std::invalid_argument("feedback probe timeout must be positive");
  }
  feedback_.clear();
  for (std::size_t count = 0;
       count < config_.max_receive_frames_per_cycle; ++count) {
    if (!hardware_->receiveFeedback(
            std::chrono::milliseconds(0)).has_value()) {
      break;
    }
  }
  for (const auto motor_id : motor_ids) {
    const auto limits = motion_limits_.find(motor_id);
    const auto safety = safety_limits_.find(motor_id);
    if (limits == motion_limits_.end() || safety == safety_limits_.end()) {
      throw std::logic_error("every probed motor requires runtime limits");
    }
    wit::core::JointCommand neutral;
    neutral.motor_id = motor_id;
    neutral.mode = wit::core::ControlMode::mit;
    hardware_->sendMit(
        motor_id, toHardwareCommandLocked(neutral), limits->second);
  }
  hardware_->flushCommands();
  const auto deadline = Clock::now() + timeout;
  while (Clock::now() < deadline) {
    const auto feedback =
        hardware_->receiveFeedback(std::chrono::milliseconds(1));
    if (feedback.has_value()) {
      consumeFeedbackLocked(*feedback, Clock::now());
    }
    bool complete = true;
    for (const auto motor_id : motor_ids) {
      complete = complete && feedback_.find(motor_id) != feedback_.end();
    }
    if (complete) {
      break;
    }
  }
  std::map<std::uint8_t, RuntimeFeedback> result;
  for (const auto motor_id : motor_ids) {
    const auto found = feedback_.find(motor_id);
    if (found == feedback_.end()) {
      throw std::runtime_error("disabled-state motion feedback probe timed out");
    }
    const auto& sample = found->second;
    const auto& safety = safety_limits_.at(motor_id);
    if (sample.motion.status_code != 0) {
      std::ostringstream message;
      message << "J" << static_cast<int>(motor_id)
              << " must be disabled during preparation; status="
              << static_cast<int>(sample.motion.status_code);
      throw std::runtime_error(message.str());
    }
    if (sample.safety_speed_rad_s > 0.20) {
      throw std::runtime_error("motor is moving during preparation");
    }
    if (sample.motion.mos_temperature_c >
            safety.driver_temperature_limit_c ||
        sample.motion.motor_temperature_c >
            safety.motor_temperature_limit_c) {
      throw std::runtime_error("motor is too hot during preparation");
    }
    result.emplace(motor_id, sample);
  }
  return result;
}

void RuntimeCore::disableActiveLocked() noexcept {
  if (hardware_) {
    for (auto it = active_motors_.rbegin(); it != active_motors_.rend(); ++it) {
      try {
        hardware_->disable(*it);
      } catch (...) {
      }
    }
    try {
      hardware_->flushCommands();
    } catch (...) {
    }
  }
  active_motors_.clear();
  command_loss_policy_ = CommandLossPolicy::disable;
  reported_overspeed_counts_.clear();
  derived_overspeed_counts_.clear();
}

void RuntimeCore::enterFaultLocked(const std::string& message) noexcept {
  disableActiveLocked();
  latched_commands_.clear();
  feedback_.clear();
  fault_ = message;
  state_ = RuntimeState::fault;
}

void RuntimeCore::shutdown() noexcept {
  control_loop_.stop();
  std::lock_guard<std::mutex> lock(mutex_);
  disableActiveLocked();
  latched_commands_.clear();
  feedback_.clear();
  if (hardware_ && hardware_->isOpen()) {
    hardware_->close();
  }
  state_ = RuntimeState::stopped;
}

RuntimeState RuntimeCore::state() const noexcept {
  std::lock_guard<std::mutex> lock(mutex_);
  return state_;
}

std::string RuntimeCore::fault() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return fault_;
}

bool RuntimeCore::hardwareEnabled() const noexcept {
  return config_.hardware_enabled;
}

wit::core::MotorBackendCapabilities RuntimeCore::backendCapabilities() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!hardware_)
  {
    return {};
  }
  return hardware_->capabilities();
}

std::optional<wit::core::HardwareVersionInfo>
RuntimeCore::hardwareVersionInfo() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return hardware_ ? hardware_->hardwareVersionInfo() : std::nullopt;
}

PeriodicLoopMetrics RuntimeCore::loopMetrics() const {
  return control_loop_.metrics();
}

bool RuntimeCore::loopRunning() const noexcept {
  return control_loop_.running();
}

std::vector<std::uint8_t> RuntimeCore::activeMotorIds() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return active_motors_;
}

std::map<std::uint8_t, RuntimeFeedback> RuntimeCore::feedbackSnapshot() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return feedback_;
}

std::optional<wit::control::GravityClosedLoopOutput>
RuntimeCore::gravityControlSnapshot() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return last_gravity_output_;
}

const char* toString(RuntimeState state) noexcept {
  switch (state) {
    case RuntimeState::stopped: return "stopped";
    case RuntimeState::ready: return "ready";
    case RuntimeState::active: return "active";
    case RuntimeState::transitioning: return "transitioning";
    case RuntimeState::protective_hold: return "protective_hold";
    case RuntimeState::fault: return "fault";
  }
  return "unknown";
}

}  // namespace wit::runtime

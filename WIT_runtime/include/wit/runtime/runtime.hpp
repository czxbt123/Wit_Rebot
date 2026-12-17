#pragma once

#include "wit/core/backend/motor_backend.hpp"
#include "wit/control/gravity/gravity_closed_loop.hpp"
#include "wit/runtime/periodic_loop.hpp"

#include <chrono>
#include <array>
#include <cstdint>
#include <map>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

namespace wit::runtime {

enum class RuntimeState { stopped, ready, active, transitioning, protective_hold, fault };
enum class CommandLossPolicy { disable, hold_position };

struct RuntimeConfig {
  bool hardware_enabled{false};
  std::chrono::milliseconds watchdog_timeout{150};
  double control_rate_hz{200.0};
  std::chrono::milliseconds feedback_timeout{50};
  std::chrono::milliseconds feedback_startup_grace{100};
  std::size_t max_receive_frames_per_cycle{64};
  // A near-threshold speed must exceed the hard limit this many consecutive
  // samples before it is trusted as an overspeed. A position-derived speed at
  // least 2x the limit still faults immediately. This rejects one encoder
  // quantisation step being divided by a 4-5 ms sample interval at 200 Hz.
  std::size_t speed_confirmation_samples{3};
  // Opt in only in long-lived status/serve sessions. Startup probes keep
  // exclusive control of the feedback queue during preparation.
  std::chrono::milliseconds idle_feedback_interval{0};
};

struct JointSafetyLimit {
  double position_min{};
  double position_max{};
  double hard_speed_rad_s{3.0};
  double driver_temperature_limit_c{70.0};
  double motor_temperature_limit_c{60.0};
  double position_tolerance_rad{0.02};
  // Product speed ceiling for RPC commands. This is separate from
  // hard_speed_rad_s, which is an emergency feedback fault threshold.
  double command_velocity_max_rad_s{
      std::numeric_limits<double>::infinity()};
};

// Coordinate transform between the motor encoder and the robot model:
//   q_model = direction * (q_motor - zero_offset_rad)
// Commands use the exact inverse transform at the hardware boundary.
struct JointCalibration {
  int direction{1};
  double zero_offset_rad{};
};

// Host-side position correction for the motor's internal POS_VEL loop.
// The correction fades smoothly to zero near model joint zero.
struct PositionVelocityCompensation {
  double position_bias_rad{};
  double fade_start_abs_position_rad{};
  double fade_full_abs_position_rad{};
};

struct RuntimeFeedback {
  wit::core::MotionFeedback motion;
  double derived_velocity_rad_s{};
  double safety_speed_rad_s{};
  std::chrono::steady_clock::time_point received_at;
  double received_interval_s{};
  double source_interval_s{};
  std::size_t reported_overspeed_samples{};
  std::size_t derived_overspeed_samples{};
  // 电机回读原始角度，供设零复核。motion.position 使用标定后的关节坐标。
  double motor_position_rad{};
};

class RuntimeCore final {
 public:
  using Clock = std::chrono::steady_clock;

  explicit RuntimeCore(
      RuntimeConfig config,
      std::unique_ptr<wit::core::IMotorBackend> hardware = nullptr);
  ~RuntimeCore();

  RuntimeCore(const RuntimeCore&) = delete;
  RuntimeCore& operator=(const RuntimeCore&) = delete;

  void start();
  void configureJoint(
      std::uint8_t motor_id,
      std::uint16_t feedback_id,
      const wit::core::MotionLimits& motion_limits,
      const JointSafetyLimit& safety_limits,
      const JointCalibration& calibration = {});
  void configurePositionVelocityCompensation(
      std::uint8_t motor_id,
      const PositionVelocityCompensation& compensation);
  void attachGravityController(
      std::unique_ptr<wit::control::GravityClosedLoopController> controller,
      const std::vector<std::uint8_t>& motor_ids);
  std::map<std::uint8_t, RuntimeFeedback> probeDisabledFeedback(
      const std::vector<std::uint8_t>& motor_ids,
      std::chrono::milliseconds timeout = std::chrono::milliseconds(250));
  std::map<std::uint8_t, RuntimeFeedback> prepareGravityControl(
      std::chrono::milliseconds timeout = std::chrono::milliseconds(250),
      const std::vector<std::uint8_t>& auxiliary_motor_ids = {});
  void activate(const std::vector<std::uint8_t>& motor_ids,
                CommandLossPolicy command_loss_policy = CommandLossPolicy::disable);
  void beginControlledTransition();
  void completeControlledTransition();
  bool tryProtectiveHold();
  void deactivate(const std::vector<std::uint8_t>& motor_ids);
  void deactivateAll();
  // Atomically leave the persistent gravity-control session.  Unlike the
  // generic deactivation path, this also destroys the gravity controller and
  // its MIT command state while retaining the latest read-only feedback.
  void stopGravityControl();
  void heartbeat(Clock::time_point now = Clock::now());
  void sendMit(std::uint8_t motor_id,
               const wit::core::JointCommand& command,
               const wit::core::MotionLimits& limits);
  // Validate and latch a complete MIT group under one Runtime lock. No
  // control cycle can observe a mixture of the previous and next frame.
  void sendMitGroup(
      const std::vector<wit::core::JointCommand>& commands,
      const std::vector<wit::core::MotionLimits>& limits);
  void sendPositionVelocity(std::uint8_t motor_id,
                            double position,
                            double velocity_limit);
  void sendPositionVelocity(std::uint8_t motor_id, double position,
                            double velocity_limit, std::optional<double> torque_limit_nm);
  // J1..J6 must all be active. Latch one complete Web/ROS POS_VEL sample
  // under the same lock as the control loop, with J7 unchanged. The RPC
  // owner supplies a separate heartbeat, never the interpolation worker.
  void sendArmPositionVelocity(
      const std::vector<double>& positions,
      const std::vector<double>& velocity_limits,
      bool measured_hold = false);
  void sendVelocity(std::uint8_t motor_id, double velocity);
  void clearMotorError(std::uint8_t motor_id);
  void setMotorZero(std::uint8_t motor_id);
  void setAllMotorZeros(const std::vector<std::uint8_t>& motor_ids);
  void storeMotorParameters(std::uint8_t motor_id);
  void recoverFromFault();
  void tick(Clock::time_point now = Clock::now());
  void shutdown() noexcept;

  RuntimeState state() const noexcept;
  std::string fault() const;
  bool hardwareEnabled() const noexcept;
  wit::core::MotorBackendCapabilities backendCapabilities() const;
  std::optional<wit::core::HardwareVersionInfo> hardwareVersionInfo() const;
  PeriodicLoopMetrics loopMetrics() const;
  bool loopRunning() const noexcept;
  std::vector<std::uint8_t> activeMotorIds() const;
  std::map<std::uint8_t, RuntimeFeedback> feedbackSnapshot() const;
  std::optional<wit::control::GravityClosedLoopOutput>
      gravityControlSnapshot() const;

 private:
  struct LatchedCommand {
    wit::core::JointCommand command;
    wit::core::MotionLimits limits;
  };

  void runControlCycle(Clock::time_point now) noexcept;
  void drainFeedbackLocked(Clock::time_point now);
  void consumeFeedbackLocked(
      const wit::core::MotionFeedback& feedback, Clock::time_point now);
  void validateFeedbackLocked(Clock::time_point now);
  void updateGravityControlLocked(Clock::time_point now);
  LatchedCommand preparePositionVelocityLocked(
      std::uint8_t motor_id, double position, double velocity_limit,
      std::optional<double> torque_limit_nm, bool measured_hold) const;
  void validateCommandLocked(
      const wit::core::JointCommand& command,
      const wit::core::MotionLimits& limits) const;
  wit::core::JointCommand toHardwareCommandLocked(
      const wit::core::JointCommand& command) const;
  void dispatchLatchedLocked(std::uint8_t motor_id);
  std::map<std::uint8_t, RuntimeFeedback> probeDisabledFeedbackLocked(
      const std::vector<std::uint8_t>& motor_ids,
      std::chrono::milliseconds timeout);
  double unwrapPositionLocked(std::uint8_t motor_id, double raw_position) const;
  void tickLocked(Clock::time_point now) noexcept;
  bool tryHoldPositionLocked(Clock::time_point now) noexcept;
  void disableActiveLocked() noexcept;
  void enterFaultLocked(const std::string& message) noexcept;

  RuntimeConfig config_;
  std::unique_ptr<wit::core::IMotorBackend> hardware_;
  PeriodicLoop control_loop_;
  mutable std::mutex mutex_;
  RuntimeState state_{RuntimeState::stopped};
  CommandLossPolicy command_loss_policy_{CommandLossPolicy::disable};
  std::vector<std::uint8_t> active_motors_;
  std::map<std::uint8_t, LatchedCommand> latched_commands_;
  std::map<std::uint8_t, wit::core::MotionLimits> motion_limits_;
  std::map<std::uint8_t, JointSafetyLimit> safety_limits_;
  std::map<std::uint8_t, JointCalibration> calibrations_;
  std::map<std::uint8_t, PositionVelocityCompensation>
      position_velocity_compensations_;
  std::map<std::uint8_t, RuntimeFeedback> feedback_;
  std::map<std::uint8_t, std::size_t> reported_overspeed_counts_;
  std::map<std::uint8_t, std::size_t> derived_overspeed_counts_;
  std::unique_ptr<wit::control::GravityClosedLoopController>
      gravity_controller_;
  std::optional<wit::control::GravityClosedLoopOutput>
      last_gravity_output_;
  std::vector<std::uint8_t> gravity_motor_ids_;
  bool gravity_control_enabled_{true};
  Clock::time_point last_heartbeat_{};
  Clock::time_point active_since_{};
  Clock::time_point next_idle_feedback_request_{};
  Clock::time_point gravity_started_{};
  Clock::time_point last_gravity_update_{};
  std::string fault_;
};

const char* toString(RuntimeState state) noexcept;

}  // namespace wit::runtime

#pragma once

#include "wit/control/gravity/gravity_feedforward.hpp"
#include "wit/control/impedance/joint_impedance.hpp"
#include "wit/control/interfaces/dynamics_model.hpp"
#include "wit/control/interfaces/gravity_model.hpp"
#include "wit/control/interfaces/kinematics_model.hpp"

#include <cstddef>
#include <memory>
#include <vector>

namespace wit::control {

struct GravityClosedLoopConfig {
  std::vector<double> kp;
  std::vector<double> kd;
  std::vector<double> target_scales;
  std::vector<double> torque_limits;
  // End-effector velocity lock follows the measured joints while the arm is
  // moving and captures the new pose after it has remained quiet. This is not
  // a fixed-reference spring: pushing the arm far enough releases the lock.
  bool velocity_lock_enabled{false};
  JointPdExecution pd_execution{JointPdExecution::drive_side};
  std::vector<double> velocity_lock_ki;
  std::vector<double> velocity_lock_integral_limits_nm;
  // When BRAKING has stopped the arm, preload the LOCKED integrator with the
  // opposite of the slowly learned static torque residual.  This makes the
  // transition bumpless under a fixed tool/load instead of waiting for
  // position error to rebuild the missing holding torque from zero.
  std::vector<double> velocity_lock_bias_preload_scales;
  // FOLLOW loses external contact into a damping-only BRAKING stage.  The
  // position reference keeps following feedback until the arm is nearly
  // still, so the later LOCKED stage cannot pull it back to a pre-stop pose.
  std::vector<double> velocity_lock_braking_kd;
  // End-effector velocity can look quiet while multiple joints are still
  // moving in cancelling directions.  Require every joint to be below its
  // own speed threshold before BRAKING is allowed to capture LOCKED.
  std::vector<double> velocity_lock_joint_relock_speed_limits_rad_s;
  double velocity_lock_braking_settle_duration_s{0.08};
  double velocity_lock_braking_max_duration_s{0.40};
  double velocity_lock_linear_release_m_s{0.04};
  double velocity_lock_angular_release_rad_s{0.08};
  double velocity_lock_linear_relock_m_s{0.02};
  double velocity_lock_angular_relock_rad_s{0.04};
  double velocity_lock_settle_duration_s{0.15};
  double velocity_lock_filter_time_constant_s{0.03};
  // Ignore release detection while gravity feedforward and feedback settle.
  // FOLLOW also has a bounded duration: this gives the controller a short
  // locked interval in which PD can catch an arm that keeps drifting because
  // of a small unmodelled payload instead of following that drift forever.
  double velocity_lock_startup_duration_s{0.60};
  double velocity_lock_max_follow_duration_s{0.80};
  double velocity_lock_minimum_hold_duration_s{0.15};
  // Contact-aware release/relock. Motor torque is combined with full rigid
  // body inverse dynamics; the filtered residual estimates external joint
  // torque. Per-axis thresholds account for the different motor sizes.
  bool external_contact_detection_enabled{false};
  std::vector<double> external_contact_thresholds_nm;
  std::vector<double> external_contact_bias_limits_nm;
  double external_contact_release_ratio{0.60};
  double external_contact_on_duration_s{0.04};
  double external_contact_off_duration_s{0.08};
  double external_contact_residual_filter_time_constant_s{0.05};
  double external_contact_acceleration_filter_time_constant_s{0.04};
  double external_contact_bias_adaptation_time_constant_s{2.0};
  // Some drives, including Panthera-HT, must receive the complete gravity
  // term in the first command. Other products deliberately ramp it in.
  bool preload_target_scales{false};
  std::size_t j4_index{3};
  double target_j4_bias_nm{-0.02};
  double scale_ramp_per_s{0.50};
  double bias_ramp_nm_per_s{0.05};
  double bias_zero_crossing_blend_nm{2.0};
  bool j4_auto_lock{true};
  double lock_transition_delay_s{0.50};
  double lock_kp{8.0};
  double lock_kd{1.5};
  double lock_quiet_speed_rad_s{0.03};
  double lock_quiet_duration_s{0.30};
  double unlock_speed_rad_s{0.20};
  double unlock_position_error_rad{0.03};
  std::size_t unlock_confirm_samples{3};
  double lock_blend_rate_per_s{4.0};
  double lock_integral_ki{4.0};
  double lock_integral_limit_nm{0.4};
  double lock_integral_decay_nm_per_s{1.5};
};

struct GravityClosedLoopOutput {
  std::vector<double> target_position;
  std::vector<double> target_velocity;
  std::vector<double> kp;
  std::vector<double> kd;
  std::vector<double> torque_ff;
  std::vector<double> model_gravity;
  std::vector<double> applied_scales;
  double applied_j4_bias_nm{};
  double effective_j4_bias_nm{};
  bool j4_hold_active{};
  double j4_hold_target_rad{};
  double j4_hold_blend{};
  double j4_hold_integral_nm{};
  bool velocity_lock_enabled{};
  bool velocity_lock_following{};
  bool velocity_lock_braking{};
  bool velocity_lock_startup{};
  double end_linear_speed_m_s{};
  double end_angular_speed_rad_s{};
  bool external_contact_detection_enabled{};
  bool external_contact_active{};
  double external_contact_score{};
  std::vector<double> external_torque_residual_nm;
  std::vector<double> external_torque_bias_nm;
  std::vector<double> velocity_lock_integral_nm;
};

class GravityClosedLoopController final {
 public:
  GravityClosedLoopController(
      GravityClosedLoopConfig config,
      std::unique_ptr<IGravityModel> gravity_model,
      std::unique_ptr<IKinematicsModel> kinematics_model = nullptr,
      std::unique_ptr<IDynamicsModel> dynamics_model = nullptr);

  std::size_t size() const noexcept;
  const GravityClosedLoopConfig& config() const noexcept;
  void reset(const std::vector<double>& position);
  GravityClosedLoopOutput update(
      const std::vector<double>& position,
      const std::vector<double>& velocity,
      double dt_s,
      double elapsed_s);
  GravityClosedLoopOutput update(
      const std::vector<double>& position,
      const std::vector<double>& velocity,
      const std::vector<double>& measured_torque_nm,
      double dt_s,
      double elapsed_s);

 private:
  static double approach(double value, double target, double max_change);
  double directionSafeJ4Bias(double requested, double model_torque) const;

  GravityClosedLoopConfig config_;
  std::unique_ptr<IGravityModel> gravity_model_;
  std::unique_ptr<IKinematicsModel> kinematics_model_;
  std::unique_ptr<IDynamicsModel> dynamics_model_;
  GravityFeedforwardController feedforward_;
  std::unique_ptr<JointImpedanceController> impedance_controller_;
  std::unique_ptr<JointImpedanceController> braking_impedance_controller_;
  std::vector<double> applied_scales_;
  std::vector<double> velocity_lock_target_;
  std::vector<double> velocity_lock_integral_nm_;
  std::vector<double> filtered_velocity_;
  std::vector<double> previous_filtered_velocity_;
  std::vector<double> filtered_acceleration_;
  std::vector<double> external_torque_residual_nm_;
  std::vector<double> external_torque_bias_nm_;
  std::vector<double> previous_position_;
  bool velocity_lock_following_{false};
  bool velocity_lock_braking_{false};
  bool velocity_lock_startup_{false};
  double velocity_lock_quiet_duration_s_{};
  double velocity_lock_state_duration_s_{};
  bool external_contact_active_{false};
  bool external_contact_valid_{false};
  double external_contact_on_duration_s_{};
  double external_contact_off_duration_s_{};
  double external_contact_score_{};
  double applied_j4_bias_nm_{};
  bool initialized_{false};
  bool j4_hold_active_{false};
  double j4_hold_target_rad_{};
  double j4_hold_blend_{};
  double j4_hold_integral_nm_{};
  double j4_quiet_duration_s_{};
  std::size_t j4_unlock_samples_{};
};

}  // namespace wit::control

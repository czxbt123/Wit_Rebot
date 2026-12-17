#pragma once

#include "wit/control/gravity/gravity_closed_loop.hpp"
#include "wit/control/impedance/joint_impedance.hpp"
#include "wit/core/types.hpp"
#include "wit/runtime/runtime.hpp"

#include <cstdint>
#include <cstddef>
#include <string>
#include <vector>

namespace wit::runtime {

struct WitJointProfile {
  std::uint8_t motor_id{};
  std::uint16_t feedback_id{};
  std::string joint_name;
  std::string motor_model;
  int direction{1};
  double zero_offset_rad{};
  wit::core::MotionLimits wire_limits;
  JointSafetyLimit safety_limits;
};

struct WitDeploymentProfile {
  std::string transport_type;
  std::string vendor_config;
  std::string device;
  int baud{};
  double control_rate_hz{};
  double commissioning_rate_hz{};
  int feedback_timeout_ms{50};
  std::string log_root;
  std::string robot_model;
};

struct MitTrajectoryProfile {
  // Select whether joint PD is evaluated by the drive or by the host.  The
  // desired state and Pinocchio feed-forward remain common to both products.
  wit::control::JointPdExecution pd_execution{
      wit::control::JointPdExecution::drive_side};
  std::vector<double> kp;
  std::vector<double> kd;
  std::vector<double> tau_scale;
  std::vector<double> negative_direction_bias_nm;
  std::vector<double> positive_direction_bias_nm;
  double direction_velocity_deadband_rad_s{};
  double bias_ramp_nm_per_s{};
  std::vector<double> hold_integral_ki_nm_per_rad_s;
  std::vector<double> hold_integral_limit_nm;
  double hold_integral_error_deadband_rad{};
  double hold_integral_velocity_threshold_rad_s{};
  double hold_integral_decay_nm_per_s{};
  std::vector<double> positive_breakaway_peak_nm;
  double positive_breakaway_error_threshold_rad{};
  double positive_breakaway_velocity_threshold_rad_s{};
  double positive_breakaway_ramp_s{};
  double positive_breakaway_max_duration_s{};
};

struct PosVelCompensationProfile {
  std::vector<double> position_bias_rad;
  std::vector<double> fade_start_abs_position_rad;
  std::vector<double> fade_full_abs_position_rad;
  std::vector<double> gravity_compliance_rad_per_nm;
  std::vector<double> gravity_maximum_offset_rad;
  // Shared streaming outer loop. Commissioning and ROS2 both consume these
  // generated values so there is only one tuned POS_VEL parameter source.
  bool continuous_tracking_enabled{false};
  std::vector<std::uint8_t> continuous_tracking_motor_ids;
  double continuous_tracking_rate_hz{200.0};
  double continuous_tracking_gain{0.01};
  double continuous_tracking_maximum_step_rad{0.0001};
  double continuous_tracking_streamed_maximum_step_rad{0.0001};
  double continuous_tracking_maximum_total_rad{0.1};
  std::vector<double> continuous_tracking_deadbands_rad;
  double continuous_tracking_delay_s{0.0};
  double continuous_tracking_start_fraction{0.0};
  double continuous_tracking_velocity_gate_rad_s{0.05};
  std::vector<double> streamed_positive_lead_s;
  std::vector<double> streamed_negative_lead_s;
  std::vector<double> streamed_velocity_maximum_offset_rad;
  double streamed_velocity_filter_time_constant_s{0.035};
  // Slow the virtual trajectory clock when measured POS_VEL feedback falls
  // behind the planned joint path.  This keeps the endpoint correction inside
  // the moving phase instead of leaving a visible catch-up after it stops.
  bool adaptive_trajectory_timing_enabled{false};
  double adaptive_trajectory_full_speed_error_rad{0.006};
  double adaptive_trajectory_minimum_speed_error_rad{0.020};
  double adaptive_trajectory_minimum_scale{0.30};
  double adaptive_trajectory_scale_slew_per_s{1.5};
  double adaptive_trajectory_start_fraction{0.65};
  double adaptive_trajectory_maximum_window_rad{0.20};
  bool quantized_endpoint_enabled{false};
  std::vector<double> feedback_quantum_rad;
  int quantized_search_radius_counts{1};
  double quantized_maximum_orientation_error_rad{0.01};
  double quantized_minimum_vertical_error_m{-0.00005};
  // Contact-safe endpoint landing.  The runtime predicts the measured TCP
  // world-Z motion and freezes the slow outer-loop correction before it can
  // cross the requested target plane.
  bool endpoint_vertical_guard_enabled{false};
  double endpoint_vertical_guard_clearance_m{0.0};
  double endpoint_vertical_guard_prediction_horizon_s{0.08};
  double endpoint_vertical_guard_landing_velocity_rad_s{0.05};
  double endpoint_vertical_guard_landing_acceleration_rad_s2{0.10};
  double endpoint_vertical_guard_landing_jerk_rad_s3{0.50};
  double endpoint_vertical_guard_landing_minimum_duration_s{0.80};
};

const std::vector<WitJointProfile>& witAllJointProfiles();
std::vector<WitJointProfile> witArmJointProfiles();
std::vector<std::uint8_t> witArmMotorIds();
std::vector<std::uint8_t> witArmEnableOrder();
double witGripperClosedPositionRad();
double witGripperOpenPositionRad();
wit::control::GravityClosedLoopConfig witGravityControllerConfig();
const MitTrajectoryProfile& witMitTrajectoryProfile();
const PosVelCompensationProfile& witPosVelCompensationProfile();
WitDeploymentProfile witDeploymentProfile();

}  // namespace wit::runtime

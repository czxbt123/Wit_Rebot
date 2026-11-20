#pragma once

#include "wit/control/gravity/gravity_closed_loop.hpp"
#include "wit/core/types.hpp"
#include "wit/runtime/runtime.hpp"

#include <cstdint>
#include <cstddef>
#include <string>
#include <vector>

namespace wit::runtime {

struct WitJointProfile {
  std::uint8_t motor_id{};
  std::string joint_name;
  std::string motor_model;
  int direction{1};
  double zero_offset_rad{};
  wit::core::MotionLimits wire_limits;
  JointSafetyLimit safety_limits;
};

struct WitDeploymentProfile {
  std::string transport_type;
  std::string device;
  int baud{};
  double control_rate_hz{};
  double commissioning_rate_hz{};
  std::string log_root;
};

struct MitTrajectoryProfile {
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
};

const std::vector<WitJointProfile>& witAllJointProfiles();
std::vector<WitJointProfile> witArmJointProfiles();
std::vector<std::uint8_t> witArmMotorIds();
std::vector<std::uint8_t> witArmEnableOrder();
wit::control::GravityClosedLoopConfig witGravityControllerConfig();
const MitTrajectoryProfile& witMitTrajectoryProfile();
const PosVelCompensationProfile& witPosVelCompensationProfile();
WitDeploymentProfile witDeploymentProfile();

}  // namespace wit::runtime

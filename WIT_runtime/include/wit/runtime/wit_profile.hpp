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

const std::vector<WitJointProfile>& witAllJointProfiles();
std::vector<WitJointProfile> witArmJointProfiles();
std::vector<std::uint8_t> witArmMotorIds();
std::vector<std::uint8_t> witArmEnableOrder();
wit::control::GravityClosedLoopConfig witGravityControllerConfig();
WitDeploymentProfile witDeploymentProfile();

}  // namespace wit::runtime

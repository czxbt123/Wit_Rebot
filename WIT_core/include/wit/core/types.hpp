#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace wit::core {

struct CanFrame {
  std::uint32_t arbitration_id{};
  std::vector<std::uint8_t> data;
  bool extended{false};
};

struct MotionLimits {
  double position_max{12.5};
  double velocity_max{30.0};
  double torque_max{10.0};
};

enum class ControlMode {
  mit,
  position_velocity,
  velocity,
  disabled,
};

struct JointCommand {
  std::uint8_t motor_id{};
  ControlMode mode{ControlMode::disabled};
  double position{};
  double velocity{};
  double kp{};
  double kd{};
  double torque_ff{};
  std::optional<double> posvel_torque_limit_nm;
};

struct MotionFeedback {
  std::uint8_t motor_id{};
  std::uint8_t status_code{};
  double position{};
  double velocity{};
  double torque{};
  double mos_temperature_c{};
  double motor_temperature_c{};
  // Backend sample timestamp in seconds, or zero when unavailable.
  double sample_time_s{};
};

}  // namespace wit::core

#pragma once

#include "wit/control/interfaces/kinematics_model.hpp"

#include <cstddef>
#include <vector>

namespace wit::control {

// 笛卡尔到点外环参数。该控制器只生成有界关节命令偏置，不直接访问硬件。
struct CartesianEndpointTrimConfig
{
  double gain{0.25};
  double maximum_step_rad{0.002};
  double maximum_total_rad{0.02};
  double correction_deadband_rad{0.0001};
};

struct CartesianEndpointTrimResult
{
  bool ik_success{false};
  bool updated{false};
  std::size_t ik_iterations{};
  double maximum_correction_rad{};
  double maximum_applied_step_rad{};
};

// 根据实际关节位置与目标末端位姿，累积一个有界的关节命令偏置。
// 调用频率和启动延迟由runtime负责，便于ROS2或其它运行时复用该算法。
class CartesianEndpointTrim
{
 public:
  explicit CartesianEndpointTrim(CartesianEndpointTrimConfig config);

  void reset(std::size_t axes);

  const std::vector<double>& trim() const noexcept;

  CartesianEndpointTrimResult update(
      IKinematicsModel& model,
      const std::vector<double>& nominal_target,
      const std::vector<double>& actual_position,
      const CartesianPose& target_pose,
      const std::vector<double>& lower_position_limits,
      const std::vector<double>& upper_position_limits);

 private:
  CartesianEndpointTrimConfig config_;
  std::vector<double> trim_;
};

}  // namespace wit::control

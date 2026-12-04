#pragma once

#include "wit/control/interfaces/kinematics_model.hpp"

#include <cstddef>
#include <vector>

namespace wit::control {

// 笛卡尔跟踪外环参数。该控制器只生成有界关节命令偏置，不直接访问硬件。
struct CartesianEndpointTrimConfig
{
  double gain{0.25};
  double maximum_step_rad{0.002};
  double maximum_total_rad{0.02};
  double correction_deadband_rad{0.0001};
  // Empty means all axes. Runtime uses this mask to constrain compensation
  // to the joints whose repeatable POS_VEL error has been measured.
  std::vector<bool> enabled_axes{};
  // Optional per-axis deadbands. Empty preserves the scalar setting above.
  std::vector<double> correction_deadbands_rad{};
};

struct CartesianEndpointTrimResult
{
  bool ik_success{false};
  bool updated{false};
  std::size_t ik_iterations{};
  double maximum_correction_rad{};
  double maximum_applied_step_rad{};
};

// Some drives report position on a coarse grid.  The independently nearest
// joint counts are not necessarily the count combination with the smallest
// TCP error, so the endpoint can perform one bounded local lattice search.
struct QuantizedEndpointConfig
{
  std::vector<double> feedback_quantum_rad;
  int search_radius_counts{1};
  double maximum_orientation_error_rad{0.01};
  // Reject a candidate whose world-Z TCP lies farther below the requested
  // target.  A small negative allowance accommodates numeric/model noise.
  double minimum_vertical_error_m{-0.00005};
};

struct QuantizedEndpointResult
{
  std::vector<double> position;
  bool improved{false};
  double position_error_m{};
  double orientation_error_rad{};
};

QuantizedEndpointResult optimizeQuantizedEndpoint(
    IKinematicsModel& model,
    const QuantizedEndpointConfig& config,
    const std::vector<double>& actual_position,
    const CartesianPose& target_pose,
    const std::vector<double>& lower_position_limits,
    const std::vector<double>& upper_position_limits);

// 根据实际关节位置与瞬时目标累积一个有界的关节命令偏置。
// 默认生产路径使用关节跟踪误差；仍保留局部IK接口供末端位姿控制使用。
// 调用时机由runtime负责，便于ROS2或其它运行时复用同一个控制算法。
class CartesianEndpointTrim
{
 public:
  explicit CartesianEndpointTrim(CartesianEndpointTrimConfig config);

  void reset(std::size_t axes);

  const std::vector<double>& trim() const noexcept;

  // Discard accumulated trim that the final position command cannot apply.
  // The base command includes model feed-forward and can itself reach a limit.
  void limitTrimToCommandBounds(
      const std::vector<double>& base_command,
      const std::vector<double>& lower_position_limits,
      const std::vector<double>& upper_position_limits);

  // Apply a deliberately selected small endpoint displacement (for example
  // one encoder count) while preserving the same total and joint limits.
  void applySelectedDelta(
      const std::vector<double>& nominal_target,
      const std::vector<double>& delta,
      const std::vector<double>& lower_position_limits,
      const std::vector<double>& upper_position_limits);

  // 通用关节跟踪外环：根据瞬时q_des-q_actual更新有界偏置。
  // 该路径不求IK，适合在整段POS_VEL轨迹中周期调用。
  CartesianEndpointTrimResult updateJointTracking(
      const std::vector<double>& nominal_target,
      const std::vector<double>& actual_position,
      const std::vector<double>& lower_position_limits,
      const std::vector<double>& upper_position_limits);

  // 保留笛卡尔局部IK入口，供只给末端位姿的其它运行时使用。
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

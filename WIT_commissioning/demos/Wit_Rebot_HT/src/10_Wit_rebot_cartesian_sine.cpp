#include <moveit/move_group_interface/move_group_interface.h>
#include <rclcpp/rclcpp.hpp>

#include <algorithm>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <exception>
#include <numbers>
#include <thread>
#include <vector>

namespace
{
using MoveGroup = moveit::planning_interface::MoveGroupInterface;
volatile std::sig_atomic_t stop_requested = 0;

void requestStop(int)
{
  stop_requested = 1;
}

bool moveNamed(MoveGroup & arm, const rclcpp::Logger & logger, const char * name)
{
  const auto current = arm.getCurrentState(1.0);
  if (!current) {
    RCLCPP_ERROR(logger, "缺少新鲜关节反馈，无法规划到 %s", name);
    return false;
  }
  arm.setStartState(*current);
  if (!arm.setNamedTarget(name)) {
    RCLCPP_ERROR(logger, "无法设置关节目标 %s", name);
    return false;
  }
  MoveGroup::Plan plan;
  return arm.plan(plan) == moveit::core::MoveItErrorCode::SUCCESS &&
         arm.execute(plan) == moveit::core::MoveItErrorCode::SUCCESS;
}

bool validTiming(const trajectory_msgs::msg::JointTrajectory & trajectory)
{
  const auto joint_count = trajectory.joint_names.size();
  if (joint_count == 0 || trajectory.points.size() < 2) {
    return false;
  }
  const auto valid_values = [joint_count](const auto & values) {
      return values.size() == joint_count &&
             std::all_of(values.begin(), values.end(), [](double value) {
               return std::isfinite(value);
             });
    };
  double previous_time = -1.0;
  for (const auto & point : trajectory.points) {
    const double time = rclcpp::Duration(point.time_from_start).seconds();
    if (time < 0.0 || time <= previous_time || !valid_values(point.positions) ||
      !valid_values(point.velocities) || !valid_values(point.accelerations))
    {
      return false;
    }
    previous_time = time;
  }
  const auto stopped = [](const auto & point) {
      return std::all_of(point.velocities.begin(), point.velocities.end(), [](double velocity) {
        return std::abs(velocity) < 1e-8;
      });
    };
  return stopped(trajectory.points.front()) && stopped(trajectory.points.back());
}

int run(const rclcpp::Node::SharedPtr & node)
{
  const auto logger = node->get_logger();
  const auto amplitude = node->get_parameter_or("amplitude", 0.03);
  const auto wave_length = node->get_parameter_or("wave_length", 0.08);
  const auto legs = node->get_parameter_or<std::int64_t>("cycles", 2);
  const auto samples = node->get_parameter_or<std::int64_t>("points_per_cycle", 30);
  const auto velocity = node->get_parameter_or("velocity_scaling", 0.30);
  // 短正弦段受加速度约束，实机对比后使用 50% 的关节加速度限值。
  const auto acceleration = node->get_parameter_or("acceleration_scaling", 0.50);
  const auto in_range = [](double value, double maximum) {
      return std::isfinite(value) && value > 0.0 && value <= maximum;
    };
  if (!in_range(amplitude, 0.10) || !in_range(wave_length, 0.30) ||
    !in_range(velocity, 1.0) || !in_range(acceleration, 1.0) ||
    legs < 1 || legs > 100 || samples < 5 || samples > 500)
  {
    RCLCPP_ERROR(logger, "正弦轨迹参数超出范围");
    return 1;
  }

  MoveGroup arm(node, "arm");
  arm.setMaxVelocityScalingFactor(velocity);
  arm.setMaxAccelerationScalingFactor(acceleration);
  bool success = !stop_requested && moveNamed(arm, logger, "pose1");
  if (!success && !stop_requested) {
    RCLCPP_ERROR(logger, "未能到达正弦轨迹起点 pose1");
  }

  if (success && !stop_requested) {
    // 以到位后的实际 TCP 为起点，避免起步时跳回理论 pose1。
    const auto start = arm.getCurrentPose().pose;
    constexpr double angle = std::numbers::pi / 6.0;
    const double cos_angle = std::cos(angle);
    const double sin_angle = std::sin(angle);
    std::vector<geometry_msgs::msg::Pose> waypoints;
    waypoints.reserve(samples + 1);
    for (std::int64_t i = 0; i <= samples; ++i) {
      const double u = static_cast<double>(i) / static_cast<double>(samples);
      const double distance = u * wave_length;
      const double offset = amplitude * std::sin(2.0 * std::numbers::pi * u);
      auto pose = start;
      pose.position.x += cos_angle * distance - sin_angle * offset;
      pose.position.z += sin_angle * distance + cos_angle * offset;
      waypoints.push_back(pose);
    }

    for (std::int64_t leg = 0; leg < legs && !stop_requested; ++leg) {
      const auto current = arm.getCurrentState(1.0);
      if (!current) {
        RCLCPP_ERROR(logger, "缺少新鲜关节反馈，无法规划正弦轨迹");
        success = false;
        break;
      }
      arm.setStartState(*current);
      moveit_msgs::msg::RobotTrajectory trajectory;
      // MoveIt 按会话的关节限值同时计算时间、速度和加速度。
      constexpr double eef_step = 0.005;
      constexpr double relative_jump_threshold = 5.0;
      const double fraction = arm.computeCartesianPath(
        waypoints, eef_step, relative_jump_threshold, trajectory, true);
      if (!std::isfinite(fraction) || fraction < 1.0 - 1e-6 ||
        !validTiming(trajectory.joint_trajectory))
      {
        RCLCPP_ERROR(logger, "正弦路径不完整或定时无效，完成度 %.6f", fraction);
        success = false;
        break;
      }
      if (stop_requested) {
        break;
      }

      double peak_velocity = 0.0;
      for (const auto & point : trajectory.joint_trajectory.points) {
        for (const double joint_velocity : point.velocities) {
          peak_velocity = std::max(peak_velocity, std::abs(joint_velocity));
        }
      }
      RCLCPP_INFO(logger,
        "正弦轨迹 %ld/%ld，%s，完成度 %.3f，规划时长 %.3f s，规划关节速度峰值 %.3f rad/s",
        static_cast<long>(leg + 1), static_cast<long>(legs),
        leg % 2 == 0 ? "正向" : "反向", fraction,
        rclcpp::Duration(trajectory.joint_trajectory.points.back().time_from_start).seconds(),
        peak_velocity);
      if (arm.execute(trajectory) != moveit::core::MoveItErrorCode::SUCCESS) {
        RCLCPP_ERROR(logger, "正弦轨迹执行失败");
        success = false;
        break;
      }
      // 下一段按相反的路点顺序规划，沿曲线返回。
      std::reverse(waypoints.begin(), waypoints.end());
    }
  }

  // 走完、规划失败或中断后，用新鲜反馈规划回零。
  arm.setMaxVelocityScalingFactor(std::min(velocity, 0.30));
  arm.setMaxAccelerationScalingFactor(std::min(acceleration, 0.30));
  RCLCPP_INFO(logger, "%s，开始自动回到六轴零位 home",
    success && !stop_requested ? "正弦轨迹执行完毕" : "结束正弦运动");
  if (!moveNamed(arm, logger, "home")) {
    RCLCPP_ERROR(logger, "回零失败");
    return 1;
  }
  const auto feedback = arm.getCurrentState(1.0);
  if (!feedback) {
    RCLCPP_ERROR(logger, "回零轨迹已结束，但未收到新鲜关节反馈，无法确认零位");
    return 1;
  }
  double max_error = 0.0;
  for (const auto & [joint, target] : arm.getNamedTargetValues("home")) {
    max_error = std::max(max_error, std::abs(feedback->getVariablePosition(joint) - target));
  }
  RCLCPP_INFO(logger, "已回到 home，实测最大关节残差 %.6f rad", max_error);
  return stop_requested ? 130 : (success ? 0 : 1);
}
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, requestStop);
  std::signal(SIGTERM, requestStop);
  auto node = std::make_shared<rclcpp::Node>(
    "run_cartesian_sine_trajectory",
    rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::thread spin_thread([&executor]() {executor.spin();});

  int result = 1;
  try {
    result = run(node);
  } catch (const std::exception & error) {
    RCLCPP_ERROR(node->get_logger(), "%s", error.what());
  }
  executor.cancel();
  spin_thread.join();
  rclcpp::shutdown();
  return result;
}

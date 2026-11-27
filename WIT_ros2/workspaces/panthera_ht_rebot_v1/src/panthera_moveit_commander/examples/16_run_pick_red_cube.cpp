#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <trajectory_msgs/msg/joint_trajectory_point.hpp>

#include <array>
#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <vector>

namespace
{
using FollowTrajectory = control_msgs::action::FollowJointTrajectory;
using namespace std::chrono_literals;

bool moveJoints(
  const rclcpp::Node::SharedPtr & node,
  moveit::planning_interface::MoveGroupInterface & arm,
  const std::array<double, 6> & target,
  const std::string & label)
{
  arm.setStartStateToCurrentState();
  arm.setJointValueTarget(std::vector<double>(target.begin(), target.end()));
  moveit::planning_interface::MoveGroupInterface::Plan plan;
  if (arm.plan(plan) != moveit::core::MoveItErrorCode::SUCCESS) {
    RCLCPP_ERROR(node->get_logger(), "%s planning failed", label.c_str());
    return false;
  }
  RCLCPP_INFO(node->get_logger(), "%s plan ready; executing", label.c_str());
  return arm.execute(plan) == moveit::core::MoveItErrorCode::SUCCESS;
}

bool setGripper(const rclcpp::Node::SharedPtr & node, double opening, double duration)
{
  auto client = rclcpp_action::create_client<FollowTrajectory>(
    node, "/gripper_controller/follow_joint_trajectory");
  if (!client->wait_for_action_server(10s)) {
    RCLCPP_ERROR(node->get_logger(), "gripper trajectory action is unavailable");
    return false;
  }
  FollowTrajectory::Goal goal;
  goal.trajectory.joint_names = {"L_finger_joint"};
  trajectory_msgs::msg::JointTrajectoryPoint point;
  point.positions = {opening};
  point.time_from_start = static_cast<builtin_interfaces::msg::Duration>(
    rclcpp::Duration::from_seconds(duration));
  goal.trajectory.points = {point};
  auto goal_future = client->async_send_goal(goal);
  if (goal_future.wait_for(5s) != std::future_status::ready) {
    RCLCPP_ERROR(node->get_logger(), "gripper goal was rejected");
    return false;
  }
  const auto goal_handle = goal_future.get();
  if (!goal_handle) {
    RCLCPP_ERROR(node->get_logger(), "gripper goal was rejected");
    return false;
  }
  auto result_future = client->async_get_result(goal_handle);
  if (result_future.wait_for(10s) != std::future_status::ready) {
    RCLCPP_ERROR(node->get_logger(), "gripper motion timed out");
    return false;
  }
  const auto result = result_future.get();
  return result.code == rclcpp_action::ResultCode::SUCCEEDED && result.result &&
         result.result->error_code == 0;
}
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>(
    "pick_red_cube", rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::thread spin_thread([&executor]() {executor.spin();});

  bool success = false;
  try {
    moveit::planning_interface::MoveGroupInterface arm(node, "arm");
    arm.setMaxVelocityScalingFactor(0.18);
    arm.setMaxAccelerationScalingFactor(0.18);

    // These poses align the Panthera fingers around the workcell red cube.
    constexpr std::array<double, 6> pregrasp{
      0.5231, 1.8250, 0.3756, 1.4493, 0.5231, 0.0};
    constexpr std::array<double, 6> grasp{
      0.6684, 1.84325, 0.1872, 1.51626, 0.67381, 0.04758};
    constexpr std::array<double, 6> lift{
      0.6684, 1.19943, 0.40948, 0.65016, 0.67381, 0.04758};

    success = setGripper(node, 0.04, 1.0) &&
      moveJoints(node, arm, pregrasp, "pregrasp") &&
      moveJoints(node, arm, grasp, "grasp") &&
      setGripper(node, 0.01, 1.5) &&
      moveJoints(node, arm, lift, "lift");
    RCLCPP_INFO(
      node->get_logger(), success ? "red-cube pick sequence completed" :
      "red-cube pick sequence failed");
  } catch (const std::exception & error) {
    RCLCPP_ERROR(node->get_logger(), "pick sequence exception: %s", error.what());
  }

  executor.cancel();
  spin_thread.join();
  rclcpp::shutdown();
  return success ? 0 : 1;
}

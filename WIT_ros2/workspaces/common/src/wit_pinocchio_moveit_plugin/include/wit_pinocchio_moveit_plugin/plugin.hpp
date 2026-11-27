#pragma once

#include "wit/pinocchio/kinematics_model.hpp"

#include <moveit/kinematics_base/kinematics_base.h>

#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace wit_pinocchio_moveit_plugin {

// This class only translates MoveIt messages and callbacks.  FK, IK,
// singularity damping and joint-limit handling stay in WIT_pinocchio.
class WitPinocchioKinematicsPlugin final : public kinematics::KinematicsBase {
 public:
  bool initialize(
      const rclcpp::Node::SharedPtr& node,
      const moveit::core::RobotModel& robot_model,
      const std::string& group_name,
      const std::string& base_frame,
      const std::vector<std::string>& tip_frames,
      double search_discretization) override;

  bool getPositionIK(
      const geometry_msgs::msg::Pose& ik_pose,
      const std::vector<double>& ik_seed_state,
      std::vector<double>& solution,
      moveit_msgs::msg::MoveItErrorCodes& error_code,
      const kinematics::KinematicsQueryOptions& options = {}) const override;

  bool searchPositionIK(
      const geometry_msgs::msg::Pose& ik_pose,
      const std::vector<double>& ik_seed_state,
      double timeout,
      std::vector<double>& solution,
      moveit_msgs::msg::MoveItErrorCodes& error_code,
      const kinematics::KinematicsQueryOptions& options = {}) const override;

  bool searchPositionIK(
      const geometry_msgs::msg::Pose& ik_pose,
      const std::vector<double>& ik_seed_state,
      double timeout,
      const std::vector<double>& consistency_limits,
      std::vector<double>& solution,
      moveit_msgs::msg::MoveItErrorCodes& error_code,
      const kinematics::KinematicsQueryOptions& options = {}) const override;

  bool searchPositionIK(
      const geometry_msgs::msg::Pose& ik_pose,
      const std::vector<double>& ik_seed_state,
      double timeout,
      std::vector<double>& solution,
      const IKCallbackFn& solution_callback,
      moveit_msgs::msg::MoveItErrorCodes& error_code,
      const kinematics::KinematicsQueryOptions& options = {}) const override;

  bool searchPositionIK(
      const geometry_msgs::msg::Pose& ik_pose,
      const std::vector<double>& ik_seed_state,
      double timeout,
      const std::vector<double>& consistency_limits,
      std::vector<double>& solution,
      const IKCallbackFn& solution_callback,
      moveit_msgs::msg::MoveItErrorCodes& error_code,
      const kinematics::KinematicsQueryOptions& options = {}) const override;

  bool getPositionFK(
      const std::vector<std::string>& link_names,
      const std::vector<double>& joint_angles,
      std::vector<geometry_msgs::msg::Pose>& poses) const override;

  const std::vector<std::string>& getJointNames() const override;
  const std::vector<std::string>& getLinkNames() const override;

 private:
  bool solve(
      const geometry_msgs::msg::Pose& ik_pose,
      const std::vector<double>& ik_seed_state,
      const std::vector<double>& consistency_limits,
      const IKCallbackFn& solution_callback,
      std::vector<double>& solution,
      moveit_msgs::msg::MoveItErrorCodes& error_code) const;

  std::string urdf_xml_;
  std::vector<std::string> joint_names_;
  std::vector<std::string> link_names_;
  std::unique_ptr<wit::pinocchio::PinocchioKinematicsModel> model_;
  std::size_t max_iterations_{500};
  double tolerance_{1.0e-4};
  double damping_{1.0e-6};
  double step_size_{0.5};
  mutable std::mutex model_mutex_;
};

}  // namespace wit_pinocchio_moveit_plugin

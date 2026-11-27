#include "wit_pinocchio_moveit_plugin/plugin.hpp"

#include <moveit/robot_model/joint_model_group.h>
#include <moveit/robot_model/robot_model.h>
#include <pluginlib/class_list_macros.hpp>

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <exception>

namespace wit_pinocchio_moveit_plugin {
namespace {

wit::control::CartesianPose toWitPose(
    const geometry_msgs::msg::Pose& pose) {
  wit::control::CartesianPose result;
  result.translation = {pose.position.x, pose.position.y, pose.position.z};
  Eigen::Quaterniond quaternion(
      pose.orientation.w, pose.orientation.x,
      pose.orientation.y, pose.orientation.z);
  if (quaternion.norm() == 0.0) {
    throw std::invalid_argument("IK quaternion has zero length");
  }
  quaternion.normalize();
  const Eigen::Matrix3d rotation = quaternion.toRotationMatrix();
  for (Eigen::Index row = 0; row < 3; ++row) {
    for (Eigen::Index column = 0; column < 3; ++column) {
      result.rotation[static_cast<std::size_t>(row * 3 + column)] =
          rotation(row, column);
    }
  }
  return result;
}

geometry_msgs::msg::Pose toRosPose(
    const wit::control::CartesianPose& pose) {
  geometry_msgs::msg::Pose result;
  result.position.x = pose.translation[0];
  result.position.y = pose.translation[1];
  result.position.z = pose.translation[2];
  Eigen::Matrix3d rotation;
  for (Eigen::Index row = 0; row < 3; ++row) {
    for (Eigen::Index column = 0; column < 3; ++column) {
      rotation(row, column) =
          pose.rotation[static_cast<std::size_t>(row * 3 + column)];
    }
  }
  Eigen::Quaterniond quaternion(rotation);
  quaternion.normalize();
  result.orientation.w = quaternion.w();
  result.orientation.x = quaternion.x();
  result.orientation.y = quaternion.y();
  result.orientation.z = quaternion.z();
  return result;
}

}  // namespace

bool WitPinocchioKinematicsPlugin::initialize(
    const rclcpp::Node::SharedPtr& node,
    const moveit::core::RobotModel& robot_model,
    const std::string& group_name,
    const std::string& base_frame,
    const std::vector<std::string>& tip_frames,
    double search_discretization) {
  if (tip_frames.size() != 1) {
    RCLCPP_ERROR(node->get_logger(),
                 "WIT Pinocchio supports exactly one tip frame");
    return false;
  }
  const auto* group = robot_model.getJointModelGroup(group_name);
  if (group == nullptr || !group->isChain()) {
    RCLCPP_ERROR(node->get_logger(),
                 "Planning group '%s' is not a kinematic chain",
                 group_name.c_str());
    return false;
  }

  storeValues(robot_model, group_name, base_frame, tip_frames,
              search_discretization);
  joint_names_ = group->getVariableNames();
  link_names_ = group->getLinkModelNames();
  if (joint_names_.empty()) {
    RCLCPP_ERROR(node->get_logger(), "Planning group has no joints");
    return false;
  }
  if (!node->has_parameter("robot_description") ||
      !node->get_parameter("robot_description", urdf_xml_) ||
      urdf_xml_.empty()) {
    RCLCPP_ERROR(node->get_logger(),
                 "robot_description is unavailable to the Pinocchio plugin");
    return false;
  }

  int configured_iterations = 500;
  lookupParam(node, "max_iterations", configured_iterations, 500);
  lookupParam(node, "tolerance", tolerance_, 1.0e-4);
  lookupParam(node, "damping", damping_, 1.0e-6);
  lookupParam(node, "step_size", step_size_, 0.5);
  if (configured_iterations <= 0 || !std::isfinite(tolerance_) ||
      tolerance_ <= 0.0 || !std::isfinite(damping_) || damping_ <= 0.0 ||
      !std::isfinite(step_size_) || step_size_ <= 0.0 || step_size_ > 1.0) {
    RCLCPP_ERROR(node->get_logger(),
                 "Invalid WIT Pinocchio solver parameters");
    return false;
  }
  max_iterations_ = static_cast<std::size_t>(configured_iterations);

  try {
    model_ = std::make_unique<wit::pinocchio::PinocchioKinematicsModel>(
        urdf_xml_, tip_frames.front(), joint_names_.size(),
        wit::pinocchio::UrdfSource::xml);
  } catch (const std::exception& error) {
    RCLCPP_ERROR(node->get_logger(), "Pinocchio initialization failed: %s",
                 error.what());
    return false;
  }
  RCLCPP_INFO(node->get_logger(),
              "WIT Pinocchio active for %s: %zu joints, %s -> %s",
              group_name.c_str(), joint_names_.size(), base_frame.c_str(),
              tip_frames.front().c_str());
  return true;
}

bool WitPinocchioKinematicsPlugin::getPositionIK(
    const geometry_msgs::msg::Pose& ik_pose,
    const std::vector<double>& ik_seed_state,
    std::vector<double>& solution,
    moveit_msgs::msg::MoveItErrorCodes& error_code,
    const kinematics::KinematicsQueryOptions&) const {
  return solve(ik_pose, ik_seed_state, {}, {}, solution, error_code);
}

bool WitPinocchioKinematicsPlugin::searchPositionIK(
    const geometry_msgs::msg::Pose& ik_pose,
    const std::vector<double>& ik_seed_state,
    double,
    std::vector<double>& solution,
    moveit_msgs::msg::MoveItErrorCodes& error_code,
    const kinematics::KinematicsQueryOptions&) const {
  return solve(ik_pose, ik_seed_state, {}, {}, solution, error_code);
}

bool WitPinocchioKinematicsPlugin::searchPositionIK(
    const geometry_msgs::msg::Pose& ik_pose,
    const std::vector<double>& ik_seed_state,
    double,
    const std::vector<double>& consistency_limits,
    std::vector<double>& solution,
    moveit_msgs::msg::MoveItErrorCodes& error_code,
    const kinematics::KinematicsQueryOptions&) const {
  return solve(ik_pose, ik_seed_state, consistency_limits, {}, solution,
               error_code);
}

bool WitPinocchioKinematicsPlugin::searchPositionIK(
    const geometry_msgs::msg::Pose& ik_pose,
    const std::vector<double>& ik_seed_state,
    double,
    std::vector<double>& solution,
    const IKCallbackFn& solution_callback,
    moveit_msgs::msg::MoveItErrorCodes& error_code,
    const kinematics::KinematicsQueryOptions&) const {
  return solve(ik_pose, ik_seed_state, {}, solution_callback, solution,
               error_code);
}

bool WitPinocchioKinematicsPlugin::searchPositionIK(
    const geometry_msgs::msg::Pose& ik_pose,
    const std::vector<double>& ik_seed_state,
    double,
    const std::vector<double>& consistency_limits,
    std::vector<double>& solution,
    const IKCallbackFn& solution_callback,
    moveit_msgs::msg::MoveItErrorCodes& error_code,
    const kinematics::KinematicsQueryOptions&) const {
  return solve(ik_pose, ik_seed_state, consistency_limits, solution_callback,
               solution, error_code);
}

bool WitPinocchioKinematicsPlugin::solve(
    const geometry_msgs::msg::Pose& ik_pose,
    const std::vector<double>& ik_seed_state,
    const std::vector<double>& consistency_limits,
    const IKCallbackFn& solution_callback,
    std::vector<double>& solution,
    moveit_msgs::msg::MoveItErrorCodes& error_code) const {
  if (model_ == nullptr || ik_seed_state.size() != joint_names_.size() ||
      (!consistency_limits.empty() &&
       consistency_limits.size() != joint_names_.size())) {
    error_code.val = moveit_msgs::msg::MoveItErrorCodes::INVALID_ROBOT_STATE;
    return false;
  }
  try {
    std::lock_guard<std::mutex> lock(model_mutex_);
    const auto result = model_->solvePose(
        ik_seed_state, toWitPose(ik_pose), max_iterations_, tolerance_,
        damping_, step_size_);
    if (!result.success) {
      error_code.val = moveit_msgs::msg::MoveItErrorCodes::NO_IK_SOLUTION;
      return false;
    }
    if (!consistency_limits.empty()) {
      for (std::size_t index = 0; index < result.position.size(); ++index) {
        if (std::abs(result.position[index] - ik_seed_state[index]) >
            consistency_limits[index]) {
          error_code.val = moveit_msgs::msg::MoveItErrorCodes::NO_IK_SOLUTION;
          return false;
        }
      }
    }
    solution = result.position;
  } catch (const std::exception& error) {
    RCLCPP_WARN(node_->get_logger(), "Pinocchio IK rejected request: %s",
                error.what());
    error_code.val = moveit_msgs::msg::MoveItErrorCodes::NO_IK_SOLUTION;
    return false;
  }

  error_code.val = moveit_msgs::msg::MoveItErrorCodes::SUCCESS;
  if (solution_callback) {
    solution_callback(ik_pose, solution, error_code);
    if (error_code.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS) {
      solution.clear();
      return false;
    }
  }
  return true;
}

bool WitPinocchioKinematicsPlugin::getPositionFK(
    const std::vector<std::string>& link_names,
    const std::vector<double>& joint_angles,
    std::vector<geometry_msgs::msg::Pose>& poses) const {
  if (joint_angles.size() != joint_names_.size()) return false;
  poses.clear();
  poses.reserve(link_names.size());
  try {
    for (const auto& link_name : link_names) {
      if (link_name == base_frame_) {
        geometry_msgs::msg::Pose identity;
        identity.orientation.w = 1.0;
        poses.push_back(identity);
        continue;
      }
      wit::pinocchio::PinocchioKinematicsModel link_model(
          urdf_xml_, link_name, joint_names_.size(),
          wit::pinocchio::UrdfSource::xml);
      poses.push_back(toRosPose(link_model.forward(joint_angles)));
    }
  } catch (const std::exception& error) {
    RCLCPP_WARN(node_->get_logger(), "Pinocchio FK rejected request: %s",
                error.what());
    poses.clear();
    return false;
  }
  return true;
}

const std::vector<std::string>&
WitPinocchioKinematicsPlugin::getJointNames() const {
  return joint_names_;
}

const std::vector<std::string>&
WitPinocchioKinematicsPlugin::getLinkNames() const {
  return link_names_;
}

}  // namespace wit_pinocchio_moveit_plugin

PLUGINLIB_EXPORT_CLASS(
    wit_pinocchio_moveit_plugin::WitPinocchioKinematicsPlugin,
    kinematics::KinematicsBase)

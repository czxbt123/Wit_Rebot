#include "example_support.hpp"

#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <trajectory_msgs/msg/joint_trajectory_point.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <csignal>
#include <cmath>
#include <condition_variable>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <map>
#include <memory>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace panthera_examples
{
namespace
{

using FollowTrajectory = control_msgs::action::FollowJointTrajectory;
using namespace std::chrono_literals;

constexpr std::array<const char *, 6> kJointNames{
  "joint1", "joint2", "joint3", "joint4", "joint5", "joint6"};

volatile std::sig_atomic_t g_stop_requested = 0;

void requestStop(int)
{
  g_stop_requested = 1;
}

bool stopRequested()
{
  return g_stop_requested != 0;
}

struct JointSample
{
  std::array<double, 6> position{};
  std::array<double, 6> velocity{};
  std::array<double, 6> effort{};
};

class ExampleContext
{
public:
  explicit ExampleContext(const std::string & node_name)
  : node_(std::make_shared<rclcpp::Node>(
        node_name,
        rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true)))
  {
    subscription_ = node_->create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::JointState::ConstSharedPtr message) {
        std::lock_guard<std::mutex> lock(mutex_);
        for (std::size_t index = 0; index < message->name.size(); ++index) {
          const auto found = std::find(
            kJointNames.begin(), kJointNames.end(), message->name[index]);
          if (found == kJointNames.end()) {
            continue;
          }
          const auto joint = static_cast<std::size_t>(found - kJointNames.begin());
          if (index < message->position.size()) {
            sample_.position[joint] = message->position[index];
          }
          if (index < message->velocity.size()) {
            sample_.velocity[joint] = message->velocity[index];
          }
          if (index < message->effort.size()) {
            sample_.effort[joint] = message->effort[index];
          }
          received_[joint] = true;
        }
        condition_.notify_all();
      });
    executor_.add_node(node_);
    spin_thread_ = std::thread([this]() {executor_.spin();});
  }

  ~ExampleContext()
  {
    executor_.cancel();
    if (spin_thread_.joinable()) {
      spin_thread_.join();
    }
  }

  rclcpp::Node::SharedPtr node() const {return node_;}

  JointSample sample(double timeout_s = 5.0)
  {
    std::unique_lock<std::mutex> lock(mutex_);
    const auto ready = condition_.wait_for(
      lock, std::chrono::duration<double>(timeout_s),
      [this]() {
        return std::all_of(
          received_.begin(), received_.end(), [](bool value) {
            return value;
          });
      });
    if (!ready) {
      throw std::runtime_error("timed out waiting for all six joints on /joint_states");
    }
    return sample_;
  }

  moveit::planning_interface::MoveGroupInterface & arm()
  {
    if (!arm_) {
      arm_ = std::make_unique<moveit::planning_interface::MoveGroupInterface>(node_, "arm");
      arm_->setMaxVelocityScalingFactor(0.2);
      arm_->setMaxAccelerationScalingFactor(0.2);
    }
    return *arm_;
  }

  bool moveNamed(const std::string & name, double velocity = 0.2)
  {
    if (name != "home") {
      home_reached_ = false;
    }
    auto & group = arm();
    group.setMaxVelocityScalingFactor(velocity);
    group.setMaxAccelerationScalingFactor(velocity);
    group.setStartStateToCurrentState();
    group.setNamedTarget(name);
    moveit::planning_interface::MoveGroupInterface::Plan plan;
    if (group.plan(plan) != moveit::core::MoveItErrorCode::SUCCESS) {
      RCLCPP_ERROR(node_->get_logger(), "planning to '%s' failed", name.c_str());
      return false;
    }
    const bool success = group.execute(plan) == moveit::core::MoveItErrorCode::SUCCESS;
    if (success && name == "home") {
      home_reached_ = true;
    }
    return success;
  }

  bool homeReached() const {return home_reached_;}

  bool sendTrajectory(const std::vector<trajectory_msgs::msg::JointTrajectoryPoint> & points)
  {
    home_reached_ = false;
    auto client = rclcpp_action::create_client<FollowTrajectory>(
      node_, "/arm_controller/follow_joint_trajectory");
    if (!client->wait_for_action_server(10s)) {
      RCLCPP_ERROR(node_->get_logger(), "arm trajectory action is unavailable");
      return false;
    }
    FollowTrajectory::Goal goal;
    for (const auto * name : kJointNames) {
      goal.trajectory.joint_names.emplace_back(name);
    }
    goal.trajectory.points = points;
    auto goal_future = client->async_send_goal(goal);
    if (goal_future.wait_for(5s) != std::future_status::ready) {
      RCLCPP_ERROR(node_->get_logger(), "trajectory goal was not accepted in time");
      return false;
    }
    const auto handle = goal_future.get();
    if (!handle) {
      RCLCPP_ERROR(node_->get_logger(), "trajectory goal was rejected");
      return false;
    }
    auto result_future = client->async_get_result(handle);
    const auto deadline = std::chrono::steady_clock::now() + 60s;
    while (result_future.wait_for(100ms) != std::future_status::ready) {
      if (stopRequested()) {
        RCLCPP_WARN(node_->get_logger(), "Ctrl+C received; cancelling trajectory before homing");
        client->async_cancel_goal(handle);
        result_future.wait_for(5s);
        return false;
      }
      if (std::chrono::steady_clock::now() >= deadline) {
        RCLCPP_ERROR(node_->get_logger(), "trajectory execution timed out");
        return false;
      }
    }
    const auto result = result_future.get();
    return result.code == rclcpp_action::ResultCode::SUCCEEDED &&
           result.result && result.result->error_code == 0;
  }

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::thread spin_thread_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr subscription_;
  std::unique_ptr<moveit::planning_interface::MoveGroupInterface> arm_;
  std::mutex mutex_;
  std::condition_variable condition_;
  JointSample sample_;
  std::array<bool, 6> received_{};
  bool home_reached_{false};
};

trajectory_msgs::msg::JointTrajectoryPoint point(
  const std::array<double, 6> & position, double time_s,
  const std::array<double, 6> & velocity = {})
{
  trajectory_msgs::msg::JointTrajectoryPoint result;
  result.positions.assign(position.begin(), position.end());
  result.velocities.assign(velocity.begin(), velocity.end());
  result.time_from_start = static_cast<builtin_interfaces::msg::Duration>(
    rclcpp::Duration::from_seconds(time_s));
  return result;
}

void printSample(const rclcpp::Logger & logger, const JointSample & sample)
{
  for (std::size_t index = 0; index < kJointNames.size(); ++index) {
    RCLCPP_INFO(
      logger, "%s: q=%+.5f rad, dq=%+.5f rad/s, effort=%+.5f",
      kJointNames[index], sample.position[index], sample.velocity[index], sample.effort[index]);
  }
}

bool runQuinticProfile(ExampleContext & context)
{
  const auto start = context.sample().position;
  auto target = start;
  target[1] = std::clamp(target[1] + 0.25, -1.8, 1.8);
  constexpr double duration = 4.0;
  constexpr int samples = 80;
  std::vector<trajectory_msgs::msg::JointTrajectoryPoint> points;
  points.reserve(samples + 1);
  for (int index = 0; index <= samples; ++index) {
    const double t = duration * static_cast<double>(index) / samples;
    const double u = t / duration;
    const double blend = 10.0 * std::pow(u, 3) - 15.0 * std::pow(u, 4) +
      6.0 * std::pow(u, 5);
    const double blend_rate = (30.0 * std::pow(u, 2) - 60.0 * std::pow(u, 3) +
      30.0 * std::pow(u, 4)) / duration;
    std::array<double, 6> position{};
    std::array<double, 6> velocity{};
    for (std::size_t joint = 0; joint < position.size(); ++joint) {
      position[joint] = start[joint] + blend * (target[joint] - start[joint]);
      velocity[joint] = blend_rate * (target[joint] - start[joint]);
    }
    points.push_back(point(position, std::max(0.001, t), velocity));
  }
  return context.sendTrajectory(points);
}

bool runSine(ExampleContext & context, double amplitude, double duration)
{
  const auto start = context.sample().position;
  constexpr int samples = 160;
  std::vector<trajectory_msgs::msg::JointTrajectoryPoint> points;
  points.reserve(samples + 1);
  for (int index = 0; index <= samples; ++index) {
    const double t = duration * static_cast<double>(index) / samples;
    auto position = start;
    std::array<double, 6> velocity{};
    position[3] += amplitude * std::sin(2.0 * M_PI * t / duration);
    velocity[3] = amplitude * 2.0 * M_PI / duration * std::cos(2.0 * M_PI * t / duration);
    points.push_back(point(position, std::max(0.001, t), velocity));
  }
  return context.sendTrajectory(points);
}

bool runForceObserver(ExampleContext & context)
{
  if (!context.moveNamed("pose1", 0.15)) {
    return false;
  }
  const auto logger = context.node()->get_logger();
  RCLCPP_WARN(
    logger,
    "The active ros2_control interface is position-only; this example computes terms "
    "but does not send raw torque commands.");
  for (int sample_index = 0; sample_index < 100 && !stopRequested(); ++sample_index) {
    const auto state = context.sample();
    if (sample_index % 20 == 0) {
      for (std::size_t joint = 0; joint < kJointNames.size(); ++joint) {
        const double friction = 0.08 * std::tanh(20.0 * state.velocity[joint]) +
          0.02 * state.velocity[joint];
        const double pd = -8.0 * state.velocity[joint];
        const double estimated = state.effort[joint] + pd + friction;
        RCLCPP_INFO(
          logger, "%s measured=%+.3f friction=%+.3f model_term=%+.3f",
          kJointNames[joint], state.effort[joint], friction, estimated);
      }
    }
    std::this_thread::sleep_for(20ms);
  }
  return context.moveNamed("home", 0.15);
}

bool recordTrajectory(ExampleContext & context)
{
  std::string path;
  double duration;
  context.node()->get_parameter_or(
    "output_path", path,
    std::string("/tmp/wit_joint_trajectory.csv"));
  context.node()->get_parameter_or("duration", duration, 5.0);
  std::ofstream output(path);
  if (!output) {
    throw std::runtime_error("cannot open trajectory output: " + path);
  }
  output << "time,joint1,joint2,joint3,joint4,joint5,joint6\n";
  const auto started = std::chrono::steady_clock::now();
  while (!stopRequested()) {
    const double elapsed = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - started).count();
    if (elapsed >= duration) {
      break;
    }
    const auto state = context.sample();
    output << std::fixed << std::setprecision(8) << elapsed;
    for (const auto value : state.position) {
      output << ',' << value;
    }
    output << '\n';
    std::this_thread::sleep_for(20ms);
  }
  RCLCPP_INFO(context.node()->get_logger(), "recorded trajectory to %s", path.c_str());
  return true;
}

bool replayTrajectory(ExampleContext & context)
{
  std::string path;
  context.node()->get_parameter_or(
    "input_path", path,
    std::string("/tmp/wit_joint_trajectory.csv"));
  std::ifstream input(path);
  if (!input) {
    throw std::runtime_error("cannot open trajectory input: " + path);
  }
  std::string line;
  std::getline(input, line);
  std::vector<trajectory_msgs::msg::JointTrajectoryPoint> points;
  while (std::getline(input, line)) {
    std::replace(line.begin(), line.end(), ',', ' ');
    std::istringstream row(line);
    double time_s;
    std::array<double, 6> position{};
    if (!(row >> time_s)) {
      continue;
    }
    bool valid = true;
    for (auto & value : position) {
      valid = valid && static_cast<bool>(row >> value);
    }
    if (valid) {
      points.push_back(point(position, std::max(0.001, time_s)));
    }
  }
  if (points.size() < 2) {
    throw std::runtime_error("trajectory requires at least two valid samples");
  }
  const bool success = context.sendTrajectory(points);
  return context.moveNamed("home", 0.15) && success;
}

bool dispatch(ExampleContext & context, Example example)
{
  auto & node = *context.node();
  switch (example) {
    case Example::state_monitor:
      printSample(node.get_logger(), context.sample());
      return true;
    case Example::move_home:
      return context.moveNamed("home", 0.15);
    case Example::joint_position_velocity:
      return context.moveNamed("pose1", 0.2) && context.moveNamed("home", 0.2);
    case Example::synchronized_joint_arrival: {
        const auto start = context.sample().position;
        auto target = start;
        target[0] += 0.15;
        target[1] += 0.20;
        target[3] -= 0.10;
        std::array<double, 6> zero{};
        return context.sendTrajectory({point(start, 0.001), point(target, 3.0, zero)}) &&
               context.moveNamed("home", 0.15);
      }
    case Example::forward_kinematics: {
        auto & arm = context.arm();
        const auto state = arm.getCurrentState(5.0);
        if (!state) {return false;}
        const auto transform = state->getGlobalLinkTransform(arm.getEndEffectorLink());
        const Eigen::Quaterniond rotation(transform.rotation());
        RCLCPP_INFO(
          node.get_logger(), "FK %s: xyz=[%.5f %.5f %.5f], quat=[%.5f %.5f %.5f %.5f]",
          arm.getEndEffectorLink().c_str(), transform.translation().x(),
          transform.translation().y(),
          transform.translation().z(), rotation.x(), rotation.y(), rotation.z(), rotation.w());
        return true;
      }
    case Example::inverse_kinematics: {
        auto & arm = context.arm();
        auto target = arm.getCurrentPose().pose;
        target.position.z += 0.03;
        arm.setStartStateToCurrentState();
        arm.setPoseTarget(target);
        moveit::planning_interface::MoveGroupInterface::Plan plan;
        const bool success = arm.plan(plan) == moveit::core::MoveItErrorCode::SUCCESS &&
          arm.execute(plan) == moveit::core::MoveItErrorCode::SUCCESS;
        arm.clearPoseTargets();
        return context.moveNamed("home", 0.15) && success;
      }
    case Example::cartesian_position_velocity: {
        auto & arm = context.arm();
        const auto current = arm.getCurrentPose().pose;
        auto first = current;
        auto second = current;
        first.position.z += 0.03;
        second.position.z += 0.03;
        second.position.y += 0.03;
        moveit_msgs::msg::RobotTrajectory trajectory;
        const double fraction = arm.computeCartesianPath(
          {first, second}, 0.005, 0.0, trajectory,
          true);
        RCLCPP_INFO(node.get_logger(), "Cartesian path fraction: %.3f", fraction);
        const bool success = fraction > 0.99 &&
          arm.execute(trajectory) == moveit::core::MoveItErrorCode::SUCCESS;
        return context.moveNamed("home", 0.15) && success;
      }
    case Example::gravity_friction_impedance_observer:
      return runForceObserver(context);
    case Example::quintic_zero_velocity_interpolation:
      return runQuinticProfile(context) && context.moveNamed("home", 0.15);
    case Example::joint_sine_trajectory:
      return runSine(context, 0.20, 6.0) && context.moveNamed("home", 0.15);
    case Example::record_joint_trajectory:
      return recordTrajectory(context);
    case Example::replay_joint_trajectory:
      return replayTrajectory(context);
  }
  return false;
}

}  // namespace

int run(int argc, char ** argv, Example example)
{
  g_stop_requested = 0;
  rclcpp::init(
    argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  const auto old_sigint = std::signal(SIGINT, requestStop);
  const auto old_sigterm = std::signal(SIGTERM, requestStop);
  int result = 1;
  try {
    ExampleContext context("panthera_control_example");
    result = dispatch(context, example) ? 0 : 1;
    if (stopRequested()) {
      RCLCPP_WARN(context.node()->get_logger(), "interrupt requested; returning the arm to home");
      if (!context.homeReached() && !context.moveNamed("home", 0.10)) {
        RCLCPP_ERROR(context.node()->get_logger(), "failed to return home after interrupt");
        result = 1;
      } else {
        RCLCPP_INFO(context.node()->get_logger(), "arm returned home; exiting");
        result = 130;
      }
    }
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("panthera_control_example"), "%s", error.what());
  }
  rclcpp::shutdown();
  std::signal(SIGINT, old_sigint);
  std::signal(SIGTERM, old_sigterm);
  return result;
}

}  // namespace panthera_examples

#include "shape_drawing.hpp"

#include "drawing/shapes.hpp"
#include "drawing/canvas.hpp"
#include "drawing/timing.hpp"
#include "drawing_runtime.hpp"
#include "drawing_arrival.hpp"
#include "drawing_feedback.hpp"

#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/robot_state/robot_state.h>
#include <moveit/robot_state/conversions.h>
#include <moveit_msgs/msg/display_trajectory.hpp>
#include <moveit_msgs/msg/robot_trajectory.hpp>
#include <rclcpp/executors.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/color_rgba.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <optional>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <functional>
#include <future>
#include <iostream>
#include <limits>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace wit_rebot_ht_shape_drawing
{
namespace
{

constexpr int kTargetMarkerBaseId = 0;

// CENTERLINE is the default robot-writing mode: every displayed LINE_STRIP is
// also one ordered MoveIt Cartesian stroke. OUTLINE and SOLID remain available
// for the previous TrueType contour and filled-face demonstrations.
enum class TextDrawingMode {CENTERLINE, OUTLINE, SOLID};
constexpr TextDrawingMode kTextDrawingMode = TextDrawingMode::CENTERLINE;
constexpr char kDefaultFontPath[] = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf";

std::vector<geometry_msgs::msg::Pose> worldStroke(
  const Stroke2 & stroke,
  const geometry_msgs::msg::Pose & center,
  const DrawingFrame & frame,
  double width,
  double height,
  double normal_offset = 0.0)
{
  std::vector<geometry_msgs::msg::Pose> result;
  result.reserve(stroke.size());
  for (const auto & [x, y] : stroke) {
    auto pose = center;
    const Eigen::Vector3d position =
      Eigen::Vector3d(center.position.x, center.position.y, center.position.z) +
      x * width * frame.horizontal + y * height * frame.vertical +
      normal_offset * frame.lift;
    pose.position.x = position.x();
    pose.position.y = position.y();
    pose.position.z = position.z();
    result.push_back(pose);
  }
  return result;
}

geometry_msgs::msg::Pose offsetAlongLift(
  geometry_msgs::msg::Pose pose,
  const DrawingFrame & frame,
  double distance)
{
  pose.position.x += distance * frame.lift.x();
  pose.position.y += distance * frame.lift.y();
  pose.position.z += distance * frame.lift.z();
  return pose;
}

geometry_msgs::msg::Pose endEffectorPoseForTcp(
  const geometry_msgs::msg::Pose & tcp_pose,
  const Eigen::Vector3d & tcp_offset)
{
  Eigen::Quaterniond orientation(
    tcp_pose.orientation.w, tcp_pose.orientation.x,
    tcp_pose.orientation.y, tcp_pose.orientation.z);
  orientation.normalize();
  const Eigen::Vector3d tcp_position(
    tcp_pose.position.x, tcp_pose.position.y, tcp_pose.position.z);
  const Eigen::Vector3d end_effector_position =
    tcp_position - orientation * tcp_offset;

  auto result = tcp_pose;
  result.position.x = end_effector_position.x();
  result.position.y = end_effector_position.y();
  result.position.z = end_effector_position.z();
  return result;
}

std::vector<geometry_msgs::msg::Pose> endEffectorWaypointsForTcp(
  const std::vector<geometry_msgs::msg::Pose> & tcp_waypoints,
  const Eigen::Vector3d & tcp_offset)
{
  std::vector<geometry_msgs::msg::Pose> result;
  result.reserve(tcp_waypoints.size());
  for (const auto & waypoint : tcp_waypoints) {
    result.push_back(endEffectorPoseForTcp(waypoint, tcp_offset));
  }
  return result;
}

geometry_msgs::msg::Point worldTextPoint(
  const Point2 & point,
  const geometry_msgs::msg::Pose & center,
  const DrawingFrame & frame,
  double width,
  double height,
  double normal_offset = 0.0)
{
  const Eigen::Vector3d position =
    Eigen::Vector3d(center.position.x, center.position.y, center.position.z) +
    point.first * width * frame.horizontal +
    point.second * height * frame.vertical + normal_offset * frame.lift;
  geometry_msgs::msg::Point result;
  result.x = position.x();
  result.y = position.y();
  result.z = position.z();
  return result;
}

void publishSolidTextMarker(
  const rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr & publisher,
  const rclcpp::Node::SharedPtr & node,
  const std::string & frame_id,
  const SolidText & cells,
  const std::vector<std::uint8_t> & painted,
  const geometry_msgs::msg::Pose & center,
  const DrawingFrame & frame,
  double width,
  double height)
{
  if (painted.size() != cells.size()) {
    throw std::invalid_argument("filled text color state has the wrong size");
  }
  const auto color = [](float red, float green, float blue) {
      std_msgs::msg::ColorRGBA result;
      result.r = red;
      result.g = green;
      result.b = blue;
      result.a = 1.0F;
      return result;
    };
  const auto yellow = color(1.0F, 0.82F, 0.05F);
  const auto blue = color(0.05F, 0.35F, 1.0F);

  visualization_msgs::msg::Marker marker;
  marker.header.frame_id = frame_id;
  marker.header.stamp = node->now();
  marker.ns = "wit_drawing_target";
  marker.id = kTargetMarkerBaseId;
  marker.pose.orientation.w = 1.0;
  marker.lifetime = rclcpp::Duration::from_seconds(0.0);
  marker.type = visualization_msgs::msg::Marker::TRIANGLE_LIST;
  marker.action = visualization_msgs::msg::Marker::ADD;
  marker.scale.x = 1.0;
  marker.scale.y = 1.0;
  marker.scale.z = 1.0;
  marker.color.a = 1.0F;
  marker.points.reserve(cells.size() * 6);
  marker.colors.reserve(cells.size() * 6);
  constexpr std::array<int, 6> triangle_indices{0, 1, 2, 0, 2, 3};
  for (std::size_t cell_index = 0; cell_index < cells.size(); ++cell_index) {
    const auto & cell_color = painted[cell_index] ? blue : yellow;
    for (const int corner_index : triangle_indices) {
      marker.points.push_back(
        worldTextPoint(
          cells[cell_index].corners[static_cast<std::size_t>(corner_index)],
          center, frame, width, height));
      marker.colors.push_back(cell_color);
    }
  }
  publisher->publish(marker);
}

bool paintSolidTextAt(
  const SolidText & cells,
  std::vector<std::uint8_t> & painted,
  const geometry_msgs::msg::Pose & center,
  const DrawingFrame & frame,
  double width,
  double height,
  const Eigen::Vector3d & touched_position,
  double brush_radius)
{
  bool changed = false;
  const double squared_radius = brush_radius * brush_radius;
  for (std::size_t index = 0; index < cells.size(); ++index) {
    if (painted[index]) {
      continue;
    }
    const auto cell_center = worldTextPoint(
      cells[index].center, center, frame, width, height);
    const Eigen::Vector3d cell_position(
      cell_center.x, cell_center.y, cell_center.z);
    if ((cell_position - touched_position).squaredNorm() <= squared_radius) {
      painted[index] = 1;
      changed = true;
    }
  }
  return changed;
}

void publishShapeMarker(
  const rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr & publisher,
  const rclcpp::Node::SharedPtr & node,
  const std::string & frame_id,
  const Shape2 & shape,
  const geometry_msgs::msg::Pose & center,
  const DrawingFrame & frame,
  double width,
  double height,
  double line_width,
  const std::string & marker_namespace,
  int marker_base_id,
  int & published_marker_count,
  float red,
  float green,
  float blue,
  double normal_offset)
{
  const int active_marker_count = std::min(
    static_cast<int>(shape.size()), kMaximumStrokeMarkers);
  for (int stroke_index = 0; stroke_index < active_marker_count; ++stroke_index) {
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = frame_id;
    marker.header.stamp = node->now();
    marker.ns = marker_namespace;
    marker.id = marker_base_id + stroke_index;
    marker.pose.orientation.w = 1.0;
    marker.lifetime = rclcpp::Duration::from_seconds(0.0);
    marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.scale.x = line_width;
    marker.color.r = red;
    marker.color.g = green;
    marker.color.b = blue;
    marker.color.a = 1.0F;
    const auto poses = worldStroke(
      shape[static_cast<std::size_t>(stroke_index)], center, frame,
      width, height, normal_offset);
    for (const auto & pose : poses) {
      geometry_msgs::msg::Point point;
      point.x = pose.position.x;
      point.y = pose.position.y;
      point.z = pose.position.z;
      marker.points.push_back(point);
    }
    publisher->publish(marker);
  }
  for (int stroke_index = active_marker_count; stroke_index < published_marker_count;
    ++stroke_index)
  {
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = frame_id;
    marker.header.stamp = node->now();
    marker.ns = marker_namespace;
    marker.id = marker_base_id + stroke_index;
    marker.action = visualization_msgs::msg::Marker::DELETE;
    publisher->publish(marker);
  }
  published_marker_count = active_marker_count;
}

void clearPreviousDrawing(
  const rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr & publisher,
  const rclcpp::Node::SharedPtr & node,
  const std::string & frame_id)
{
  visualization_msgs::msg::Marker marker;
  marker.header.frame_id = frame_id;
  marker.header.stamp = node->now();
  // This topic is dedicated to drawing markers, so DELETEALL safely removes
  // every yellow target and blue contact trace left by the previous run.
  marker.action = visualization_msgs::msg::Marker::DELETEALL;
  publisher->publish(marker);
}


using Arm = moveit::planning_interface::MoveGroupInterface;
using Stroke = std::vector<geometry_msgs::msg::Pose>;
using Trace = std::function<void(const Eigen::Vector3d &, double, bool)>;
using TraceFactory = std::function<Trace(std::size_t)>;

struct DrawingLimits
{
  double stroke_speed;
  double lift_speed;
  double corner_acceleration;
  double minimum_point_time;
};

bool playStroke(
  Arm & arm, const Arm::Plan & plan, const Stroke & stroke,
  const rclcpp::Logger & logger, const std::string & name,
  const Trace & trace, TcpPositionMonitor & feedback, DrawingSummary & total)
{
  std::vector<Eigen::Vector3d> reference;
  reference.reserve(stroke.size());
  for (const auto & p : stroke) {
    reference.emplace_back(p.position.x, p.position.y, p.position.z);
  }
  DrawingMetrics metrics(reference);
  std::vector<TcpPositionMonitor::Sample> samples;
  samples.reserve(64);
  feedback.begin();
  auto execution = std::async(
    std::launch::async, [&arm, &plan]() {return arm.execute(plan);});
  for (;;) {
    const bool done = execution.wait_for(std::chrono::milliseconds(40)) == std::future_status::ready;
    feedback.take(samples, done);
    for (std::size_t i = 0; i < samples.size(); ++i) {
      const auto & sample = samples[i];
      trace(sample.point, metrics.add(sample.point, sample.seconds), i + 1 == samples.size());
    }
    if (done) {break;}
  }
  reportDrawing(logger, name, metrics);
  total.merge(metrics);
  return execution.get() == moveit::core::MoveItErrorCode::SUCCESS;
}

struct DrawingSegment
{
  std::string name;
  Arm::Plan plan;
  std::optional<std::size_t> stroke_index{};
};

Arm::Plan planDrawingClose(Arm & gripper, const moveit::core::RobotState & start)
{
  Arm::Plan plan;
  gripper.setStartState(start);
  gripper.setMaxVelocityScalingFactor(1.0);
  gripper.setMaxAccelerationScalingFactor(1.0);
  gripper.setGoalJointTolerance(1e-5);
  if (!gripper.setNamedTarget("close") ||
    gripper.plan(plan) != moveit::core::MoveItErrorCode::SUCCESS)
  {
    throw std::runtime_error("J7 夹爪闭合规划失败，未执行");
  }
  const auto & path = plan.trajectory_.joint_trajectory;
  if (path.joint_names.size() != 1 || path.joint_names.front() != DrawingGripper::joint ||
    path.points.size() < 2 || !plan.trajectory_.multi_dof_joint_trajectory.points.empty())
  {
    throw std::runtime_error("J7 闭合轨迹不完整或包含其他关节");
  }
  double previous_time = -1.0;
  double previous_position = start.getVariablePosition(DrawingGripper::joint);
  for (const auto & point : path.points) {
    const double t = rclcpp::Duration(point.time_from_start).seconds();
    const double q = DrawingGripper::position(path.joint_names, point.positions);
    if (t < 0 || t <= previous_time || q < -1e-5 || q > previous_position + 1e-5) {
      throw std::runtime_error("J7 闭合轨迹时间或方向异常");
    }
    previous_time = t;
    previous_position = q;
  }
  DrawingGripper::verify(path.points.front().positions.front(),
    start.getVariablePosition(DrawingGripper::joint));
  DrawingGripper::verify(previous_position, DrawingGripper::closed);
  return plan;
}

bool runDrawing(
  const rclcpp::Node::SharedPtr & node, Arm & arm,
  const std::vector<Stroke> & strokes,
  const DrawingFrame & frame, const Eigen::Vector3d & offset, double lift,
  double step, const DrawingLimits & limits, bool home, const TraceFactory & make_trace,
  TcpPositionMonitor & feedback, DrawingRuntime & runtime)
{
  const auto logger = node->get_logger();
  runtime.checkBeforePlanning();
  if (runtime.ownsLifecycle() && !home) {throw std::runtime_error("控制会话必须规划回零");}
  if (runtime.isReal()) {
    RCLCPP_WARN(logger, "HT 实机模式，确认后先合上夹爪再绘图。请清空夹爪和路径并准备急停。");
  }
  auto cursor = arm.getCurrentState(3.0);
  if (!cursor) {
    throw std::runtime_error("无法读取当前关节位置，取消规划");
  }
  const auto * fingers = cursor->getRobotModel()->getJointModelGroup("gripper");
  if (!fingers || !fingers->hasJointModel(DrawingGripper::joint) ||
    !cursor->satisfiesBounds(fingers, DrawingGripper::tolerance))
  {
    throw std::runtime_error("请检查 HT 夹爪模型和 J7 行程，取消规划");
  }
  cursor->enforceBounds(fingers);
  const double initial_finger = cursor->getVariablePosition(DrawingGripper::joint);
  moveit_msgs::msg::DisplayTrajectory preview;
  preview.model_id = arm.getRobotModel()->getName();
  moveit::core::robotStateToRobotStateMsg(*cursor, preview.trajectory_start);
  // Keep J7 separate from the six-axis paths. Replay the very same closure
  // that was previewed, then use the closed geometry for every arm segment.
  std::optional<Arm> gripper;
  Arm::Plan close_plan;
  if (initial_finger > DrawingGripper::tolerance) {
    gripper.emplace(node, "gripper");
    close_plan = planDrawingClose(*gripper, *cursor);
    preview.trajectory.push_back(close_plan.trajectory_);
    RCLCPP_INFO(logger, "J7 夹爪闭合已规划，单指 %.2f mm → 0 mm", initial_finger * 1000);
  }
  cursor->setVariablePosition(DrawingGripper::joint, DrawingGripper::closed);
  cursor->update();
  std::vector<DrawingSegment> segments;
  constexpr double start_tolerance_rad = DrawingArrival::tolerance;
  auto append = [&](const std::string & name, Arm::Plan plan) {
      const auto & path = plan.trajectory_.joint_trajectory;
      if (path.points.empty() || path.joint_names.size() != 6) {
        throw std::runtime_error(name + "缺少完整六轴轨迹");
      }
      double previous_time = -1.0;
      for (const auto & point : path.points) {
        const double t = rclcpp::Duration(point.time_from_start).seconds();
        if (t < 0 || t <= previous_time) {
          throw std::runtime_error(name + "轨迹时间未递增");
        }
        previous_time = t;
        if (point.positions.size() != path.joint_names.size() ||
          !std::all_of(point.positions.begin(), point.positions.end(),
            [](double q) {return std::isfinite(q);}))
        {
          throw std::runtime_error(name + "关节数据无效");
        }
      }
      for (std::size_t j = 0; j < path.joint_names.size(); ++j) {
        const double gap = cursor->getVariablePosition(path.joint_names[j]) -
          path.points.front().positions[j];
        if (!(std::abs(gap) <= start_tolerance_rad)) {
          throw std::runtime_error(name + "与上一段轨迹不连续");
        }
      }
      cursor->setVariablePositions(path.joint_names, path.points.back().positions);
      cursor->update();
      arm.setStartState(*cursor);
      RCLCPP_INFO(logger, "%s 规划时长 %.2f s", name.c_str(), previous_time);
      preview.trajectory.push_back(plan.trajectory_);
      segments.push_back({name, std::move(plan)});
    };
  auto joint_move = [&](const std::string & name, bool target_ok) {
      Arm::Plan plan;
      if (!target_ok || arm.plan(plan) != moveit::core::MoveItErrorCode::SUCCESS) {
        throw std::runtime_error(name + "规划失败，未执行");
      }
      arm.clearPoseTargets();
      append(name, std::move(plan));
    };
  auto line = [&](const std::string & name, const Stroke & poses, double speed) {
      Arm::Plan plan;
      const double fraction = arm.computeCartesianPath(
        endEffectorWaypointsForTcp(poses, offset), step, 0.0, plan.trajectory_, true);
      auto & points = plan.trajectory_.joint_trajectory.points;
      if (!(fraction >= 1.0) || points.size() < 2) {
        throw std::runtime_error(name + "路径不完整，完成比例 " + std::to_string(fraction));
      }
      // Use FK at the planned timestamps. Only stretch the original trajectory,
      // preserving its relative timing, velocity and acceleration constraints.
      std::vector<Eigen::Vector3d> tcp;
      std::vector<double> times;
      tcp.reserve(points.size());
      times.reserve(points.size());
      auto state = *cursor;
      const auto & joints = plan.trajectory_.joint_trajectory.joint_names;
      for (const auto & point : points) {
        if (point.positions.size() != joints.size()) {
          throw std::runtime_error(name + "笛卡尔段缺少关节数据");
        }
        state.setVariablePositions(joints, point.positions);
        tcp.push_back(state.getGlobalLinkTransform(arm.getEndEffectorLink()) * offset);
        times.push_back(rclcpp::Duration(point.time_from_start).seconds());
      }
      const double scale = drawingTimeScale(
        tcp, times, speed, limits.corner_acceleration, limits.minimum_point_time);
      if (times.back() * scale >= std::numeric_limits<std::int32_t>::max()) {
        throw std::runtime_error(name + "时长超出 ROS Duration 范围");
      }
      for (auto & point : points) {
        point.time_from_start = rclcpp::Duration::from_seconds(
          rclcpp::Duration(point.time_from_start).seconds() * scale);
        for (auto & v : point.velocities) {v /= scale;}
        for (auto & a : point.accelerations) {a /= scale * scale;}
      }
      append(name, std::move(plan));
    };
  arm.setStartState(*cursor);
  if (strokes.empty()) {throw std::runtime_error("没有可绘制的笔画");}
  for (std::size_t i = 0; i < strokes.size(); ++i) {
    const auto & stroke = strokes[i];
    if (stroke.size() < 2) {throw std::runtime_error("笔画缺少有效路径");}
    const auto label = "第 " + std::to_string(i + 1) + " 笔";
    const auto above = offsetAlongLift(stroke.front(), frame, lift);
    if (i == 0) {
      joint_move("进场", arm.setPoseTarget(endEffectorPoseForTcp(above, offset)));
    } else {
      // The previous stroke can end at the next start. Do not ask MoveIt
      // to time a zero-length transfer.
      const auto & a = strokes[i - 1].back().position;
      const auto & b = stroke.front().position;
      if (std::hypot(a.x - b.x, a.y - b.y, a.z - b.z) > 1e-8) {
        line(label + "移笔", {above}, limits.stroke_speed);
      }
    }
    line(label + "落笔", {stroke.front()}, limits.lift_speed);
    line(label + "绘制", stroke, limits.stroke_speed);
    segments.back().stroke_index = i;
    line(label + "抬笔", {offsetAlongLift(stroke.back(), frame, lift)}, limits.lift_speed);
  }
  if (home) {
    joint_move("回零", arm.setNamedTarget("home"));
  }

  auto display = node->create_publisher<moveit_msgs::msg::DisplayTrajectory>(
    "/display_planned_path", rclcpp::QoS(1).transient_local());
  RCLCPP_INFO(logger, "完整规划通过，共 %zu 段。绘图时夹爪闭合，请在 RViz 检查整条轨迹。",
    preview.trajectory.size());
  // A newline typed while planning must not authorize motion.
  if (!isatty(STDIN_FILENO) || tcflush(STDIN_FILENO, TCIFLUSH) != 0) {
    throw std::runtime_error("需要在交互终端确认，未执行");
  }
  while (rclcpp::ok()) {
    display->publish(preview);
    std::cout << (runtime.previewOnly() ?
      "仅预演，r 重播，Enter 或 q 退出 > " :
      runtime.isReal() ? "Enter 使能实机并执行，r 重播，q 取消 > " :
      "Enter 在仿真执行，r 重播，q 取消 > ") << std::flush;
    std::string answer;
    if (!std::getline(std::cin, answer) || answer == "q" || answer == "Q") {
      RCLCPP_INFO(logger, "已取消，未执行任何轨迹");
      return false;
    }
    if (answer.empty()) {
      if (runtime.previewOnly()) {return false;}
      break;
    }
    if (answer != "r" && answer != "R") {
      RCLCPP_WARN(logger, "输入无效，未执行");
    }
  }
  if (!rclcpp::ok() || runtime.previewOnly()) {return false;}
  bool previous_completed = false;
  bool require_closed = false;
  auto check_pose = [&](const DrawingSegment & segment, bool end) {
    const auto & path = segment.plan.trajectory_.joint_trajectory;
    const auto & expected = end ? path.points.back() : path.points.front();
    using Clock = std::chrono::steady_clock;
    const auto began = Clock::now();
    const auto deadline = began + DrawingArrival::timeout;
    const bool entering = require_closed && !previous_completed;
    DrawingArrival arrival(previous_completed, end || entering, node->now().nanoseconds());
    const auto elapsed = [&]() {
        return std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - began).count();
      };
    while (rclcpp::ok() && Clock::now() < deadline) {
      const auto state = feedback.nextState(arrival.stamp(), deadline);
      if (!state || !rclcpp::ok() || Clock::now() >= deadline) {break;}
      const auto stamp = rclcpp::Time(state->header.stamp).nanoseconds();
      if (stamp > node->now().nanoseconds()) {
        throw std::runtime_error(segment.name + " 关节反馈时钟异常");
      }
      const auto finger = DrawingGripper::position(state->name, state->position);
      DrawingGripper::verify(finger, require_closed ? DrawingGripper::closed : initial_finger);
      const bool waiting = arrival.settling();
      const auto result = arrival.observe(
        path.joint_names, expected.positions, state->name, state->position, stamp);
      if (result == DrawingArrival::Result::reject) {break;}
      if (!waiting && arrival.settling()) {
        RCLCPP_WARN(logger, "%s 等待关节收敛，%s", segment.name.c_str(), arrival.detail().c_str());
      }
      if (result == DrawingArrival::Result::ready) {
        if (entering) {
          RCLCPP_INFO(logger, "J7 夹爪连续三帧确认闭合，单指 %.2f mm", finger * 1000);
        }
        if (arrival.settling()) {
          RCLCPP_INFO(logger, "%s 已连续三帧到位，等待 %ld ms", segment.name.c_str(), elapsed());
        }
        return;
      }
    }
    throw std::runtime_error(segment.name + (end ? "未确认回零" : "起点未通过复核") +
      "，等待 " + std::to_string(elapsed()) + " ms，" + arrival.detail());
  };
  check_pose(segments.front(), false);
  DrawingSummary total;
  const auto started = std::chrono::steady_clock::now();
  try {
    runtime.activate();
    if (gripper) {
      check_pose(segments.front(), false);
      RCLCPP_INFO(logger, "执行 J7 夹爪闭合");
      if (gripper->execute(close_plan) != moveit::core::MoveItErrorCode::SUCCESS) {
        throw std::runtime_error("J7 夹爪闭合失败，未进入绘图路径");
      }
    }
    require_closed = true;
    for (const auto & segment : segments) {
      check_pose(segment, false);
      RCLCPP_INFO(logger, "执行 %s", segment.name.c_str());
      const bool ok = segment.stroke_index ?
        playStroke(arm, segment.plan, strokes.at(*segment.stroke_index), logger, segment.name,
          make_trace(*segment.stroke_index), feedback, total) :
        arm.execute(segment.plan) == moveit::core::MoveItErrorCode::SUCCESS;
      if (!ok) {throw std::runtime_error(segment.name + "执行失败，停止后续轨迹");}
      previous_completed = true;
    }
    if (runtime.ownsLifecycle()) {
      check_pose(segments.back(), true);
      runtime.finish();
      RCLCPP_INFO(logger, "回零反馈已确认，HT 组件已停用");
    }
  } catch (...) {
    runtime.onFailure();
    throw;
  }
  reportDrawing(logger, "整图", total);
  RCLCPP_INFO(logger, "执行耗时 %.2f s",
    std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count());
  return true;
}

}  // namespace

int run(int argc, char ** argv, const std::string & shape_name)
{
  try {
    validateDrawingArguments(argc, argv);
  } catch (const std::exception & error) {
    std::cerr << error.what() << std::endl;
    return 2;
  }
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>(
    "draw_" + shape_name,
    rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::thread executor_thread([&executor]() {executor.spin();});

  int exit_code = 1;
  // Keep the subscriber alive until after the executor has stopped.
  std::unique_ptr<TcpPositionMonitor> tcp_monitor;
  try {
    DrawingRuntime runtime(node);
    std::string svg_path;
    node->get_parameter_or("svg_path", svg_path, std::string());
    bool alphabet_preview = false;
    node->get_parameter_or("alphabet_preview", alphabet_preview, false);
    alphabet_preview = alphabet_preview && shape_name == "text";
    std::string drawing_text;
    if (!svg_path.empty() && (shape_name != "text" || alphabet_preview || node->has_parameter("text"))) {
      throw std::invalid_argument("svg_path 仅供 13 号单独使用，不能与 text 或字母表预览混用");
    }
    if (shape_name == "text" && svg_path.empty()) {
      node->get_parameter_or("text", drawing_text, std::string());
      if (drawing_text.empty() && !alphabet_preview) {
        std::cout << "请输入 1-12 个英文字母（可含空格）：" << std::flush;
        std::getline(std::cin, drawing_text);
      }
    }
    std::string font_path = kDefaultFontPath;
    node->get_parameter_or("font_path", font_path, font_path);
    double default_width = 0.10;
    double default_height = 0.09;
    if (alphabet_preview) {
      default_width = 0.22;
      default_height = 0.045;
    } else if (!svg_path.empty()) {
      default_height = 0.0367;
    } else if (shape_name == "text") {
      const double character_count = static_cast<double>(drawing_text.size());
      default_width = std::min(0.10, 0.017 * character_count + 0.002 * (character_count - 1.0));
      const double layout_units = character_count + 0.18 * (character_count - 1.0);
      const double physical_glyph_width = default_width / layout_units;
      // Compact sans-serif capitals use an approximately 0.9 cell aspect.
      default_height = std::min(0.025, physical_glyph_width / 0.9);
    }
    const auto double_parameter = [&node](const std::string & name, double fallback) {
        double value = fallback;
        node->get_parameter_or(name, value, fallback);
        return value;
      };
    const double width = double_parameter("width", default_width);
    const double height = double_parameter("height", default_height);
    const double preview_seconds = double_parameter("preview_seconds", 0.0);
    const double lift_height = double_parameter("lift_height", 0.03);
    const double eef_step = double_parameter("eef_step", 0.003);
    const DrawingLimits limits{
      double_parameter("drawing_speed_m_s", 0.075),
      double_parameter("lift_speed_m_s", 0.10),
      double_parameter("corner_acceleration_m_s2", 1.5),
      double_parameter("point_time", 0.0)};
    const double error_threshold = double_parameter("trace_error_m", 0.002);
    const double default_text_line_width =
      kTextDrawingMode == TextDrawingMode::CENTERLINE ?
      std::min(0.0009, height * 0.035) : std::min(0.0008, height * 0.05);
    const double marker_line_width = double_parameter(
      "marker_line_width", shape_name == "text" ? default_text_line_width : 0.002);
    const double solid_brush_radius = double_parameter(
      "solid_brush_radius", std::max(0.0015, height * 0.07));
    // tcp_link is the configured HT fingertip midpoint. A fitted tool may
    // supply a measured offset from this link, expressed in the link frame.
    const Eigen::Vector3d tcp_offset(
      double_parameter("tcp_offset_x", 0.0),
      double_parameter("tcp_offset_y", 0.0),
      double_parameter("tcp_offset_z", 0.0));
    bool return_home = true;
    node->get_parameter_or("return_home", return_home, true);
    bool print_waypoints =
      shape_name == "text" && !alphabet_preview &&
      kTextDrawingMode == TextDrawingMode::CENTERLINE;
    node->get_parameter_or("print_waypoints", print_waypoints, print_waypoints);
    std::int64_t heart_points_parameter = 80;
    node->get_parameter_or(
      "heart_points", heart_points_parameter, static_cast<std::int64_t>(80));
    if (heart_points_parameter < 20 || heart_points_parameter > 4096) {
      throw std::invalid_argument("heart_points 必须在 20 至 4096 之间");
    }
    const int heart_points = static_cast<int>(heart_points_parameter);
    std::string drawing_plane = "front";
    node->get_parameter_or("drawing_plane", drawing_plane, std::string("front"));
    for (double value : {width, height, lift_height, eef_step, marker_line_width, error_threshold,
      solid_brush_radius, limits.stroke_speed, limits.lift_speed, limits.corner_acceleration})
    {
      if (!std::isfinite(value) || value <= 0) {
        throw std::invalid_argument("绘图尺寸、步长、速度和加速度必须是有限正数");
      }
    }
    if (!tcp_offset.allFinite() || !std::isfinite(preview_seconds) || preview_seconds < 0 ||
      !std::isfinite(limits.minimum_point_time) || limits.minimum_point_time < 0) {
      throw std::invalid_argument("绘图工具偏移或时间参数无效");
    }
    auto arm = moveit::planning_interface::MoveGroupInterface(node, "arm");
    arm.setMaxVelocityScalingFactor(1.0);
    arm.setMaxAccelerationScalingFactor(1.0);
    arm.setPlanningTime(8.0);

    const auto & robot_model = arm.getRobotModel();
    moveit::core::RobotState pose1_state(robot_model);
    const auto * joint_group = robot_model->getJointModelGroup("arm");
    if (!joint_group || !pose1_state.setToDefaultValues(joint_group, "pose1")) {
      throw std::runtime_error("MoveIt named state 'pose1' is unavailable");
    }
    const std::string end_effector_link = arm.getEndEffectorLink();
    if (end_effector_link != "tcp_link" || arm.getPlanningFrame() != "base_link") {
      throw std::runtime_error("HT 绘图要求 base_link 和 tcp_link，请检查 MoveIt 模型");
    }
    tcp_monitor = std::make_unique<TcpPositionMonitor>(node, robot_model, end_effector_link, tcp_offset);
    const Eigen::Vector3d nominal = pose1_state.getGlobalLinkTransform(end_effector_link).translation();
    const bool table = drawing_plane == "horizontal";
    const Eigen::Vector3d origin(
      double_parameter("center_x", table ? 0.30 : nominal.x()),
      double_parameter("center_y", table ? 0.0 : nominal.y()),
      double_parameter("center_z", table ? 0.18 : nominal.z()));
    const DrawingFrame frame = drawingFrame(origin, drawing_plane);
    const Eigen::Quaterniond orientation = frame.toolOrientation();
    geometry_msgs::msg::Pose center;
    center.position.x = origin.x();
    center.position.y = origin.y();
    center.position.z = origin.z();
    center.orientation.x = orientation.x();
    center.orientation.y = orientation.y();
    center.orientation.z = orientation.z();
    center.orientation.w = orientation.w();

    Shape2 shape;
    std::vector<TextStrokeLabel> text_stroke_labels;
    if (alphabet_preview) {
      shape = alphabetInspectionShape();
    } else if (!svg_path.empty()) {
      shape = svgShape(svg_path);
    } else if (shape_name == "heart") {
      shape = heartShape(heart_points);
    } else if (shape_name == "text") {
      shape = kTextDrawingMode == TextDrawingMode::CENTERLINE ?
        textShape(drawing_text, &text_stroke_labels) :
        trueTypeTextShape(drawing_text, font_path);
    } else {
      throw std::invalid_argument("unsupported drawing shape: " + shape_name);
    }
    const bool solid_text =
      svg_path.empty() && shape_name == "text" && !alphabet_preview &&
      kTextDrawingMode == TextDrawingMode::SOLID;
    const SolidText solid_text_cells = solid_text ?
      filledTextShape(shape, width, height) : SolidText{};
    const Shape2 fill = solid_text ?
      filledTextMotionShape(shape, height, solid_brush_radius) : Shape2{};
    const Shape2 & motion_shape = solid_text ? fill : shape;
    std::vector<std::uint8_t> solid_text_painted(solid_text_cells.size(), 0);
    const std::string drawing_label = alphabet_preview ? "alphabet inspection sheet" :
      !svg_path.empty() ? "SVG " + svg_path :
      (shape_name == "text" ? "text '" + drawing_text + "'" : shape_name);
    int target_marker_count = 0;
    const std::size_t marker_queue_depth = std::max<std::size_t>(2, shape.size() + 1);
    auto marker_publisher = node->create_publisher<visualization_msgs::msg::Marker>(
      "/wit_drawing/shape",
      rclcpp::QoS(rclcpp::KeepLast(marker_queue_depth)).transient_local().reliable());
    if (print_waypoints) {
      for (std::size_t stroke_index = 0; stroke_index < motion_shape.size(); ++stroke_index) {
        const auto & ordered_points = motion_shape[stroke_index];
        const bool has_label = stroke_index < text_stroke_labels.size();
        if (has_label) {
          RCLCPP_INFO(
            node->get_logger(), "%c 【第%zu笔】: %zu ordered (x,y) points",
            text_stroke_labels[stroke_index].letter,
            text_stroke_labels[stroke_index].stroke_number,
            ordered_points.size());
        }
        for (std::size_t point_index = 0; point_index < ordered_points.size(); ++point_index) {
          const auto & point = ordered_points[point_index];
          if (has_label) {
            RCLCPP_INFO(
              node->get_logger(),
              "  %c 【第%zu笔】 point=%zu: (%.6f, %.6f)",
              text_stroke_labels[stroke_index].letter,
              text_stroke_labels[stroke_index].stroke_number,
              point_index + 1, point.first, point.second);
          } else {
            RCLCPP_INFO(
              node->get_logger(),
              "  stroke=%zu point=%zu: (%.6f, %.6f)",
              stroke_index + 1, point_index + 1,
              point.first, point.second);
          }
        }
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    clearPreviousDrawing(marker_publisher, node, arm.getPlanningFrame());
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    RCLCPP_INFO(
      node->get_logger(),
      "Published %s preview on the %s plane: width=%.3f m, height=%.3f m; "
      "TCP offset=(%.4f, %.4f, %.4f) m; target marker preview %.1f s",
      drawing_label.c_str(), drawing_plane.c_str(), width, height,
      tcp_offset.x(), tcp_offset.y(), tcp_offset.z(), preview_seconds);
    const auto preview_deadline = std::chrono::steady_clock::now() +
      std::chrono::duration<double>(preview_seconds);
    do {
      if (alphabet_preview) {
        publishShapeMarker(
          marker_publisher, node, arm.getPlanningFrame(), shape, center, frame,
          width, height, marker_line_width, "wit_drawing_target", kTargetMarkerBaseId,
          target_marker_count,
          0.05F, 0.35F, 1.0F, 0.0);
      } else if (solid_text) {
        publishSolidTextMarker(
          marker_publisher, node, arm.getPlanningFrame(), solid_text_cells,
          solid_text_painted, center, frame, width, height);
        target_marker_count = 1;
      } else {
        publishShapeMarker(
          marker_publisher, node, arm.getPlanningFrame(), shape, center, frame,
          width, height, marker_line_width, "wit_drawing_target", kTargetMarkerBaseId,
          target_marker_count,
          1.0F, 0.82F, 0.05F, 0.0);
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    } while (rclcpp::ok() && std::chrono::steady_clock::now() < preview_deadline);

    if (alphabet_preview) {
      RCLCPP_INFO(
        node->get_logger(),
        "Alphabet inspection only: A-Z on row 1, a-z on row 2; the arm will not move");
      std::cout << "字母表已显示，检查完成后按 Enter 退出……" << std::flush;
      std::string ignored;
      std::getline(std::cin, ignored);
      exit_code = 0;
      executor.cancel();
      if (executor_thread.joinable()) {
        executor_thread.join();
      }
      rclcpp::shutdown();
      return exit_code;
    }

    std::vector<Stroke> strokes;
    for (const auto & path : motion_shape) {
      strokes.push_back(worldStroke(path, center, frame, width, height));
    }
    const auto make_trace = [&](std::size_t stroke_index) -> Trace {
        FeedbackTrace trace(marker_publisher, arm.getPlanningFrame(), stroke_index,
          marker_line_width, error_threshold);
        return [&, changed = false, trace = std::move(trace)](
          const Eigen::Vector3d & p, double error, bool publish) mutable {
            trace.add(p, error);
            if (solid_text) {
              changed |= paintSolidTextAt(solid_text_cells, solid_text_painted,
                center, frame, width, height, p, solid_brush_radius);
            }
            if (!publish) {return;}
            if (changed) {
              changed = false;
              publishSolidTextMarker(marker_publisher, node, arm.getPlanningFrame(),
                solid_text_cells, solid_text_painted, center, frame, width, height);
            }
            trace.publish();
          };
      };
    const bool success = runDrawing(node, arm, strokes, frame, tcp_offset, lift_height, eef_step,
      limits, return_home, make_trace, *tcp_monitor, runtime);
    if (!success) {exit_code = 0;}
    if (success) {
      RCLCPP_INFO(node->get_logger(), "%s drawing completed", drawing_label.c_str());
      exit_code = 0;
    }
  } catch (const std::exception & error) {
    RCLCPP_ERROR(node->get_logger(), "%s", error.what());
  }

  executor.cancel();
  if (executor_thread.joinable()) {
    executor_thread.join();
  }
  rclcpp::shutdown();
  return exit_code;
}

}  // namespace wit_rebot_ht_shape_drawing

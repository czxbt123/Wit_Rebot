#include "shape_drawing.hpp"

#include <ft2build.h>
#include FT_FREETYPE_H
#include FT_OUTLINE_H

#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/robot_state/robot_state.h>
#include <moveit_msgs/msg/robot_trajectory.hpp>
#include <rclcpp/executors.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/color_rgba.hpp>
#include <visualization_msgs/msg/marker.hpp>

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

using Point2 = std::pair<double, double>;
using Stroke2 = std::vector<Point2>;
using Shape2 = std::vector<Stroke2>;

struct TextStrokeLabel
{
  char letter;
  std::size_t stroke_number;
};

struct SolidCell
{
  std::array<Point2, 4> corners;
  Point2 center;
};

using SolidText = std::vector<SolidCell>;

constexpr int kMaximumStrokeMarkers = 128;
constexpr int kTargetMarkerBaseId = 0;

// CENTERLINE is the default robot-writing mode: every displayed LINE_STRIP is
// also one ordered MoveIt Cartesian stroke. OUTLINE and SOLID remain available
// for the previous TrueType contour and filled-face demonstrations.
enum class TextDrawingMode {CENTERLINE, OUTLINE, SOLID};
constexpr TextDrawingMode kTextDrawingMode = TextDrawingMode::CENTERLINE;
constexpr char kDefaultFontPath[] = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf";

struct DrawingFrame
{
  Eigen::Vector3d horizontal;
  Eigen::Vector3d vertical;
  Eigen::Vector3d lift;
};

class TcpPositionMonitor
{
public:
  TcpPositionMonitor(
    const rclcpp::Node::SharedPtr & node,
    const moveit::core::RobotModelConstPtr & robot_model,
    std::string end_effector_link,
    const Eigen::Vector3d & tcp_offset)
  : state_(robot_model), end_effector_link_(std::move(end_effector_link)),
    tcp_offset_(tcp_offset)
  {
    state_.setToDefaultValues();
    subscription_ = node->create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::JointState::SharedPtr message) {
        if (message->name.size() != message->position.size()) {
          return;
        }
        std::lock_guard<std::mutex> lock(mutex_);
        state_.setVariablePositions(message->name, message->position);
        state_.update();
        // The MoveIt end-effector link is located at the finger joint roots,
        // not at the physical center between the jaws. Apply the same local
        // TCP offset used when generating planning targets so progress follows
        // the point that is actually drawing.
        position_ =
        state_.getGlobalLinkTransform(end_effector_link_) * tcp_offset_;
        received_ = true;
      });
  }

  bool position(Eigen::Vector3d & result) const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!received_) {
      return false;
    }
    result = position_;
    return true;
  }

private:
  mutable std::mutex mutex_;
  moveit::core::RobotState state_;
  std::string end_effector_link_;
  Eigen::Vector3d tcp_offset_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d position_{Eigen::Vector3d::Zero()};
  bool received_{false};
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr subscription_;
};

class PolylineProgress
{
public:
  explicit PolylineProgress(const std::vector<geometry_msgs::msg::Pose> & waypoints)
  {
    points_.reserve(waypoints.size());
    for (const auto & waypoint : waypoints) {
      points_.emplace_back(
        waypoint.position.x, waypoint.position.y, waypoint.position.z);
    }
    cumulative_length_.assign(points_.size(), 0.0);
    segment_length_.reserve(points_.size() > 1 ? points_.size() - 1 : 0);
    for (std::size_t index = 1; index < points_.size(); ++index) {
      const double length = (points_[index] - points_[index - 1]).norm();
      segment_length_.push_back(length);
      cumulative_length_[index] = cumulative_length_[index - 1] + length;
    }
    total_length_ = cumulative_length_.empty() ? 0.0 : cumulative_length_.back();
  }

  double update(const Eigen::Vector3d & tcp_position)
  {
    if (points_.size() < 2 || total_length_ <= 1e-9) {
      return 1.0;
    }

    // Restrict the closest-point search to a forward window. A heart is a
    // closed curve, so a global search near its start could otherwise jump to
    // the final segment and turn the whole outline blue immediately.
    const std::size_t first_segment = cursor_ > 0 ? cursor_ - 1 : 0;
    const std::size_t last_segment = std::min(
      points_.size() - 2, cursor_ + static_cast<std::size_t>(12));
    double best_distance = std::numeric_limits<double>::infinity();
    double best_length = completed_length_;
    std::size_t best_segment = cursor_;
    for (std::size_t index = first_segment; index <= last_segment; ++index) {
      const Eigen::Vector3d segment = points_[index + 1] - points_[index];
      const double squared_length = segment.squaredNorm();
      const double ratio = squared_length > 1e-12 ? std::clamp(
        (tcp_position - points_[index]).dot(segment) / squared_length, 0.0, 1.0) : 0.0;
      const Eigen::Vector3d projected = points_[index] + ratio * segment;
      const double distance = (tcp_position - projected).squaredNorm();
      const double candidate_length =
        cumulative_length_[index] + ratio * segment_length_[index];
      if (candidate_length + 1e-6 < completed_length_) {
        continue;
      }
      if (distance < best_distance) {
        best_distance = distance;
        best_length = candidate_length;
        best_segment = index;
        projected_position_ = projected;
        projected_segment_ = index;
        projected_ratio_ = ratio;
      }
    }
    completed_length_ = std::max(completed_length_, best_length);
    cursor_ = std::max(cursor_, best_segment);
    return std::clamp(completed_length_ / total_length_, 0.0, 1.0);
  }

  const Eigen::Vector3d & projectedPosition() const
  {
    return projected_position_;
  }

  std::size_t projectedSegment() const
  {
    return projected_segment_;
  }

  double projectedRatio() const
  {
    return projected_ratio_;
  }

private:
  std::vector<Eigen::Vector3d> points_;
  std::vector<double> cumulative_length_;
  std::vector<double> segment_length_;
  double total_length_{0.0};
  double completed_length_{0.0};
  std::size_t cursor_{0};
  Eigen::Vector3d projected_position_{Eigen::Vector3d::Zero()};
  std::size_t projected_segment_{0};
  double projected_ratio_{0.0};
};

constexpr double kPi = 3.14159265358979323846;

Shape2 heartShape(int point_count)
{
  Stroke2 raw;
  raw.reserve(static_cast<std::size_t>(point_count + 1));
  for (int index = 0; index <= point_count; ++index) {
    const double t = 2.0 * kPi * static_cast<double>(index) / point_count;
    const double x = 16.0 * std::pow(std::sin(t), 3);
    const double y =
      13.0 * std::cos(t) - 5.0 * std::cos(2.0 * t) -
      2.0 * std::cos(3.0 * t) - std::cos(4.0 * t);
    raw.emplace_back(x, y);
  }

  const auto [min_x, max_x] = std::minmax_element(
    raw.begin(), raw.end(), [](const Point2 & lhs, const Point2 & rhs) {
      return lhs.first < rhs.first;
    });
  const auto [min_y, max_y] = std::minmax_element(
    raw.begin(), raw.end(), [](const Point2 & lhs, const Point2 & rhs) {
      return lhs.second < rhs.second;
    });
  const double x_mid = (min_x->first + max_x->first) * 0.5;
  const double y_mid = (min_y->second + max_y->second) * 0.5;
  const double x_span = max_x->first - min_x->first;
  const double y_span = max_y->second - min_y->second;
  for (auto & point : raw) {
    point.first = (point.first - x_mid) / x_span;
    point.second = (point.second - y_mid) / y_span;
  }
  return {raw};
}

#if 1  // Ordered single-line strokes used by CENTERLINE mode.
Stroke2 ellipticArc(
  double center_x, double center_y, double radius_x, double radius_y,
  double start_angle, double end_angle, int segments = 32)
{
  segments = std::max(segments, 32);
  Stroke2 stroke;
  stroke.reserve(static_cast<std::size_t>(segments + 1));
  for (int index = 0; index <= segments; ++index) {
    const double ratio = static_cast<double>(index) / segments;
    const double angle = start_angle + ratio * (end_angle - start_angle);
    stroke.emplace_back(
      center_x + radius_x * std::cos(angle),
      center_y + radius_y * std::sin(angle));
  }
  return stroke;
}

void appendStroke(Stroke2 & target, const Stroke2 & source);

Stroke2 roundedRectangleGlyph()
{
  Stroke2 stroke{{0.25, 0.5}, {0.75, 0.5}};
  appendStroke(stroke, ellipticArc(0.75, 0.25, 0.25, 0.25, kPi / 2, 0, 6));
  stroke.emplace_back(1.0, -0.25);
  appendStroke(stroke, ellipticArc(0.75, -0.25, 0.25, 0.25, 0, -kPi / 2, 6));
  stroke.emplace_back(0.25, -0.5);
  appendStroke(stroke, ellipticArc(0.25, -0.25, 0.25, 0.25, -kPi / 2, -kPi, 6));
  stroke.emplace_back(0.0, 0.25);
  appendStroke(stroke, ellipticArc(0.25, 0.25, 0.25, 0.25, kPi, kPi / 2, 6));
  return stroke;
}

void appendStroke(Stroke2 & target, const Stroke2 & source)
{
  if (source.empty()) {
    return;
  }
  const std::size_t first = target.empty() ? 0 : 1;
  target.insert(target.end(), source.begin() + static_cast<std::ptrdiff_t>(first), source.end());
}

void appendCubic(
  Stroke2 & stroke, const Point2 & start, const Point2 & control1,
  const Point2 & control2, const Point2 & end, int segments = 24)
{
  segments = std::max(segments, 24);
  if (stroke.empty()) {
    stroke.push_back(start);
  }
  for (int index = 1; index <= segments; ++index) {
    const double t = static_cast<double>(index) / segments;
    const double one_minus_t = 1.0 - t;
    const double x =
      one_minus_t * one_minus_t * one_minus_t * start.first +
      3.0 * one_minus_t * one_minus_t * t * control1.first +
      3.0 * one_minus_t * t * t * control2.first +
      t * t * t * end.first;
    const double y =
      one_minus_t * one_minus_t * one_minus_t * start.second +
      3.0 * one_minus_t * one_minus_t * t * control1.second +
      3.0 * one_minus_t * t * t * control2.second +
      t * t * t * end.second;
    stroke.emplace_back(x, y);
  }
}

Shape2 letterGlyph(char letter)
{
  switch (letter) {
    case 'A': return {{{0, -0.5}, {0.5, 0.5}, {1, -0.5}}, {{0.25, 0}, {0.75, 0}}};
    case 'B': {
        Stroke2 stroke{{0, -0.5}, {0, 0.5}};
        appendStroke(stroke, ellipticArc(0, 0.25, 0.9, 0.25, kPi / 2, -kPi / 2));
        appendStroke(stroke, ellipticArc(0, -0.25, 0.95, 0.25, kPi / 2, -kPi / 2));
        return {stroke};
      }
    case 'C': return {ellipticArc(0.5, 0, 0.5, 0.5, kPi / 4, 7 * kPi / 4, 24)};
    case 'D': {
        Stroke2 stroke{{0, -0.5}, {0, 0.5}};
        appendStroke(stroke, ellipticArc(0, 0, 1.0, 0.5, kPi / 2, -kPi / 2, 24));
        return {stroke};
      }
    case 'E': return {{{1, 0.5}, {0, 0.5}, {0, -0.5}, {1, -0.5}}, {{0, 0}, {0.75, 0}}};
    case 'F': return {{{0, -0.5}, {0, 0.5}, {1, 0.5}}, {{0, 0}, {0.75, 0}}};
    case 'G': {
        auto curve = ellipticArc(0.5, 0, 0.5, 0.5, kPi / 4, 7 * kPi / 4, 24);
        curve.emplace_back(1, 0);
        curve.emplace_back(0.55, 0);
        return {curve};
      }
    case 'H': return {{{0, -0.5}, {0, 0.5}}, {{1, -0.5}, {1, 0.5}}, {{0, 0}, {1, 0}}};
    case 'I': return {{{0, 0.5}, {1, 0.5}}, {{0.5, 0.5}, {0.5, -0.5}},
        {{0, -0.5}, {1, -0.5}}};
    case 'J': {
        Stroke2 stroke{{0, 0.5}, {1, 0.5}, {1, -0.2}};
        appendCubic(stroke, {1, -0.2}, {1, -0.45}, {0.75, -0.5}, {0.5, -0.5});
        appendCubic(stroke, {0.5, -0.5}, {0.2, -0.5}, {0, -0.4}, {0, -0.2});
        return {stroke};
      }
    case 'K': return {{{0, -0.5}, {0, 0.5}}, {{1, 0.5}, {0, -0.05}, {1, -0.5}}};
    case 'L': return {{{0, 0.5}, {0, -0.5}, {1, -0.5}}};
    case 'M': return {{{0, -0.5}, {0, 0.5}, {0.5, -0.4}, {1, 0.5}, {1, -0.5}}};
    case 'N': return {{{0, -0.5}, {0, 0.5}, {1, -0.5}, {1, 0.5}}};
    case 'O': return {roundedRectangleGlyph()};
    case 'P': {
        Stroke2 stroke{{0, -0.5}, {0, 0.5}};
        appendStroke(stroke, ellipticArc(0, 0.25, 1.0, 0.25, kPi / 2, -kPi / 2, 20));
        return {stroke};
      }
    case 'Q': return {roundedRectangleGlyph(), {{0.6, -0.2}, {1, -0.55}}};
    case 'R': {
        Stroke2 stroke{{0, -0.5}, {0, 0.5}};
        appendStroke(stroke, ellipticArc(0, 0.25, 1.0, 0.25, kPi / 2, -kPi / 2, 20));
        return {stroke, {{0.55, 0}, {1, -0.5}}};
      }
    case 'S': {
        Stroke2 stroke;
        appendCubic(stroke, {1, 0.4}, {0.8, 0.55}, {0.15, 0.55}, {0.05, 0.25}, 10);
        appendCubic(stroke, {0.05, 0.25}, {-0.05, 0}, {0.25, 0}, {0.5, 0}, 8);
        appendCubic(stroke, {0.5, 0}, {0.8, 0}, {1.05, 0}, {0.95, -0.25}, 8);
        appendCubic(stroke, {0.95, -0.25}, {0.85, -0.55}, {0.2, -0.55}, {0, -0.4}, 10);
        return {stroke};
      }
    case 'T': return {{{0, 0.5}, {1, 0.5}}, {{0.5, 0.5}, {0.5, -0.5}}};
    case 'U': {
        Stroke2 stroke{{0, 0.5}, {0, -0.2}};
        appendStroke(stroke, ellipticArc(0.5, -0.2, 0.5, 0.3, kPi, 2 * kPi, 20));
        stroke.emplace_back(1, 0.5);
        return {stroke};
      }
    case 'V': return {{{0, 0.5}, {0.5, -0.5}, {1, 0.5}}};
    case 'W': return {{{0, 0.5}, {0.2, -0.5}, {0.5, 0}, {0.8, -0.5}, {1, 0.5}}};
    case 'X': return {{{0, 0.5}, {1, -0.5}}, {{1, 0.5}, {0, -0.5}}};
    case 'Y': return {{{0, 0.5}, {0.5, 0}, {1, 0.5}}, {{0.5, 0}, {0.5, -0.5}}};
    case 'Z': return {{{0, 0.5}, {1, 0.5}, {0, -0.5}, {1, -0.5}}};
    default: return {};
  }
}

Shape2 lowercaseGlyph(char letter)
{
  const auto loop = [] {
      return ellipticArc(0.5, -0.08, 0.4, 0.28, kPi / 2, kPi / 2 - 2 * kPi, 48);
    };
  const auto open_loop = [] {
      return ellipticArc(0.5, -0.08, 0.4, 0.28, kPi / 4, 7 * kPi / 4, 20);
    };
  const auto right_loop = [] {
      return ellipticArc(0.5, -0.08, 0.4, 0.28, kPi, -kPi, 48);
    };

  switch (letter) {
    // Stroke 1: top start, one clockwise closed ellipse. Stroke 2: a separate
    // straight downstroke on its right, matching standard single-line writing.
    case 'a': return {loop(), {{0.9, 0.2}, {0.9, -0.36}}};
    case 'b': return {{{0.1, 0.5}, {0.1, -0.36}}, right_loop()};
    case 'c': return {open_loop()};
    case 'd': return {loop(), {{0.9, 0.5}, {0.9, -0.36}}};
    case 'e': {
        // Narrow, regular printed e: a short middle bar followed by one clean
        // outer arc. The upper counter is closed and the lower-right stays open.
        Stroke2 outer = ellipticArc(
          0.5, -0.07, 0.3, 0.29, 0.0, 7.0 * kPi / 4.0, 48);
        return {{{0.2, -0.07}, {0.8, -0.07}}, outer};
      }
    case 'f': {
        // The short top bar and perfectly straight stem are one continuous
        // first stroke. The shorter middle bar is the second stroke.
        return {{{0.68, 0.5}, {0.4, 0.5}, {0.4, -0.36}},
          {{0.2, 0.12}, {0.62, 0.12}}};
      }
    case 'g': {
        // A narrow regular upper bowl and a distinct lower descender. Stroke 1
        // omits the right joining arc; stroke 2 supplies it exactly once and
        // continues into the closed-looking lower hook without retracing.
        constexpr double center_y = -0.06;
        constexpr double radius_x = 0.3;
        constexpr double radius_y = 0.28;

        Stroke2 body = ellipticArc(
          0.5, center_y, radius_x, radius_y,
          -kPi / 3.0, -5.0 * kPi / 3.0, 48);

        Stroke2 hook = ellipticArc(
          0.5, center_y, radius_x, radius_y,
          kPi / 3.0, -kPi / 3.0, 32);
        const Point2 arc_end = hook.back();
        appendCubic(
          hook, arc_end, {0.79, -0.34}, {0.8, -0.52}, {0.64, -0.56}, 32);
        appendCubic(
          hook, {0.64, -0.56}, {0.51, -0.61}, {0.29, -0.57}, {0.22, -0.43}, 32);
        return {body, hook};
      }
    case 'h': {
        // Straight ascender plus a compact shoulder; avoid the former round n.
        Stroke2 arch;
        appendCubic(arch, {0.28, 0.12}, {0.38, 0.23}, {0.67, 0.23}, {0.72, 0.07}, 28);
        arch.emplace_back(0.72, -0.36);
        return {{{0.28, 0.5}, {0.28, -0.36}}, arch};
      }
    case 'i': return {{{0.5, 0.2}, {0.5, -0.36}}, {{0.5, 0.4}, {0.5, 0.46}}};
    case 'j': {
        Stroke2 hook{{0.62, 0.2}, {0.62, -0.3}};
        appendCubic(hook, {0.62, -0.3}, {0.6, -0.43}, {0.34, -0.46}, {0.24, -0.34}, 28);
        return {hook, {{0.62, 0.4}, {0.62, 0.46}}};
      }
    case 'k': return {
        {{0.28, 0.5}, {0.28, -0.36}},
        {{0.75, 0.2}, {0.28, -0.05}, {0.77, -0.36}}};
    case 'l': return {{{0.5, 0.5}, {0.5, -0.36}}};
    case 'm': {
        // Three non-overlapping straight strokes form two crisp shoulders.
        return {{{0.18, 0.2}, {0.18, -0.36}},
          {{0.18, 0.2}, {0.34, 0.2}, {0.45, 0.04}, {0.45, -0.36}},
          {{0.45, 0.2}, {0.61, 0.2}, {0.72, 0.04}, {0.72, -0.36}}};
      }
    case 'n': {
        return {{{0.2, 0.2}, {0.2, -0.36}},
          {{0.2, 0.2}, {0.42, 0.2}, {0.7, 0.02}, {0.7, -0.36}}};
      }
    case 'o': return {loop()};
    case 'p': {
        Stroke2 stem{{0.1, 0.2}, {0.1, -0.5}};
        return {stem, right_loop()};
      }
    case 'q': return {loop(), {{0.9, 0.2}, {0.9, -0.5}}};
    case 'r': {
        Stroke2 shoulder;
        appendCubic(shoulder, {0.12, 0.08}, {0.28, 0.25}, {0.65, 0.25}, {0.8, 0.08});
        return {{{0.12, 0.2}, {0.12, -0.36}}, shoulder};
      }
    case 's': {
        Stroke2 stroke;
        appendCubic(stroke, {0.86, 0.14}, {0.68, 0.26}, {0.18, 0.25}, {0.12, 0.08}, 8);
        appendCubic(stroke, {0.12, 0.08}, {0.05, -0.08}, {0.85, -0.05}, {0.88, -0.22}, 8);
        appendCubic(stroke, {0.88, -0.22}, {0.82, -0.42}, {0.25, -0.43}, {0.08, -0.3}, 8);
        return {stroke};
      }
    case 't': return {{{0.5, 0.48}, {0.5, -0.25}, {0.65, -0.36}, {0.85, -0.3}},
        {{0.18, 0.15}, {0.82, 0.15}}};
    case 'u': {
        Stroke2 stroke{{0.1, 0.2}, {0.1, -0.18}};
        appendCubic(stroke, {0.1, -0.18}, {0.1, -0.43}, {0.82, -0.43}, {0.88, -0.18});
        stroke.emplace_back(0.88, 0.2);
        return {stroke};
      }
    case 'v': return {{{0.05, 0.2}, {0.5, -0.36}, {0.95, 0.2}}};
    case 'w': return {{{0.02, 0.2}, {0.24, -0.36}, {0.5, 0.05}, {0.76, -0.36}, {0.98, 0.2}}};
    case 'x': return {{{0.08, 0.2}, {0.92, -0.36}}, {{0.92, 0.2}, {0.08, -0.36}}};
    case 'y': return {{{0.05, 0.2}, {0.5, -0.3}, {0.95, 0.2}}, {{0.5, -0.3}, {0.32, -0.5}}};
    case 'z': return {{{0.08, 0.2}, {0.92, 0.2}, {0.08, -0.36}, {0.92, -0.36}}};
    default: return {};
  }
}

Shape2 textShape(
  const std::string & input,
  std::vector<TextStrokeLabel> * stroke_labels = nullptr)
{
  if (input.empty() || input.size() > 12) {
    throw std::invalid_argument("enter 1 to 12 English letters/spaces");
  }
  constexpr double glyph_width = 1.0;
  constexpr double gap = 0.18;
  const double total_width = input.size() * glyph_width + (input.size() - 1) * gap;
  Shape2 result;
  double cursor = 0.0;
  for (const unsigned char raw : input) {
    if (raw == ' ') {
      cursor += glyph_width + gap;
      continue;
    }
    auto glyph = std::islower(raw) ?
      lowercaseGlyph(static_cast<char>(raw)) : letterGlyph(static_cast<char>(raw));
    if (glyph.empty()) {
      throw std::invalid_argument("only English letters and spaces are supported");
    }
    for (std::size_t stroke_index = 0; stroke_index < glyph.size(); ++stroke_index) {
      auto stroke = std::move(glyph[stroke_index]);
      for (auto & point : stroke) {
        point.first = (cursor + point.first) / total_width - 0.5;
      }
      result.push_back(std::move(stroke));
      if (stroke_labels) {
        stroke_labels->push_back(
            {
              static_cast<char>(raw), stroke_index + 1});
      }
    }
    cursor += glyph_width + gap;
  }
  if (result.empty() || result.size() > static_cast<std::size_t>(kMaximumStrokeMarkers)) {
    throw std::invalid_argument("text has too many strokes");
  }
  return result;
}

Shape2 alphabetInspectionShape()
{
  constexpr double glyph_width = 1.0;
  constexpr double gap = 0.22;
  constexpr double row_scale = 0.30;
  constexpr double upper_row_y = 0.22;
  constexpr double lower_row_y = -0.22;
  const std::string uppercase = "ABCDEFGHIJKLMNOPQRSTUVWXYZ";
  const std::string lowercase = "abcdefghijklmnopqrstuvwxyz";
  const double total_width =
    uppercase.size() * glyph_width + (uppercase.size() - 1) * gap;
  Shape2 result;

  const auto append_row = [&](const std::string & letters, double row_y) {
      double cursor = 0.0;
      for (const unsigned char raw : letters) {
        auto glyph = std::islower(raw) ?
          lowercaseGlyph(static_cast<char>(raw)) : letterGlyph(static_cast<char>(raw));
        for (auto stroke : glyph) {
          for (auto & point : stroke) {
            point.first = (cursor + point.first) / total_width - 0.5;
            point.second = row_y + row_scale * point.second;
          }
          result.push_back(std::move(stroke));
        }
        cursor += glyph_width + gap;
      }
    };
  append_row(uppercase, upper_row_y);
  append_row(lowercase, lower_row_y);
  if (result.empty() || result.size() > static_cast<std::size_t>(kMaximumStrokeMarkers)) {
    throw std::runtime_error("alphabet inspection sheet has too many strokes");
  }
  return result;
}
#endif

#if 1  // Standard DejaVu Sans outlines extracted through FreeType.
struct FontOutlineContext
{
  Shape2 strokes;
  Stroke2 current;
  double offset_x{0.0};
};

void finishFontContour(FontOutlineContext & context)
{
  if (context.current.size() >= 2) {
    if (context.current.front() != context.current.back()) {
      context.current.push_back(context.current.front());
    }
    context.strokes.push_back(std::move(context.current));
  }
  context.current.clear();
}

int fontMoveTo(const FT_Vector * to, void * user)
{
  auto & context = *static_cast<FontOutlineContext *>(user);
  finishFontContour(context);
  context.current.emplace_back(context.offset_x + to->x, to->y);
  return 0;
}

int fontLineTo(const FT_Vector * to, void * user)
{
  auto & context = *static_cast<FontOutlineContext *>(user);
  context.current.emplace_back(context.offset_x + to->x, to->y);
  return 0;
}

int fontConicTo(const FT_Vector * control, const FT_Vector * to, void * user)
{
  auto & context = *static_cast<FontOutlineContext *>(user);
  const Point2 start = context.current.back();
  const Point2 control_point(context.offset_x + control->x, control->y);
  const Point2 end(context.offset_x + to->x, to->y);
  constexpr int segments = 20;
  for (int index = 1; index <= segments; ++index) {
    const double t = static_cast<double>(index) / segments;
    const double u = 1.0 - t;
    context.current.emplace_back(
      u * u * start.first + 2.0 * u * t * control_point.first + t * t * end.first,
      u * u * start.second + 2.0 * u * t * control_point.second + t * t * end.second);
  }
  return 0;
}

int fontCubicTo(
  const FT_Vector * control1, const FT_Vector * control2,
  const FT_Vector * to, void * user)
{
  auto & context = *static_cast<FontOutlineContext *>(user);
  const Point2 start = context.current.back();
  const Point2 first(context.offset_x + control1->x, control1->y);
  const Point2 second(context.offset_x + control2->x, control2->y);
  const Point2 end(context.offset_x + to->x, to->y);
  constexpr int segments = 24;
  for (int index = 1; index <= segments; ++index) {
    const double t = static_cast<double>(index) / segments;
    const double u = 1.0 - t;
    context.current.emplace_back(
      u * u * u * start.first + 3.0 * u * u * t * first.first +
      3.0 * u * t * t * second.first + t * t * t * end.first,
      u * u * u * start.second + 3.0 * u * u * t * first.second +
      3.0 * u * t * t * second.second + t * t * t * end.second);
  }
  return 0;
}

Shape2 trueTypeTextShape(const std::string & input, const std::string & font_path)
{
  if (input.empty() || input.size() > 12) {
    throw std::invalid_argument("enter 1 to 12 English letters/spaces");
  }
  for (const unsigned char character : input) {
    if (character != ' ' && !std::isalpha(character)) {
      throw std::invalid_argument("only English letters and spaces are supported");
    }
  }

  FT_Library library = nullptr;
  if (FT_Init_FreeType(&library) != 0) {
    throw std::runtime_error("failed to initialize FreeType");
  }
  FT_Face face = nullptr;
  if (FT_New_Face(library, font_path.c_str(), 0, &face) != 0) {
    FT_Done_FreeType(library);
    throw std::runtime_error("failed to load font: " + font_path);
  }

  FontOutlineContext context;
  double pen_x = 0.0;
  FT_Outline_Funcs functions{};
  functions.move_to = fontMoveTo;
  functions.line_to = fontLineTo;
  functions.conic_to = fontConicTo;
  functions.cubic_to = fontCubicTo;
  functions.shift = 0;
  functions.delta = 0;

  bool failed = false;
  for (const unsigned char character : input) {
    if (FT_Load_Char(face, character, FT_LOAD_NO_SCALE | FT_LOAD_NO_BITMAP) != 0) {
      failed = true;
      break;
    }
    context.offset_x = pen_x;
    if (face->glyph->format == FT_GLYPH_FORMAT_OUTLINE) {
      if (FT_Outline_Decompose(&face->glyph->outline, &functions, &context) != 0) {
        failed = true;
        break;
      }
      finishFontContour(context);
    }
    // With FT_LOAD_NO_SCALE, horiAdvance is consistently expressed in font
    // units and preserves the font's designed spacing between glyphs.
    pen_x += face->glyph->metrics.horiAdvance;
  }

  double cap_height = 0.0;
  if (FT_Load_Char(face, 'H', FT_LOAD_NO_SCALE | FT_LOAD_NO_BITMAP) == 0) {
    FT_BBox box;
    FT_Outline_Get_CBox(&face->glyph->outline, &box);
    cap_height = static_cast<double>(box.yMax);
  }
  FT_Done_Face(face);
  FT_Done_FreeType(library);
  if (failed || context.strokes.empty() || cap_height <= 0.0) {
    throw std::runtime_error("failed to extract TrueType letter outlines");
  }

  double min_x = std::numeric_limits<double>::infinity();
  double max_x = -std::numeric_limits<double>::infinity();
  for (const auto & stroke : context.strokes) {
    for (const auto & point : stroke) {
      min_x = std::min(min_x, point.first);
      max_x = std::max(max_x, point.first);
    }
  }
  const double width = max_x - min_x;
  if (width <= 1e-9) {
    throw std::runtime_error("font outline has zero width");
  }
  for (auto & stroke : context.strokes) {
    for (auto & point : stroke) {
      point.first = (point.first - min_x) / width - 0.5;
      point.second = point.second / cap_height - 0.5;
    }
  }
  return context.strokes;
}

SolidText filledTextShape(const Shape2 & contours, double physical_width, double physical_height)
{
  if (contours.empty() || physical_width <= 0.0 || physical_height <= 0.0) {
    throw std::invalid_argument("cannot fill empty text contours");
  }

  double minimum_y = std::numeric_limits<double>::infinity();
  double maximum_y = -std::numeric_limits<double>::infinity();
  for (const auto & contour : contours) {
    for (const auto & point : contour) {
      minimum_y = std::min(minimum_y, point.second);
      maximum_y = std::max(maximum_y, point.second);
    }
  }
  if (!(maximum_y > minimum_y)) {
    throw std::runtime_error("font contours have zero height");
  }

  // A 0.12 mm row height is below a visible pixel at normal RViz viewing
  // distances, so curved DejaVu Sans edges remain smooth. Short horizontal
  // cells let the physical TCP progressively recolor only the touched area.
  constexpr double target_row_height = 0.00012;
  constexpr double target_cell_width = 0.00050;
  const int row_count = std::max(
    1, static_cast<int>(std::ceil(
      (maximum_y - minimum_y) * physical_height / target_row_height)));
  const double row_height = (maximum_y - minimum_y) / row_count;
  const double maximum_cell_width = target_cell_width / physical_width;

  SolidText result;
  std::vector<double> intersections;
  for (int row = 0; row < row_count; ++row) {
    const double bottom = minimum_y + row * row_height;
    const double top = bottom + row_height;
    const double scan_y = 0.5 * (bottom + top);
    intersections.clear();
    for (const auto & contour : contours) {
      for (std::size_t index = 1; index < contour.size(); ++index) {
        const auto & first = contour[index - 1];
        const auto & second = contour[index];
        // Half-open edge test avoids counting a contour vertex twice.
        if (!((first.second <= scan_y && second.second > scan_y) ||
          (second.second <= scan_y && first.second > scan_y)))
        {
          continue;
        }
        const double ratio =
          (scan_y - first.second) / (second.second - first.second);
        intersections.push_back(first.first + ratio * (second.first - first.first));
      }
    }
    std::sort(intersections.begin(), intersections.end());
    // TrueType contours use non-zero winding, but DejaVu Sans contours do not
    // self-intersect; even/odd scanline pairs correctly preserve counters in
    // letters such as a, b, d, e, o, p and q.
    for (std::size_t index = 1; index < intersections.size(); index += 2) {
      const double left = intersections[index - 1];
      const double right = intersections[index];
      if (right - left <= 1e-9) {
        continue;
      }
      const int column_count = std::max(
        1, static_cast<int>(std::ceil((right - left) / maximum_cell_width)));
      const double cell_width = (right - left) / column_count;
      for (int column = 0; column < column_count; ++column) {
        const double cell_left = left + column * cell_width;
        const double cell_right = cell_left + cell_width;
        result.push_back(
          {{
            Point2{cell_left, bottom}, Point2{cell_right, bottom},
            Point2{cell_right, top}, Point2{cell_left, top}},
            Point2{0.5 * (cell_left + cell_right), scan_y}});
      }
    }
  }
  if (result.empty()) {
    throw std::runtime_error("failed to rasterize filled TrueType text");
  }
  return result;
}

Shape2 filledTextMotionShape(
  const Shape2 & contours, double physical_height, double brush_radius)
{
  if (contours.empty() || physical_height <= 0.0 || brush_radius <= 0.0) {
    throw std::invalid_argument("cannot create a filled text motion path");
  }

  double minimum_y = std::numeric_limits<double>::infinity();
  double maximum_y = -std::numeric_limits<double>::infinity();
  for (const auto & contour : contours) {
    for (const auto & point : contour) {
      minimum_y = std::min(minimum_y, point.second);
      maximum_y = std::max(maximum_y, point.second);
    }
  }
  const double physical_span = (maximum_y - minimum_y) * physical_height;
  if (physical_span <= 0.0) {
    throw std::runtime_error("font contours have zero height");
  }

  // Adjacent passes overlap their visual brush footprints. This makes the TCP
  // sweep through the glyph interior instead of tracing its two boundaries.
  const int row_count = std::max(
    1, static_cast<int>(std::ceil(physical_span / (brush_radius * 1.35))));
  const double row_height = (maximum_y - minimum_y) / row_count;
  Shape2 result;
  std::vector<std::pair<double, double>> intervals;
  std::vector<double> intersections;
  for (int row = 0; row < row_count; ++row) {
    const double scan_y = minimum_y + (static_cast<double>(row) + 0.5) * row_height;
    intersections.clear();
    for (const auto & contour : contours) {
      for (std::size_t index = 1; index < contour.size(); ++index) {
        const auto & first = contour[index - 1];
        const auto & second = contour[index];
        if (!((first.second <= scan_y && second.second > scan_y) ||
          (second.second <= scan_y && first.second > scan_y)))
        {
          continue;
        }
        const double ratio =
          (scan_y - first.second) / (second.second - first.second);
        intersections.push_back(first.first + ratio * (second.first - first.first));
      }
    }
    std::sort(intersections.begin(), intersections.end());
    intervals.clear();
    for (std::size_t index = 1; index < intersections.size(); index += 2) {
      if (intersections[index] - intersections[index - 1] > 1e-9) {
        intervals.emplace_back(intersections[index - 1], intersections[index]);
      }
    }

    // Alternate both interval order and travel direction to reduce pen-up
    // repositioning while never drawing across a letter hole or between glyphs.
    if (row % 2 == 0) {
      for (const auto & interval : intervals) {
        result.push_back(
            {
              Point2{interval.first, scan_y}, Point2{interval.second, scan_y}});
      }
    } else {
      for (auto interval = intervals.rbegin(); interval != intervals.rend(); ++interval) {
        result.push_back(
            {
              Point2{interval->second, scan_y}, Point2{interval->first, scan_y}});
      }
    }
  }
  if (result.empty()) {
    throw std::runtime_error("failed to create filled text motion paths");
  }
  return result;
}
#endif

#if 0  // Polygonal Hershey fallback; not used for standard keyboard-style text.
const char * hersheyGlyph(char character)
{
  // OpenCV Hershey Simplex centerline glyphs (BSD-3-Clause), A-Z then a-z.
  static const char * uppercase[] = {
    "MWRMNV RMVV PSTS", "MWOMOV OMSMUNUPSQ OQSQURUUSVOV",
    "MXVNTMRMPNOPOSPURVTVVU", "MWOMOV OMRMTNUPUSTURVOV",
    "MWOMOV OMUM OQSQ OVUV", "MVOMOV OMUM OQSQ",
    "MXVNTMRMPNOPOSPURVTVVUVR SRVR", "MWOMOV UMUV OQUQ", "PTRMRV",
    "NUSMSTRVPVOTOS", "MWOMOV UMOS QQUV", "MVOMOV OVUV",
    "LXNMNV NMRV VMRV VMVV", "MWOMOV OMUV UMUV",
    "MXRMPNOPOSPURVSVUUVSVPUNSMRM", "MWOMOV OMSMUNUQSROR",
    "MXRMPNOPOSPURVSVUUVSVPUNSMRM STVW", "MWOMOV OMSMUNUQSROR RRUV",
    "MWUNSMQMONOOPPTRUSUUSVQVOU", "MWRMRV NMVM", "MXOMOSPURVSVUUVSVM",
    "MWNMRV VMRV", "LXNMPV RMPV RMTV VMTV", "MWOMUV UMOV",
    "MWNMRQRV VMRQ", "MWUMOV OMUM OVUV"
  };
  static const char * lowercase[] = {
    "NWQPTPUQUV URQSPTPUQVSVUU", "MWOMOV OSPURVTUUSTQRPPQOS",
    "MWUQSPRPPQOSPURVSVUU", "MWUMUV USTQRPPQOSPURVTUUS",
    "MWOSUSTQRPPQOSPURVTV", "NVUNTMSMRNRV PPTP",
    "MWUPUVTXRYPY USTQRPPQOSPURVTUUS", "MWOMOV OSPQRPTQUSUV",
    "PTRLQMRNSMRL RPRV", "PUSLRMSNTMSL SPSXRYQYPX", "NWPMPV UPPT RSUV",
    "PTRMRV", "KYMPMV MSNQOPPPQQRSRV RSSQTPUPVQWSWV", "MWOPOV OSPQRPTQUSUV",
    "MWRPPQOSPURVTUUSTQRP", "MWOPOY OSPURVTUUSTQRPPQOS",
    "MWUPUY USTQRPPQOSPURVTUUS", "NVPPPV PSQQSPTP",
    "NWUQTPQPPQPRQSTSUTUUTVQVPU", "NVRMRUSVTVUU PPTP",
    "MWUPUV OPOSPURVTUUS", "NVOPRV UPRV", "LXNPPV RPPV RPTV VPTV",
    "MWOPUV UPOV", "MWOPRV UPRVQXPYOY", "MWOPUPOVUV"
  };
  if (character >= 'A' && character <= 'Z') {
    return uppercase[character - 'A'];
  }
  if (character >= 'a' && character <= 'z') {
    return lowercase[character - 'a'];
  }
  return nullptr;
}

Shape2 hersheyTextShape(const std::string & input)
{
  if (input.empty() || input.size() > 12) {
    throw std::invalid_argument("enter 1 to 12 English letters/spaces");
  }

  Shape2 result;
  double pen_x = 0.0;
  for (const char character : input) {
    if (character == ' ') {
      pen_x += 8.0;
      continue;
    }
    const char * glyph = hersheyGlyph(character);
    if (!glyph || !glyph[0] || !glyph[1]) {
      throw std::invalid_argument("only English letters and spaces are supported");
    }
    const double left = glyph[0] - 'R';
    const double right = glyph[1] - 'R';
    const char * cursor = glyph + 2;
    Stroke2 stroke;
    while (*cursor) {
      if (*cursor == ' ') {
        if (stroke.size() >= 2) {
          result.push_back(std::move(stroke));
          stroke.clear();
        }
        ++cursor;
        continue;
      }
      if (!cursor[1]) {
        break;
      }
      const double x = cursor[0] - 'R';
      const double y = cursor[1] - 'R';
      stroke.emplace_back(pen_x + x - left, -y);
      cursor += 2;
    }
    if (stroke.size() >= 2) {
      result.push_back(std::move(stroke));
    }
    pen_x += right - left + 2.0;
  }
  if (result.empty() || result.size() > static_cast<std::size_t>(kMaximumStrokeMarkers)) {
    throw std::invalid_argument("text has no drawable strokes or is too complex");
  }

  double min_x = std::numeric_limits<double>::infinity();
  double max_x = -std::numeric_limits<double>::infinity();
  for (const auto & stroke : result) {
    for (const auto & point : stroke) {
      min_x = std::min(min_x, point.first);
      max_x = std::max(max_x, point.first);
    }
  }
  const double width = max_x - min_x;
  if (width <= 1e-9) {
    throw std::runtime_error("Hershey text has zero width");
  }
  for (auto & stroke : result) {
    for (auto & point : stroke) {
      point.first = (point.first - min_x) / width - 0.5;
      point.second /= 9.0;
    }
  }
  return result;
}
#endif

DrawingFrame drawingFrame(
  const geometry_msgs::msg::Pose & center,
  const std::string & drawing_plane)
{
  if (drawing_plane == "horizontal") {
    return {
      Eigen::Vector3d::UnitX(),
      Eigen::Vector3d::UnitY(),
      Eigen::Vector3d::UnitZ(),
    };
  }
  if (drawing_plane != "front") {
    throw std::invalid_argument("drawing_plane must be 'front' or 'horizontal'");
  }

  Eigen::Vector3d radial(center.position.x, center.position.y, 0.0);
  if (radial.norm() < 1e-6) {
    throw std::runtime_error("cannot construct a front-facing plane at the base origin");
  }
  radial.normalize();
  // Keep text readable from the robot-facing side of the canvas. The lift
  // vector points back toward the robot.
  return {
    Eigen::Vector3d(-radial.y(), radial.x(), 0.0),
    Eigen::Vector3d::UnitZ(),
    -radial,
  };
}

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

void publishTouchedStroke(
  const rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr & publisher,
  const rclcpp::Node::SharedPtr & node,
  const std::string & frame_id,
  std::size_t stroke_index,
  const std::vector<geometry_msgs::msg::Pose> & waypoints,
  const std::vector<double> & touched_fraction,
  double line_width)
{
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
  const auto point_from_pose = [](const geometry_msgs::msg::Pose & pose) {
      geometry_msgs::msg::Point point;
      point.x = pose.position.x;
      point.y = pose.position.y;
      point.z = pose.position.z;
      return point;
    };

  visualization_msgs::msg::Marker marker;
  marker.header.frame_id = frame_id;
  marker.header.stamp = node->now();
  marker.ns = "wit_drawing_target";
  marker.id = kTargetMarkerBaseId + static_cast<int>(stroke_index);
  marker.pose.orientation.w = 1.0;
  marker.lifetime = rclcpp::Duration::from_seconds(0.0);
  marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
  marker.action = visualization_msgs::msg::Marker::ADD;
  marker.scale.x = line_width;
  marker.color.a = 1.0F;
  const auto append = [&marker](
    const geometry_msgs::msg::Point & point,
    const std_msgs::msg::ColorRGBA & point_color)
    {
      marker.points.push_back(point);
      marker.colors.push_back(point_color);
    };

  std::size_t frontier = 0;
  while (
    frontier < touched_fraction.size() &&
    touched_fraction[frontier] >= 1.0 - 1e-6)
  {
    ++frontier;
  }
  if (frontier == touched_fraction.size()) {
    for (const auto & waypoint : waypoints) {
      append(point_from_pose(waypoint), blue);
    }
  } else {
    const double fraction = std::clamp(touched_fraction[frontier], 0.0, 1.0);
    if (frontier == 0 && fraction <= 1e-6) {
      for (const auto & waypoint : waypoints) {
        append(point_from_pose(waypoint), yellow);
      }
    } else {
      for (std::size_t index = 0; index <= frontier; ++index) {
        append(point_from_pose(waypoints[index]), blue);
      }
      const auto start = point_from_pose(waypoints[frontier]);
      if (fraction > 1e-6) {
        const auto end = point_from_pose(waypoints[frontier + 1]);
        geometry_msgs::msg::Point boundary;
        boundary.x = start.x + fraction * (end.x - start.x);
        boundary.y = start.y + fraction * (end.y - start.y);
        boundary.z = start.z + fraction * (end.z - start.z);
        append(boundary, blue);
        append(boundary, yellow);
      } else {
        append(start, yellow);
      }
      for (std::size_t index = frontier + 1; index < waypoints.size(); ++index) {
        append(point_from_pose(waypoints[index]), yellow);
      }
    }
  }
  publisher->publish(marker);
}

bool moveToPose(
  moveit::planning_interface::MoveGroupInterface & arm,
  const geometry_msgs::msg::Pose & tcp_target,
  const Eigen::Vector3d & tcp_offset,
  const rclcpp::Logger & logger,
  const std::string & label)
{
  arm.setStartStateToCurrentState();
  arm.setPoseTarget(endEffectorPoseForTcp(tcp_target, tcp_offset));
  moveit::planning_interface::MoveGroupInterface::Plan plan;
  const bool planned = arm.plan(plan) == moveit::core::MoveItErrorCode::SUCCESS;
  arm.clearPoseTargets();
  if (!planned) {
    RCLCPP_ERROR(logger, "Failed to plan %s", label.c_str());
    return false;
  }
  const auto result = arm.execute(plan);
  if (result != moveit::core::MoveItErrorCode::SUCCESS) {
    RCLCPP_ERROR(logger, "Failed to execute %s: %d", label.c_str(), result.val);
    return false;
  }
  return true;
}

bool executeCartesian(
  moveit::planning_interface::MoveGroupInterface & arm,
  const std::vector<geometry_msgs::msg::Pose> & tcp_waypoints,
  const Eigen::Vector3d & tcp_offset,
  const rclcpp::Logger & logger,
  const std::string & label,
  double eef_step,
  double point_time,
  double minimum_fraction,
  std::function<void(std::size_t, double)> touch_callback = {},
  std::function<bool(Eigen::Vector3d &)> position_provider = {})
{
  moveit_msgs::msg::RobotTrajectory trajectory;
  arm.setStartStateToCurrentState();
  const auto end_effector_waypoints =
    endEffectorWaypointsForTcp(tcp_waypoints, tcp_offset);
  const double fraction = arm.computeCartesianPath(
    end_effector_waypoints, eef_step, 0.0, trajectory, true);
  RCLCPP_INFO(
    logger, "%s Cartesian fraction: %.3f (%zu trajectory points)",
    label.c_str(), fraction, trajectory.joint_trajectory.points.size());
  if (fraction < minimum_fraction || trajectory.joint_trajectory.points.empty()) {
    RCLCPP_ERROR(
      logger, "%s path is incomplete; required %.3f", label.c_str(), minimum_fraction);
    return false;
  }

  for (std::size_t index = 0; index < trajectory.joint_trajectory.points.size(); ++index) {
    trajectory.joint_trajectory.points[index].time_from_start =
      rclcpp::Duration::from_seconds(point_time * static_cast<double>(index + 1));
  }
  moveit::planning_interface::MoveGroupInterface::Plan plan;
  plan.trajectory_ = trajectory;
  PolylineProgress measured_progress(tcp_waypoints);
  auto execution = std::async(
    std::launch::async, [&arm, &plan]() {return arm.execute(plan);});
  while (execution.wait_for(std::chrono::milliseconds(0)) != std::future_status::ready) {
    Eigen::Vector3d tcp_position;
    if (touch_callback && position_provider && position_provider(tcp_position)) {
      measured_progress.update(tcp_position);
      touch_callback(
        measured_progress.projectedSegment(), measured_progress.projectedRatio());
    }
    // RViz in this scene renders at about 31 FPS. Keep Marker publication
    // safely below that rate; otherwise its reliable subscription accumulates
    // old samples and the blue contact point visibly falls farther behind.
    std::this_thread::sleep_for(std::chrono::milliseconds(40));
  }
  const auto result = execution.get();
  if (result != moveit::core::MoveItErrorCode::SUCCESS) {
    RCLCPP_ERROR(logger, "%s execution failed: %d", label.c_str(), result.val);
    return false;
  }
  Eigen::Vector3d final_tcp_position;
  if (touch_callback && position_provider && position_provider(final_tcp_position)) {
    measured_progress.update(final_tcp_position);
    touch_callback(
      measured_progress.projectedSegment(), measured_progress.projectedRatio());
  }
  if (touch_callback && tcp_waypoints.size() >= 2) {
    // A successful controller result means the final waypoint was reached
    // within its configured tolerance. Close only that final measured segment
    // so the completed drawing cannot remain visually yellow at the endpoint.
    touch_callback(tcp_waypoints.size() - 2, 1.0);
  }
  return true;
}

bool returnHome(
  moveit::planning_interface::MoveGroupInterface & arm,
  const rclcpp::Logger & logger)
{
  arm.setStartStateToCurrentState();
  arm.setNamedTarget("home");
  moveit::planning_interface::MoveGroupInterface::Plan plan;
  if (arm.plan(plan) != moveit::core::MoveItErrorCode::SUCCESS) {
    RCLCPP_ERROR(logger, "Failed to plan return to home");
    return false;
  }
  const auto result = arm.execute(plan);
  if (result != moveit::core::MoveItErrorCode::SUCCESS) {
    RCLCPP_ERROR(logger, "Failed to return home: %d", result.val);
    return false;
  }
  RCLCPP_INFO(logger, "Arm returned to home");
  return true;
}

}  // namespace

int run(int argc, char ** argv, const std::string & shape_name)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>(
    "draw_" + shape_name,
    rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::thread executor_thread([&executor]() {executor.spin();});

  int exit_code = 1;
  try {
    bool alphabet_preview = false;
    node->get_parameter_or("alphabet_preview", alphabet_preview, false);
    alphabet_preview = alphabet_preview && shape_name == "text";
    std::string drawing_text;
    if (shape_name == "text") {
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
    const double preview_seconds = double_parameter("preview_seconds", 3.0);
    const double lift_height = double_parameter("lift_height", 0.03);
    const double eef_step = double_parameter("eef_step", 0.003);
    // Keep the drawing slow enough for the TF-driven robot and color marker
    // to remain visually synchronized in RViz. Users can increase this value
    // further for an even slower trace.
    const double point_time = double_parameter("point_time", 0.10);
    const double minimum_fraction = double_parameter("minimum_fraction", 0.98);
    const double default_text_line_width =
      kTextDrawingMode == TextDrawingMode::CENTERLINE ?
      std::min(0.0009, height * 0.035) : std::min(0.0008, height * 0.05);
    const double marker_line_width = double_parameter(
      "marker_line_width", shape_name == "text" ? default_text_line_width : 0.002);
    const double solid_brush_radius = double_parameter(
      "solid_brush_radius", std::max(0.0015, height * 0.07));
    // Center of the two fingertips relative to gripper_center. Each finger's
    // collision box is centered at x=-0.047424598 m and is 0.105050805 m
    // long, so its forward end plane is at x=+0.0051008045 m. Planning and
    // measured progress both use this same physical TCP.
    const Eigen::Vector3d tcp_offset(
      double_parameter("tcp_offset_x", 0.0051008045),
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
    const int heart_points = static_cast<int>(heart_points_parameter);
    std::string drawing_plane = "front";
    node->get_parameter_or("drawing_plane", drawing_plane, std::string("front"));
    if (
      width <= 0.0 || height <= 0.0 || preview_seconds < 0.0 || lift_height <= 0.0 ||
      eef_step <= 0.0 || point_time <= 0.0 || minimum_fraction <= 0.0 ||
      minimum_fraction > 1.0 || marker_line_width <= 0.0 ||
      solid_brush_radius <= 0.0 || heart_points < 20)
    {
      throw std::invalid_argument("invalid drawing parameter");
    }

    auto arm = moveit::planning_interface::MoveGroupInterface(node, "arm");
    arm.setMaxVelocityScalingFactor(0.15);
    arm.setMaxAccelerationScalingFactor(0.15);
    arm.setPlanningTime(8.0);

    const auto & robot_model = arm.getRobotModel();
    moveit::core::RobotState pose1_state(robot_model);
    const auto * joint_group = robot_model->getJointModelGroup("arm");
    if (!joint_group || !pose1_state.setToDefaultValues(joint_group, "pose1")) {
      throw std::runtime_error("MoveIt named state 'pose1' is unavailable");
    }
    const std::string end_effector_link = arm.getEndEffectorLink();
    if (end_effector_link.empty()) {
      throw std::runtime_error("MoveIt end-effector link is empty");
    }
    TcpPositionMonitor tcp_monitor(node, robot_model, end_effector_link, tcp_offset);
    const Eigen::Isometry3d transform =
      pose1_state.getGlobalLinkTransform(end_effector_link);
    geometry_msgs::msg::Pose center;
    const Eigen::Vector3d tcp_center = transform * tcp_offset;
    center.position.x = tcp_center.x();
    center.position.y = tcp_center.y();
    center.position.z = tcp_center.z();
    const Eigen::Quaterniond orientation(transform.rotation());
    center.orientation.x = orientation.x();
    center.orientation.y = orientation.y();
    center.orientation.z = orientation.z();
    center.orientation.w = orientation.w();
    const DrawingFrame frame = drawingFrame(center, drawing_plane);

    Shape2 shape;
    std::vector<TextStrokeLabel> text_stroke_labels;
    if (alphabet_preview) {
      shape = alphabetInspectionShape();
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
      shape_name == "text" && !alphabet_preview &&
      kTextDrawingMode == TextDrawingMode::SOLID;
    const SolidText solid_text_cells = solid_text ?
      filledTextShape(shape, width, height) : SolidText{};
    const Shape2 motion_shape = solid_text ?
      filledTextMotionShape(shape, height, solid_brush_radius) : shape;
    std::vector<std::uint8_t> solid_text_painted(solid_text_cells.size(), 0);
    const std::string drawing_label = alphabet_preview ? "alphabet inspection sheet" :
      (shape_name == "text" ? "text '" + drawing_text + "'" : shape_name);
    int target_marker_count = 0;
    const std::size_t marker_queue_depth = alphabet_preview ?
      static_cast<std::size_t>(kMaximumStrokeMarkers) : 1U;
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
      "TCP offset=(%.4f, %.4f, %.4f) m; drawing starts in %.1f s",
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

    bool success = true;
    for (std::size_t stroke_index = 0;
      stroke_index < motion_shape.size() && success; ++stroke_index)
    {
      const auto stroke = worldStroke(
        motion_shape[stroke_index], center, frame, width, height);
      const auto lifted_start = offsetAlongLift(stroke.front(), frame, lift_height);
      RCLCPP_INFO(
        node->get_logger(), "Stroke %zu/%zu: pen-up move to start",
        stroke_index + 1, motion_shape.size());
      success = moveToPose(
        arm, lifted_start, tcp_offset, node->get_logger(), "pen-up move to stroke start");
      if (!success) {
        break;
      }
      success = moveToPose(
        arm, stroke.front(), tcp_offset, node->get_logger(), "pen-down move to stroke start");
      if (!success) {
        break;
      }
      std::vector<double> touched_fraction(
        stroke.size() > 1 ? stroke.size() - 1 : 0, 0.0);
      Eigen::Vector3d previous_solid_touch{Eigen::Vector3d::Zero()};
      bool have_previous_solid_touch = false;
      const auto publish_touch = [&](std::size_t segment, double fraction) {
          if (touched_fraction.empty()) {
            return;
          }
          segment = std::min(segment, touched_fraction.size() - 1);
          for (std::size_t index = 0; index < segment; ++index) {
            touched_fraction[index] = 1.0;
          }
          touched_fraction[segment] = std::max(touched_fraction[segment], fraction);
          if (solid_text) {
            const auto & start = stroke[segment];
            const auto & end = stroke[segment + 1];
            const double clamped_fraction = std::clamp(fraction, 0.0, 1.0);
            const Eigen::Vector3d current_touch(
              start.position.x + clamped_fraction * (end.position.x - start.position.x),
              start.position.y + clamped_fraction * (end.position.y - start.position.y),
              start.position.z + clamped_fraction * (end.position.z - start.position.z));
            bool changed = false;
            if (have_previous_solid_touch) {
              const double distance = (current_touch - previous_solid_touch).norm();
              const int samples = std::max(
                1, static_cast<int>(std::ceil(distance / (solid_brush_radius * 0.5))));
              for (int sample = 1; sample <= samples; ++sample) {
                const double ratio = static_cast<double>(sample) / samples;
                changed = paintSolidTextAt(
                  solid_text_cells, solid_text_painted, center, frame, width, height,
                  previous_solid_touch + ratio * (current_touch - previous_solid_touch),
                  solid_brush_radius) || changed;
              }
            } else {
              changed = paintSolidTextAt(
                solid_text_cells, solid_text_painted, center, frame, width, height,
                current_touch, solid_brush_radius);
            }
            previous_solid_touch = current_touch;
            have_previous_solid_touch = true;
            if (changed) {
              publishSolidTextMarker(
                marker_publisher, node, arm.getPlanningFrame(), solid_text_cells,
                solid_text_painted, center, frame, width, height);
            }
          } else {
            publishTouchedStroke(
              marker_publisher, node, arm.getPlanningFrame(), stroke_index,
              stroke, touched_fraction, marker_line_width);
          }
        };
      success = executeCartesian(
        arm, stroke, tcp_offset, node->get_logger(), "drawing stroke",
        eef_step, point_time, minimum_fraction, publish_touch,
        [&tcp_monitor](Eigen::Vector3d & position) {return tcp_monitor.position(position);});
      if (!success) {
        break;
      }
      const auto lifted_end = offsetAlongLift(stroke.back(), frame, lift_height);
      success = executeCartesian(
        arm, {lifted_end}, tcp_offset, node->get_logger(), "pen-up",
        eef_step, point_time, minimum_fraction);
    }

    if (success && solid_text) {
      std::fill(solid_text_painted.begin(), solid_text_painted.end(), 1);
      publishSolidTextMarker(
        marker_publisher, node, arm.getPlanningFrame(), solid_text_cells,
        solid_text_painted, center, frame, width, height);
    }

    if (return_home && rclcpp::ok()) {
      success = returnHome(arm, node->get_logger()) && success;
    }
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

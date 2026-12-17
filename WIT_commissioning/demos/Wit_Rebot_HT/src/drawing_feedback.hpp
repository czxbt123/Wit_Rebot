#pragma once

#include "drawing/timing.hpp"
#include <moveit/robot_state/robot_state.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <mutex>
#include <vector>

namespace wit_rebot_ht_shape_drawing
{
// Consume each complete six-joint sample once. Rendering is throttled separately.
class TcpPositionMonitor
{
  using Clock = std::chrono::steady_clock;
public:
  struct Sample {Eigen::Vector3d point; double seconds;};
  TcpPositionMonitor(const rclcpp::Node::SharedPtr & node,
    const moveit::core::RobotModelConstPtr & model, std::string link,
    const Eigen::Vector3d & offset)
  : state_(model), link_(std::move(link)), offset_(offset),
    joints_(model->getJointModelGroup("arm")->getVariableNames())
  {
    state_.setToDefaultValues();
    pending_.reserve(64);
    subscription_ = node->create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::JointState::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        latest_ = msg;
        updated_.notify_one();
        if (!recording_ || msg->name.size() != msg->position.size()) {return;}
        for (const auto & joint : joints_) {
          auto it = std::find(msg->name.begin(), msg->name.end(), joint);
          if (it == msg->name.end()) {return;}
          const double q = msg->position[it - msg->name.begin()];
          if (!std::isfinite(q)) {return;}
          state_.setVariablePosition(joint, q);
        }
        const double t = std::chrono::duration<double>(Clock::now() - start_).count();
        if (t <= last_time_) {return;}
        if (pending_.size() >= 1024) {overflow_ = true; return;}
        pending_.push_back({state_.getGlobalLinkTransform(link_) * offset_, t});
        last_time_ = t;
      });
  }

  sensor_msgs::msg::JointState::ConstSharedPtr nextState(
    std::int64_t after_stamp, Clock::time_point deadline)
  {
    std::unique_lock<std::mutex> lock(mutex_);
    if (!updated_.wait_until(lock, deadline, [&]() {
        return latest_ && rclcpp::Time(latest_->header.stamp).nanoseconds() > after_stamp;
      }))
    {
      return {};
    }
    return latest_;
  }

  void begin()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    pending_.clear();
    start_ = Clock::now();
    last_time_ = -1.0;
    overflow_ = false;
    recording_ = true;
  }

  void take(std::vector<Sample> & samples, bool done)
  {
    samples.clear();
    std::lock_guard<std::mutex> lock(mutex_);
    if (done) {recording_ = false;}
    if (overflow_) {throw std::runtime_error("绘图反馈积压，无法核验本笔");}
    samples.swap(pending_);
  }

private:
  moveit::core::RobotState state_;
  std::string link_;
  Eigen::Vector3d offset_;
  std::vector<std::string> joints_;
  std::mutex mutex_;
  std::condition_variable updated_;
  sensor_msgs::msg::JointState::ConstSharedPtr latest_;
  bool recording_{false}, overflow_{false};
  Clock::time_point start_{};
  double last_time_{-1};
  std::vector<Sample> pending_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr subscription_;
};

inline void reportDrawing(const rclcpp::Logger & logger,
  const std::string & label, const DrawingSummary & metrics)
{
  if (metrics.samples() < 2) {
    RCLCPP_WARN(logger, "%s 有效反馈不足，无法评价轨迹", label.c_str());
    return;
  }
  RCLCPP_INFO(logger,
    "%s｜反馈 %zu 点｜轮廓 RMS %.3f mm｜最大 %.3f mm｜平均 %.1f mm/s｜绘制 %.2f s",
    label.c_str(), metrics.samples(), 1000 * metrics.rms_m(), 1000 * metrics.max_m(),
    1000 * metrics.mean_speed_m_s(), metrics.duration_s());
}

// Keep the reference stroke unchanged. Only measured points enter this marker.
class FeedbackTrace
{
public:
  using Marker = visualization_msgs::msg::Marker;
  FeedbackTrace(const rclcpp::Publisher<Marker>::SharedPtr & publisher, const std::string & frame,
    std::size_t id, double width, double threshold)
  : publisher_(publisher), threshold_(threshold)
  {
    marker_.header.frame_id = frame;
    marker_.ns = "wit_drawing_feedback";
    marker_.id = static_cast<int>(id);
    marker_.pose.orientation.w = 1.0;
    marker_.type = Marker::LINE_STRIP;
    marker_.scale.x = 1.2 * width;
    marker_.color.a = 1.0;
    marker_.points.reserve(256);
    marker_.colors.reserve(256);
  }
  void add(const Eigen::Vector3d & p, double error)
  {
    geometry_msgs::msg::Point point;
    point.x = p.x(); point.y = p.y(); point.z = p.z();
    std_msgs::msg::ColorRGBA color;
    color.a = 1.0F;
    if (error > threshold_) {
      color.r = 1.0F; color.g = 0.08F; color.b = 0.04F;
    } else {
      color.r = 0.05F; color.g = 0.35F; color.b = 1.0F;
    }
    marker_.points.push_back(point);
    marker_.colors.push_back(color);
  }
  void publish()
  {
    if (marker_.points.size() >= 2) {publisher_->publish(marker_);}
  }

private:
  rclcpp::Publisher<Marker>::SharedPtr publisher_;
  Marker marker_;
  double threshold_;
};
}  // namespace wit_rebot_ht_shape_drawing

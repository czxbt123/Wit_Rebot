#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

namespace wit_rebot_ht_shape_drawing
{
// HT publishes the displacement of one finger in metres. The other finger
// mimics it. Never compare this value with the six arm tolerances in radians.
struct DrawingGripper
{
  static constexpr const char * joint = "L_finger_joint";
  static constexpr double tolerance = 0.001;
  static constexpr double closed = 0.0;

  static double position(
    const std::vector<std::string> & names, const std::vector<double> & positions)
  {
    const auto it = std::find(names.begin(), names.end(), joint);
    if (names.size() != positions.size() || it == names.end() ||
      std::find(it + 1, names.end(), joint) != names.end())
    {
      throw std::runtime_error("J7 夹爪反馈缺失、重复或长度异常");
    }
    const double q = positions[it - names.begin()];
    if (!std::isfinite(q)) {throw std::runtime_error("J7 夹爪位置无效");}
    return q;
  }

  static void verify(double actual, double expected)
  {
    if (!(std::abs(actual - expected) <= tolerance)) {
      throw std::runtime_error("J7 夹爪未到预期位置，单指目标 " +
        std::to_string(expected * 1000) + " mm，实测 " +
        std::to_string(actual * 1000) + " mm，取消后续绘图");
    }
  }
};

// A successful controller goal can still be settling. Never use its wider
// tolerance to authorize the next stroke or to release a motor at home.
class DrawingArrival
{
public:
  static constexpr double tolerance = 0.010;
  static constexpr double controller_tolerance = 0.025;
  static constexpr auto timeout = std::chrono::seconds(1);

  enum class Result {wait, ready, reject};

  DrawingArrival(bool after_motion, bool confirm_stationary, std::int64_t after_stamp)
  : after_motion_(after_motion), required_(confirm_stationary ? 3 : 1), stamp_(after_stamp) {}

  std::int64_t stamp() const {return stamp_;}
  bool settling() const {return settling_;}

  Result observe(
    const std::vector<std::string> & joints, const std::vector<double> & target,
    const std::vector<std::string> & names, const std::vector<double> & positions,
    std::int64_t stamp)
  {
    if (stamp <= stamp_) {return Result::wait;}
    stamp_ = stamp;
    if (joints.size() != 6 || target.size() != joints.size() || names.size() != positions.size()) {
      throw std::runtime_error("六轴反馈或目标长度异常");
    }
    double largest = -1.0;
    for (std::size_t i = 0; i < joints.size(); ++i) {
      const auto it = std::find(names.begin(), names.end(), joints[i]);
      if (it == names.end() || std::find(it + 1, names.end(), joints[i]) != names.end()) {
        throw std::runtime_error(joints[i] + " 反馈缺失或重复");
      }
      const double actual = positions[it - names.begin()];
      const double error = std::abs(actual - target[i]);
      if (!std::isfinite(error)) {throw std::runtime_error(joints[i] + " 位置无效");}
      if (error > largest) {
        largest = error;
        joint_ = joints[i];
        target_ = target[i];
        actual_ = actual;
      }
    }
    if (largest > tolerance) {
      if (!after_motion_ || largest > controller_tolerance) {return Result::reject;}
      settling_ = true;
      required_ = 3;
      consecutive_ = 0;
      return Result::wait;
    }
    return ++consecutive_ >= required_ ? Result::ready : Result::wait;
  }

  std::string detail() const
  {
    if (joint_.empty()) {return "未收到新反馈";}
    return joint_ + " 目标 " + std::to_string(target_) + " rad，实测 " +
      std::to_string(actual_) + " rad，偏差 " + std::to_string(actual_ - target_) +
      " rad，容差 " + std::to_string(tolerance) + " rad";
  }

private:
  bool after_motion_;
  int required_;
  std::int64_t stamp_;
  int consecutive_{0};
  bool settling_{false};
  std::string joint_;
  double target_{0.0}, actual_{0.0};
};
}  // namespace wit_rebot_ht_shape_drawing

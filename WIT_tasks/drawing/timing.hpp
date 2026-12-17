#pragma once

#include <Eigen/Core>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>
#include <vector>

namespace wit_rebot_ht_shape_drawing
{

// Uniform dilation preserves the planner's velocity and acceleration limits.
// The inputs are TCP positions obtained by FK at the trajectory timestamps.
inline double drawingTimeScale(
  const std::vector<Eigen::Vector3d> & tcp_points,
  const std::vector<double> & times,
  double speed_m_s, double corner_acceleration_m_s2, double minimum_point_time_s = 0.0)
{
  if (tcp_points.size() < 2 || tcp_points.size() != times.size() ||
    !std::isfinite(speed_m_s) || speed_m_s <= 0.0 ||
    !std::isfinite(corner_acceleration_m_s2) || corner_acceleration_m_s2 <= 0.0 ||
    !std::isfinite(minimum_point_time_s) || minimum_point_time_s < 0.0)
  {
    throw std::invalid_argument("invalid drawing path or speed limits");
  }
  double scale = 1.0;
  Eigen::Vector3d previous_direction = Eigen::Vector3d::Zero();
  double previous_speed = 0.0;
  double previous_dt = 0.0;
  double dwell = 0.0;
  for (std::size_t i = 0; i < times.size(); ++i) {
    if (!tcp_points[i].allFinite() || !std::isfinite(times[i]) || times[i] < 0.0 ||
      (i > 0 && times[i] <= times[i - 1]))
    {
      throw std::invalid_argument("drawing requires finite TCP data and increasing timestamps");
    }
    if (i == 0) {continue;}
    const double dt = times[i] - times[i - 1];
    const Eigen::Vector3d delta = tcp_points[i] - tcp_points[i - 1];
    const double distance = delta.norm();
    scale = std::max(scale, minimum_point_time_s / dt);
    if (distance == 0.0) {
      dwell += dt;
      continue;
    }
    const double speed = distance / dt;
    const Eigen::Vector3d direction = delta / distance;
    scale = std::max(scale, speed / speed_m_s);
    if (previous_dt > 0.0) {
      // Discrete normal acceleration between chord midpoints. For equal
      // spacing on a circle this gives v²/r. A reversal also has a finite
      // direction change, unlike a curvature estimate based on sin(angle).
      const double midpoint_dt = 0.5 * (previous_dt + dt) + dwell;
      const double turn = (direction - previous_direction).norm();
      const double normal_acceleration = turn * (0.5 * (previous_speed + speed)) / midpoint_dt;
      if (!std::isfinite(normal_acceleration)) {
        throw std::invalid_argument("non-finite drawing acceleration");
      }
      scale = std::max(scale, std::sqrt(normal_acceleration / corner_acceleration_m_s2));
    }
    previous_direction = direction;
    previous_speed = speed;
    previous_dt = dt;
    dwell = 0.0;
  }
  if (!std::isfinite(scale)) {
    throw std::invalid_argument("non-finite drawing time scale");
  }
  return scale;
}

// Aggregate only the time and distance measured within strokes. Lifts and
// repositions between strokes do not contribute to the mean drawing speed.
class DrawingSummary
{
public:
  std::size_t samples() const {return samples_;}
  double rms_m() const {return samples_ ? std::sqrt(sum_squared_m_ / samples_) : 0.0;}
  double max_m() const {return max_m_;}
  double duration_s() const {return duration_s_;}
  double mean_speed_m_s() const {return duration_s_ > 0.0 ? length_m_ / duration_s_ : 0.0;}

  void merge(const DrawingSummary & other)
  {
    samples_ += other.samples_;
    sum_squared_m_ += other.sum_squared_m_;
    max_m_ = std::max(max_m_, other.max_m_);
    duration_s_ += other.duration_s_;
    length_m_ += other.length_m_;
  }

private:
  friend class DrawingMetrics;
  std::size_t samples_{0};
  double sum_squared_m_{0.0};
  double max_m_{0.0};
  double duration_s_{0.0};
  double length_m_{0.0};
};

// The caller owns the reference stroke for the lifetime of the monitor.
// Error is geometric distance to the polyline and excludes along-path lag.
class DrawingMetrics final : public DrawingSummary
{
public:
  explicit DrawingMetrics(const std::vector<Eigen::Vector3d> & reference)
  : reference_(reference)
  {
    if (reference.size() < 2 ||
      !std::all_of(reference.begin(), reference.end(), [](const auto & p) {return p.allFinite();}))
    {
      throw std::invalid_argument("invalid drawing reference stroke");
    }
  }
  DrawingMetrics(std::vector<Eigen::Vector3d> &&) = delete;

  double add(const Eigen::Vector3d & measured, double time_s)
  {
    if (!measured.allFinite() || !std::isfinite(time_s) || time_s < 0.0 ||
      (samples_ && time_s <= last_time_s_))
    {
      throw std::invalid_argument("invalid drawing feedback or timestamp");
    }
    double best_sq = std::numeric_limits<double>::infinity();
    for (std::size_t i = 1; i < reference_.size(); ++i) {
      const Eigen::Vector3d segment = reference_[i] - reference_[i - 1];
      const Eigen::Vector3d offset = measured - reference_[i - 1];
      const double length_sq = segment.squaredNorm();
      const double fraction = length_sq > 0.0 ?
        std::clamp(offset.dot(segment) / length_sq, 0.0, 1.0) : 0.0;
      best_sq = std::min(best_sq, (offset - fraction * segment).squaredNorm());
    }
    const double error_m = std::sqrt(best_sq);
    if (samples_) {
      duration_s_ += time_s - last_time_s_;
      length_m_ += (measured - last_position_).norm();
    }
    ++samples_;
    sum_squared_m_ += best_sq;
    max_m_ = std::max(max_m_, error_m);
    last_time_s_ = time_s;
    last_position_ = measured;
    return error_m;
  }

private:
  const std::vector<Eigen::Vector3d> & reference_;
  Eigen::Vector3d last_position_{Eigen::Vector3d::Zero()};
  double last_time_s_{0.0};
};

}  // namespace wit_rebot_ht_shape_drawing

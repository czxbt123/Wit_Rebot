#pragma once

#include <optional>
#include <vector>

namespace wit::control {

struct JointTransitionSample {
  std::vector<double> position;
  std::vector<double> velocity;
  bool complete{false};
};

// Time-scaled quintic joint transition with zero endpoint velocity and
// acceleration. It is model and hardware independent; runtime owns the
// lifecycle and safety decision around it.
class MinimumJerkTransition final {
 public:
  MinimumJerkTransition(
      std::vector<double> start,
      std::vector<double> target,
      double duration_s);

  std::size_t size() const noexcept;
  double duration() const noexcept;
  JointTransitionSample sample(double elapsed_s) const;

  static double requiredDuration(
      const std::vector<double>& start,
      const std::vector<double>& target,
      const std::vector<double>& velocity_limits_rad_s,
      double minimum_duration_s = 0.0);
  static double requiredDuration(
      const std::vector<double>& start,
      const std::vector<double>& target,
      const std::vector<double>& velocity_limits_rad_s,
      double minimum_duration_s,
      std::optional<double> acceleration_limit_rad_s2);

 private:
  std::vector<double> start_;
  std::vector<double> target_;
  double duration_s_{};
};

}  // namespace wit::control

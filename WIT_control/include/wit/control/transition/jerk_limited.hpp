#pragma once

#include <cstddef>
#include <memory>
#include <vector>

namespace wit::control {

struct JerkLimitedSample
{
  std::vector<double> position;
  std::vector<double> velocity;
  std::vector<double> acceleration;
  bool complete{false};
};

// Time-synchronised point-to-point trajectory with explicit velocity,
// acceleration and jerk limits. Ruckig owns the seven-phase S-curve details;
// callers only sample the resulting trajectory at their control-loop time.
class JerkLimitedTransition final
{
 public:
  JerkLimitedTransition(
      const std::vector<double>& start,
      const std::vector<double>& target,
      const std::vector<double>& maximum_velocity_rad_s,
      const std::vector<double>& maximum_acceleration_rad_s2,
      const std::vector<double>& maximum_jerk_rad_s3,
      double minimum_duration_s = 0.0);
  ~JerkLimitedTransition();

  JerkLimitedTransition(JerkLimitedTransition&&) noexcept;
  JerkLimitedTransition& operator=(JerkLimitedTransition&&) noexcept;
  JerkLimitedTransition(const JerkLimitedTransition&) = delete;
  JerkLimitedTransition& operator=(const JerkLimitedTransition&) = delete;

  std::size_t size() const noexcept;
  double duration() const noexcept;
  JerkLimitedSample sample(double elapsed_s) const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace wit::control

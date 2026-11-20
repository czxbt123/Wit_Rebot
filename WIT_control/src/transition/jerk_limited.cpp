#include "wit/control/transition/jerk_limited.hpp"

#include <ruckig/ruckig.hpp>

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

namespace wit::control {
namespace {

void requireFinite(const std::vector<double>& values, const char* label)
{
  if (!std::all_of(values.begin(), values.end(),
                   [](double value) { return std::isfinite(value); }))
  {
    throw std::invalid_argument(std::string(label) + " must be finite");
  }
}

void requirePositive(const std::vector<double>& values, const char* label)
{
  requireFinite(values, label);
  if (!std::all_of(values.begin(), values.end(),
                   [](double value) { return value > 0.0; }))
  {
    throw std::invalid_argument(std::string(label) + " must be positive");
  }
}

}  // namespace

struct JerkLimitedTransition::Impl
{
  explicit Impl(std::size_t axes) : trajectory(axes), axes(axes) {}

  ruckig::Trajectory<0> trajectory;
  std::size_t axes;
};

JerkLimitedTransition::JerkLimitedTransition(
    const std::vector<double>& start,
    const std::vector<double>& target,
    const std::vector<double>& maximum_velocity_rad_s,
    const std::vector<double>& maximum_acceleration_rad_s2,
    const std::vector<double>& maximum_jerk_rad_s3,
    double minimum_duration_s)
{
  const auto axes = start.size();
  if (axes == 0 || target.size() != axes ||
      maximum_velocity_rad_s.size() != axes ||
      maximum_acceleration_rad_s2.size() != axes ||
      maximum_jerk_rad_s3.size() != axes)
  {
    throw std::invalid_argument("jerk-limited trajectory axis layout mismatch");
  }
  requireFinite(start, "trajectory start");
  requireFinite(target, "trajectory target");
  requirePositive(maximum_velocity_rad_s, "maximum velocity");
  requirePositive(maximum_acceleration_rad_s2, "maximum acceleration");
  requirePositive(maximum_jerk_rad_s3, "maximum jerk");
  if (!std::isfinite(minimum_duration_s) || minimum_duration_s < 0.0)
  {
    throw std::invalid_argument("minimum trajectory duration is invalid");
  }

  impl_ = std::make_unique<Impl>(axes);
  ruckig::InputParameter<0> input(axes);
  input.current_position = start;
  input.target_position = target;
  input.current_velocity.assign(axes, 0.0);
  input.current_acceleration.assign(axes, 0.0);
  input.target_velocity.assign(axes, 0.0);
  input.target_acceleration.assign(axes, 0.0);
  input.max_velocity = maximum_velocity_rad_s;
  input.max_acceleration = maximum_acceleration_rad_s2;
  input.max_jerk = maximum_jerk_rad_s3;
  input.synchronization = ruckig::Synchronization::Time;
  if (minimum_duration_s > 0.0)
  {
    input.minimum_duration = minimum_duration_s;
  }

  ruckig::Ruckig<0> generator(axes);
  const auto result = generator.calculate(input, impl_->trajectory);
  if (result < ruckig::Result::Working)
  {
    throw std::runtime_error(
        "Ruckig failed to generate trajectory, result=" +
        std::to_string(static_cast<int>(result)));
  }
}

JerkLimitedTransition::~JerkLimitedTransition() = default;
JerkLimitedTransition::JerkLimitedTransition(
    JerkLimitedTransition&&) noexcept = default;
JerkLimitedTransition& JerkLimitedTransition::operator=(
    JerkLimitedTransition&&) noexcept = default;

std::size_t JerkLimitedTransition::size() const noexcept
{
  return impl_->axes;
}

double JerkLimitedTransition::duration() const noexcept
{
  return impl_->trajectory.get_duration();
}

JerkLimitedSample JerkLimitedTransition::sample(double elapsed_s) const
{
  if (!std::isfinite(elapsed_s))
  {
    throw std::invalid_argument("trajectory elapsed time must be finite");
  }
  const auto time = std::clamp(elapsed_s, 0.0, duration());
  JerkLimitedSample result;
  result.position.resize(size());
  result.velocity.resize(size());
  result.acceleration.resize(size());
  impl_->trajectory.at_time(
      time, result.position, result.velocity, result.acceleration);
  result.complete = elapsed_s >= duration();
  return result;
}

}  // namespace wit::control

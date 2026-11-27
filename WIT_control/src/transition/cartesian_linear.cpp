#include "wit/control/transition/cartesian_linear.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace wit::control {
namespace {

using Quaternion = std::array<double, 4>;  // w, x, y, z

Quaternion normalized(Quaternion value)
{
  const auto norm = std::sqrt(
      value[0] * value[0] + value[1] * value[1] +
      value[2] * value[2] + value[3] * value[3]);
  if (!std::isfinite(norm) || norm <= 1.0e-12)
  {
    throw std::invalid_argument("Cartesian rotation is invalid");
  }
  for (auto& component : value)
  {
    component /= norm;
  }
  return value;
}

Quaternion rotationQuaternion(const std::array<double, 9>& rotation)
{
  Quaternion result{};
  const auto trace = rotation[0] + rotation[4] + rotation[8];
  if (trace > 0.0)
  {
    const auto scale = 2.0 * std::sqrt(trace + 1.0);
    result = {
        0.25 * scale,
        (rotation[7] - rotation[5]) / scale,
        (rotation[2] - rotation[6]) / scale,
        (rotation[3] - rotation[1]) / scale};
  }
  else if (rotation[0] > rotation[4] && rotation[0] > rotation[8])
  {
    const auto scale = 2.0 * std::sqrt(1.0 + rotation[0] - rotation[4] - rotation[8]);
    result = {
        (rotation[7] - rotation[5]) / scale,
        0.25 * scale,
        (rotation[1] + rotation[3]) / scale,
        (rotation[2] + rotation[6]) / scale};
  }
  else if (rotation[4] > rotation[8])
  {
    const auto scale = 2.0 * std::sqrt(1.0 + rotation[4] - rotation[0] - rotation[8]);
    result = {
        (rotation[2] - rotation[6]) / scale,
        (rotation[1] + rotation[3]) / scale,
        0.25 * scale,
        (rotation[5] + rotation[7]) / scale};
  }
  else
  {
    const auto scale = 2.0 * std::sqrt(1.0 + rotation[8] - rotation[0] - rotation[4]);
    result = {
        (rotation[3] - rotation[1]) / scale,
        (rotation[2] + rotation[6]) / scale,
        (rotation[5] + rotation[7]) / scale,
        0.25 * scale};
  }
  return normalized(result);
}

std::array<double, 9> quaternionRotation(const Quaternion& raw)
{
  const auto quaternion = normalized(raw);
  const auto w = quaternion[0];
  const auto x = quaternion[1];
  const auto y = quaternion[2];
  const auto z = quaternion[3];
  return {
      1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w),
      2.0 * (x * z + y * w), 2.0 * (x * y + z * w),
      1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w),
      2.0 * (x * z - y * w), 2.0 * (y * z + x * w),
      1.0 - 2.0 * (x * x + y * y)};
}

double quaternionDot(const Quaternion& left, const Quaternion& right)
{
  return left[0] * right[0] + left[1] * right[1] +
      left[2] * right[2] + left[3] * right[3];
}

Quaternion slerp(Quaternion start, Quaternion target, double blend)
{
  auto cosine = quaternionDot(start, target);
  if (cosine < 0.0)
  {
    for (auto& value : target)
    {
      value = -value;
    }
    cosine = -cosine;
  }
  if (cosine > 0.9995)
  {
    Quaternion result{};
    for (std::size_t index = 0; index < result.size(); ++index)
    {
      result[index] = start[index] + blend * (target[index] - start[index]);
    }
    return normalized(result);
  }
  const auto angle = std::acos(std::clamp(cosine, -1.0, 1.0));
  const auto sine = std::sin(angle);
  const auto start_scale = std::sin((1.0 - blend) * angle) / sine;
  const auto target_scale = std::sin(blend * angle) / sine;
  Quaternion result{};
  for (std::size_t index = 0; index < result.size(); ++index)
  {
    result[index] = start_scale * start[index] + target_scale * target[index];
  }
  return normalized(result);
}

double minimumJerkBlend(double phase)
{
  const auto phase2 = phase * phase;
  const auto phase3 = phase2 * phase;
  const auto phase4 = phase3 * phase;
  const auto phase5 = phase4 * phase;
  return 10.0 * phase3 - 15.0 * phase4 + 6.0 * phase5;
}

}  // namespace

CartesianLinearTransition::CartesianLinearTransition(
    CartesianPose start,
    CartesianPose target,
    double duration_s)
    : start_(std::move(start)),
      target_(std::move(target)),
      duration_s_(duration_s)
{
  if (!std::isfinite(duration_s_) || duration_s_ <= 0.0)
  {
    throw std::invalid_argument("Cartesian transition duration must be positive");
  }
  double translation_squared = 0.0;
  for (std::size_t index = 0; index < 3; ++index)
  {
    const auto delta = target_.translation[index] - start_.translation[index];
    translation_squared += delta * delta;
  }
  translation_distance_m_ = std::sqrt(translation_squared);
  auto start_quaternion = rotationQuaternion(start_.rotation);
  auto target_quaternion = rotationQuaternion(target_.rotation);
  rotation_distance_rad_ = 2.0 * std::acos(std::clamp(
      std::abs(quaternionDot(start_quaternion, target_quaternion)), 0.0, 1.0));
}

double CartesianLinearTransition::duration() const noexcept
{
  return duration_s_;
}

double CartesianLinearTransition::translationDistance() const noexcept
{
  return translation_distance_m_;
}

double CartesianLinearTransition::rotationDistance() const noexcept
{
  return rotation_distance_rad_;
}

CartesianTransitionSample CartesianLinearTransition::sample(double elapsed_s) const
{
  if (!std::isfinite(elapsed_s))
  {
    throw std::invalid_argument("Cartesian transition elapsed time must be finite");
  }
  const auto phase = std::clamp(elapsed_s / duration_s_, 0.0, 1.0);
  const auto blend = minimumJerkBlend(phase);
  CartesianTransitionSample result;
  for (std::size_t index = 0; index < 3; ++index)
  {
    result.pose.translation[index] = start_.translation[index] +
        blend * (target_.translation[index] - start_.translation[index]);
  }
  result.pose.rotation = quaternionRotation(slerp(
      rotationQuaternion(start_.rotation),
      rotationQuaternion(target_.rotation), blend));
  result.complete = elapsed_s >= duration_s_;
  return result;
}

}  // namespace wit::control

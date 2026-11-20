#include "wit/control/commissioning/mit_autotune.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace wit::control
{
namespace
{

bool finite(double value)
{
  return std::isfinite(value);
}

void validateParameters(const MitAutotuneParameters& value)
{
  if (!finite(value.kp) || !finite(value.kd) ||
      !finite(value.gravity_scale) ||
      !finite(value.directional_bias_nm))
  {
    throw std::invalid_argument("MIT autotune parameters must be finite");
  }
}

void validateMetrics(const MitAutotuneMetrics& value)
{
  if (!finite(value.mean_signed_settle_error_rad) ||
      !finite(value.mean_absolute_settle_error_rad) ||
      !finite(value.tracking_rmse_rad) ||
      !finite(value.peak_absolute_error_rad) ||
      !finite(value.peak_overshoot_rad) ||
      !finite(value.peak_absolute_velocity_rad_s) ||
      !finite(value.peak_absolute_torque_nm) ||
      !finite(value.mean_model_gravity_nm) ||
      !finite(value.target_b_mean_signed_error_rad) ||
      !finite(value.target_b_mean_absolute_error_rad) ||
      !finite(value.target_b_mean_model_gravity_nm))
  {
    throw std::invalid_argument("MIT autotune metrics must be finite");
  }
}

}  // namespace

MitAutotuner::MitAutotuner(MitAutotuneBounds bounds)
    : bounds_(std::move(bounds))
{
  if (!finite(bounds_.kp_min) || !finite(bounds_.kp_max) ||
      !finite(bounds_.kd_min) || !finite(bounds_.kd_max) ||
      !finite(bounds_.gravity_scale_min) ||
      !finite(bounds_.gravity_scale_max) ||
      !finite(bounds_.directional_bias_min_nm) ||
      !finite(bounds_.directional_bias_max_nm) ||
      !finite(bounds_.kp_step) || !finite(bounds_.kd_step) ||
      !finite(bounds_.gravity_scale_step) ||
      !finite(bounds_.directional_bias_step_nm) ||
      !finite(bounds_.precision_target_error_rad) ||
      bounds_.kp_min < 0.0 || bounds_.kp_max < bounds_.kp_min ||
      bounds_.kd_min < 0.0 || bounds_.kd_max < bounds_.kd_min ||
      bounds_.gravity_scale_min < 0.0 ||
      bounds_.gravity_scale_max < bounds_.gravity_scale_min ||
      bounds_.directional_bias_max_nm < bounds_.directional_bias_min_nm ||
      bounds_.kp_step <= 0.0 || bounds_.kd_step <= 0.0 ||
      bounds_.gravity_scale_step <= 0.0 ||
      bounds_.directional_bias_step_nm <= 0.0 ||
      bounds_.precision_target_error_rad <= 0.0)
  {
    throw std::invalid_argument("invalid MIT autotune bounds");
  }
}

const MitAutotuneBounds& MitAutotuner::bounds() const noexcept
{
  return bounds_;
}

MitAutotuneRecommendation MitAutotuner::recommend(
    const MitAutotuneParameters& current,
    const MitAutotuneMetrics& metrics) const
{
  validateParameters(current);
  validateMetrics(metrics);

  MitAutotuneRecommendation result;
  result.next = current;

  // Excessive dynamic response takes priority over precision improvements.
  if (metrics.torque_saturated || metrics.peak_overshoot_rad > 0.030)
  {
    result.next.kp = std::max(bounds_.kp_min,
                              current.kp - bounds_.kp_step);
    result.next.kd = std::min(bounds_.kd_max,
                              current.kd + bounds_.kd_step);
    result.reason = "reduce stiffness and add damping after saturation/overshoot";
    return result;
  }

  if (metrics.error_zero_crossings >= 3 ||
      metrics.peak_overshoot_rad > 0.010)
  {
    result.next.kd = std::min(bounds_.kd_max,
                              current.kd + bounds_.kd_step);
    result.reason = "add damping after oscillation/overshoot";
    return result;
  }

  // At the precision endpoint, compensate the missing static torque with a
  // direction-only bias. This avoids increasing Kp/Kd when the response is
  // already stable and prevents the correction from disturbing the return.
  if (metrics.target_b_mean_absolute_error_rad >
          bounds_.precision_target_error_rad &&
      std::abs(metrics.target_b_mean_model_gravity_nm) >= 0.25)
  {
    const auto bias_factor = std::min(
        1.0, std::abs(metrics.target_b_mean_model_gravity_nm) / 2.0);
    const auto raw_correction =
        current.kp * metrics.target_b_mean_signed_error_rad / bias_factor;
    const auto correction = std::clamp(
        raw_correction, -bounds_.directional_bias_step_nm,
        bounds_.directional_bias_step_nm);
    result.next.directional_bias_nm = std::clamp(
        current.directional_bias_nm + correction,
        bounds_.directional_bias_min_nm,
        bounds_.directional_bias_max_nm);
    if (result.next.directional_bias_nm != current.directional_bias_nm)
    {
      result.reason = "trim directional feed-forward at precision target";
      return result;
    }

    // Joints without a directional-bias channel use the gravity scale for
    // the same endpoint correction.
    const auto raw_scale_correction =
        current.kp * metrics.target_b_mean_signed_error_rad /
        metrics.target_b_mean_model_gravity_nm;
    const auto scale_correction = std::clamp(
        raw_scale_correction, -bounds_.gravity_scale_step,
        bounds_.gravity_scale_step);
    result.next.gravity_scale = std::clamp(
        current.gravity_scale + scale_correction,
        bounds_.gravity_scale_min, bounds_.gravity_scale_max);
    if (result.next.gravity_scale != current.gravity_scale)
    {
      result.reason = "trim gravity feed-forward at precision target";
      return result;
    }
  }

  // The requested commissioning objective is the precision endpoint. Once it
  // passes, do not let return-point static error perturb gravity scale or Kp.
  // Saturation, oscillation and overshoot have already been handled above.
  if (metrics.target_b_mean_absolute_error_rad <=
      bounds_.precision_target_error_rad)
  {
    result.converged = true;
    result.reason = "precision endpoint target reached";
    return result;
  }

  // At steady state Kp*error is the torque still missing from feed-forward.
  // Convert it to a small gravity-scale correction, but never exceed one
  // configured step per round because friction and model error are unknown.
  if (std::abs(metrics.mean_model_gravity_nm) >= 0.25 &&
      std::abs(metrics.mean_signed_settle_error_rad) > 0.004)
  {
    const auto raw_correction =
        current.kp * metrics.mean_signed_settle_error_rad /
        metrics.mean_model_gravity_nm;
    const auto correction = std::clamp(
        raw_correction, -bounds_.gravity_scale_step,
        bounds_.gravity_scale_step);
    result.next.gravity_scale = std::clamp(
        current.gravity_scale + correction,
        bounds_.gravity_scale_min, bounds_.gravity_scale_max);
    if (result.next.gravity_scale != current.gravity_scale)
    {
      result.reason = "trim dynamic gravity feed-forward from steady error";
      return result;
    }
  }

  if (metrics.mean_absolute_settle_error_rad > 0.008 ||
      metrics.tracking_rmse_rad > 0.025)
  {
    result.next.kp = std::min(bounds_.kp_max,
                              current.kp + bounds_.kp_step);
    result.reason = "increase stiffness after residual tracking error";
    return result;
  }

  result.converged =
      metrics.target_b_mean_absolute_error_rad <=
          bounds_.precision_target_error_rad &&
      metrics.tracking_rmse_rad <= 0.025 &&
      metrics.peak_overshoot_rad <= 0.010 &&
      metrics.error_zero_crossings < 3;
  result.reason = result.converged
      ? "bounded acceptance targets reached"
      : "no safe bounded update available";
  return result;
}

}  // namespace wit::control

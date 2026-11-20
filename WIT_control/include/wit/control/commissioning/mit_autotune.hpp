#pragma once

#include <cstddef>
#include <string>

namespace wit::control
{

// Parameters changed only between completed out-and-back tuning rounds.
struct MitAutotuneParameters
{
  double kp{18.0};
  double kd{2.0};
  double gravity_scale{0.80};
  // Applied only in the gravity direction to compensate directional friction.
  double directional_bias_nm{-0.02};
};

// Conservative bounds for an assembled-arm commissioning session.
struct MitAutotuneBounds
{
  double kp_min{8.0};
  double kp_max{20.0};
  double kd_min{0.5};
  double kd_max{3.0};
  double gravity_scale_min{0.60};
  double gravity_scale_max{1.05};
  double directional_bias_min_nm{-0.50};
  double directional_bias_max_nm{0.0};
  double kp_step{1.0};
  double kd_step{0.20};
  double gravity_scale_step{0.02};
  double directional_bias_step_nm{0.05};
  // J4 error corresponding to approximately 0.2 mm at the selected pose.
  double precision_target_error_rad{0.000765};
};

// Metrics aggregated from both directions of one tuning round.
struct MitAutotuneMetrics
{
  double mean_signed_settle_error_rad{};
  double mean_absolute_settle_error_rad{};
  double tracking_rmse_rad{};
  double peak_absolute_error_rad{};
  double peak_overshoot_rad{};
  double peak_absolute_velocity_rad_s{};
  double peak_absolute_torque_nm{};
  double mean_model_gravity_nm{};
  double target_b_mean_signed_error_rad{};
  double target_b_mean_absolute_error_rad{};
  double target_b_mean_model_gravity_nm{};
  std::size_t error_zero_crossings{};
  bool torque_saturated{false};
};

struct MitAutotuneRecommendation
{
  MitAutotuneParameters next;
  bool converged{false};
  std::string reason;
};

// Bounded heuristic tuner. It deliberately changes parameters slowly and
// never bypasses runtime speed, temperature, position or watchdog checks.
class MitAutotuner final
{
 public:
  explicit MitAutotuner(MitAutotuneBounds bounds = {});

  const MitAutotuneBounds& bounds() const noexcept;
  MitAutotuneRecommendation recommend(
      const MitAutotuneParameters& current,
      const MitAutotuneMetrics& metrics) const;

 private:
  MitAutotuneBounds bounds_;
};

}  // namespace wit::control

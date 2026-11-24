#pragma once

#include "wit/control/gravity/gravity_feedforward.hpp"
#include "wit/control/interfaces/gravity_model.hpp"

#include <cstddef>
#include <memory>
#include <vector>

namespace wit::control {

struct GravityClosedLoopConfig {
  std::vector<double> kp;
  std::vector<double> kd;
  std::vector<double> target_scales;
  std::vector<double> torque_limits;
  // Some drives, including Panthera-HT, must receive the complete gravity
  // term in the first command. Other products deliberately ramp it in.
  bool preload_target_scales{false};
  std::size_t j4_index{3};
  double target_j4_bias_nm{-0.02};
  double scale_ramp_per_s{0.50};
  double bias_ramp_nm_per_s{0.05};
  double bias_zero_crossing_blend_nm{2.0};
  bool j4_auto_lock{true};
  double lock_transition_delay_s{0.50};
  double lock_kp{8.0};
  double lock_kd{1.5};
  double lock_quiet_speed_rad_s{0.03};
  double lock_quiet_duration_s{0.30};
  double unlock_speed_rad_s{0.20};
  double unlock_position_error_rad{0.03};
  std::size_t unlock_confirm_samples{3};
  double lock_blend_rate_per_s{4.0};
  double lock_integral_ki{4.0};
  double lock_integral_limit_nm{0.4};
  double lock_integral_decay_nm_per_s{1.5};
};

struct GravityClosedLoopOutput {
  std::vector<double> target_position;
  std::vector<double> target_velocity;
  std::vector<double> kp;
  std::vector<double> kd;
  std::vector<double> torque_ff;
  std::vector<double> model_gravity;
  std::vector<double> applied_scales;
  double applied_j4_bias_nm{};
  double effective_j4_bias_nm{};
  bool j4_hold_active{};
  double j4_hold_target_rad{};
  double j4_hold_blend{};
  double j4_hold_integral_nm{};
};

class GravityClosedLoopController final {
 public:
  GravityClosedLoopController(
      GravityClosedLoopConfig config,
      std::unique_ptr<IGravityModel> gravity_model);

  std::size_t size() const noexcept;
  const GravityClosedLoopConfig& config() const noexcept;
  void reset(const std::vector<double>& position);
  GravityClosedLoopOutput update(
      const std::vector<double>& position,
      const std::vector<double>& velocity,
      double dt_s,
      double elapsed_s);

 private:
  static double approach(double value, double target, double max_change);
  double directionSafeJ4Bias(double requested, double model_torque) const;

  GravityClosedLoopConfig config_;
  std::unique_ptr<IGravityModel> gravity_model_;
  GravityFeedforwardController feedforward_;
  std::vector<double> applied_scales_;
  double applied_j4_bias_nm_{};
  bool initialized_{false};
  bool j4_hold_active_{false};
  double j4_hold_target_rad_{};
  double j4_hold_blend_{};
  double j4_hold_integral_nm_{};
  double j4_quiet_duration_s_{};
  std::size_t j4_unlock_samples_{};
};

}  // namespace wit::control

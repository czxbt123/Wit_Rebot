#include "wit/control/commissioning/mit_autotune.hpp"
#include "wit/control/dynamics/friction_compensation.hpp"
#include "wit/control/gravity/gravity_feedforward.hpp"
#include "wit/control/gravity/gravity_closed_loop.hpp"
#include "wit/control/impedance/joint_impedance.hpp"
#include "wit/control/interfaces/gravity_model.hpp"
#include "wit/control/transition/minimum_jerk.hpp"

#include <cassert>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <vector>

namespace {

class ConstantGravity final : public wit::control::IGravityModel {
 public:
  std::size_t degreesOfFreedom() const noexcept override { return 8; }
  std::vector<double> gravity(const std::vector<double>& position) override {
    assert(position.size() == 8);
    return {0.0, -10.0, -8.0, -2.0, 0.0, 0.0, 0.0, 0.0};
  }
};

}  // namespace

int main() {
  using namespace wit::control;
  GravityFeedforwardController feedforward(
      {6.0, 9.0, 9.0, 3.0, 3.0, 3.0}, 3);
  const auto tff = feedforward.compute(
      {0.0, -1.4, -7.4, -2.0, -0.1, 0.1},
      {0.02, 0.9, 0.9, 0.8, 0.5, 0.8}, -0.02, -0.01);
  assert(std::abs(tff[0]) < 1e-12);
  assert(std::abs(tff[1] - (-1.26)) < 1e-12);
  assert(std::abs(tff[2] - (-6.66)) < 1e-12);
  assert(std::abs(tff[3] - (-1.63)) < 1e-12);

  GravityClosedLoopConfig closed_config;
  closed_config.kp = std::vector<double>(6, 2.0);
  closed_config.kd = std::vector<double>(6, 1.0);
  closed_config.target_scales = {0.02, 0.90, 0.90, 0.80, 0.50, 0.80};
  closed_config.torque_limits = {6.0, 9.0, 9.0, 3.0, 3.0, 3.0};
  GravityClosedLoopController closed(
      closed_config, std::make_unique<ConstantGravity>());
  const std::vector<double> closed_position(6, 0.0);
  const std::vector<double> closed_velocity(6, 0.0);
  closed.reset(closed_position);
  GravityClosedLoopOutput closed_output;
  for (int cycle = 1; cycle <= 500; ++cycle) {
    closed_output = closed.update(
        closed_position, closed_velocity, 0.005, cycle * 0.005);
  }
  assert(std::abs(closed_output.applied_scales[1] - 0.90) < 1e-12);
  assert(std::abs(closed_output.torque_ff[1] + 9.0) < 1e-12);
  assert(closed_output.j4_hold_active);
  assert(closed_output.kp[3] > 2.0);
  assert(closed_output.kd[3] > 1.0);

  auto preload_config = closed_config;
  preload_config.preload_target_scales = true;
  preload_config.j4_auto_lock = false;
  GravityClosedLoopController preloaded(
      preload_config, std::make_unique<ConstantGravity>());
  preloaded.reset(closed_position);
  const auto preload_output = preloaded.update(
      closed_position, closed_velocity, 0.0, 0.0);
  assert(preload_output.applied_scales == preload_config.target_scales);
  assert(std::abs(preload_output.torque_ff[1] + 9.0) < 1e-12);

  const auto transition_duration = MinimumJerkTransition::requiredDuration(
      {0.0, -0.4}, {1.0, 0.0}, {0.5, 0.2}, 1.0);
  assert(std::abs(transition_duration - 3.75) < 1e-12);
  MinimumJerkTransition transition(
      {0.0, -0.4}, {1.0, 0.0}, transition_duration);
  const auto transition_start = transition.sample(0.0);
  assert(transition_start.position == std::vector<double>({0.0, -0.4}));
  assert(transition_start.velocity == std::vector<double>({0.0, 0.0}));
  const auto transition_end = transition.sample(transition_duration);
  assert(transition_end.complete);
  assert(std::abs(transition_end.position[0] - 1.0) < 1e-12);
  assert(std::abs(transition_end.position[1]) < 1e-12);
  assert(std::abs(transition_end.velocity[0]) < 1e-12);
  assert(std::abs(transition_end.velocity[1]) < 1e-12);

  MitAutotuner tuner;
  const MitAutotuneParameters initial{18.0, 2.0, 0.80};
  MitAutotuneMetrics steady_error;
  steady_error.mean_signed_settle_error_rad = -0.018;
  steady_error.mean_absolute_settle_error_rad = 0.018;
  steady_error.tracking_rmse_rad = 0.020;
  steady_error.peak_absolute_error_rad = 0.030;
  steady_error.peak_absolute_velocity_rad_s = 0.15;
  steady_error.peak_absolute_torque_nm = 1.8;
  steady_error.mean_model_gravity_nm = -1.7;
  // Keep the endpoint outside precision acceptance while disabling the
  // endpoint-bias branch so this case specifically exercises tau-scale trim.
  steady_error.target_b_mean_signed_error_rad = -0.01;
  steady_error.target_b_mean_absolute_error_rad = 0.01;
  steady_error.target_b_mean_model_gravity_nm = 0.0;
  const auto feedforward_update = tuner.recommend(initial, steady_error);
  assert(feedforward_update.next.gravity_scale > initial.gravity_scale);
  assert(feedforward_update.next.gravity_scale <= 0.82 + 1e-12);

  auto precision_endpoint_error = steady_error;
  precision_endpoint_error.mean_signed_settle_error_rad = 0.0;
  precision_endpoint_error.mean_absolute_settle_error_rad = 0.001;
  precision_endpoint_error.target_b_mean_signed_error_rad = -0.008;
  precision_endpoint_error.target_b_mean_absolute_error_rad = 0.008;
  precision_endpoint_error.target_b_mean_model_gravity_nm = -1.7;
  const auto bias_update = tuner.recommend(initial, precision_endpoint_error);
  assert(bias_update.next.directional_bias_nm <
         initial.directional_bias_nm);
  assert(bias_update.next.directional_bias_nm >= -0.07 - 1e-12);

  MitAutotuneBounds no_bias_bounds;
  no_bias_bounds.directional_bias_min_nm = 0.0;
  no_bias_bounds.directional_bias_max_nm = 0.0;
  MitAutotuner no_bias_tuner(no_bias_bounds);
  MitAutotuneParameters j3_initial{18.0, 2.0, 0.90, 0.0};
  auto j3_endpoint_error = precision_endpoint_error;
  j3_endpoint_error.target_b_mean_model_gravity_nm = -6.0;
  const auto j3_scale_update =
      no_bias_tuner.recommend(j3_initial, j3_endpoint_error);
  assert(j3_scale_update.next.gravity_scale > j3_initial.gravity_scale);
  assert(j3_scale_update.next.directional_bias_nm == 0.0);

  auto oscillating = steady_error;
  oscillating.peak_overshoot_rad = 0.02;
  oscillating.error_zero_crossings = 4;
  const auto damping_update = tuner.recommend(initial, oscillating);
  assert(damping_update.next.kd > initial.kd);
  assert(damping_update.next.gravity_scale == initial.gravity_scale);

  MitAutotuneMetrics accepted;
  accepted.mean_signed_settle_error_rad = 0.001;
  accepted.mean_absolute_settle_error_rad = 0.002;
  accepted.tracking_rmse_rad = 0.010;
  accepted.peak_absolute_error_rad = 0.020;
  accepted.peak_overshoot_rad = 0.002;
  accepted.peak_absolute_velocity_rad_s = 0.12;
  accepted.peak_absolute_torque_nm = 1.7;
  accepted.mean_model_gravity_nm = -1.7;
  accepted.target_b_mean_signed_error_rad = 0.0004;
  accepted.target_b_mean_absolute_error_rad = 0.0004;
  accepted.target_b_mean_model_gravity_nm = -1.7;
  const auto converged = tuner.recommend(initial, accepted);
  assert(converged.converged);

  FrictionCompensator friction(FrictionCompensationConfig{
      {0.20, 0.10}, {0.05, 0.02}, {0.02, 0.02}, {0.30, 0.20}});
  const auto friction_zero = friction.compute({0.0, 0.0});
  assert(std::abs(friction_zero[0]) < 1e-12);
  assert(std::abs(friction_zero[1]) < 1e-12);
  const auto friction_positive = friction.compute({0.10, 0.10});
  const auto friction_negative = friction.compute({-0.10, -0.10});
  assert(friction_positive[0] > 0.0);
  assert(friction_negative[0] < 0.0);
  assert(std::abs(friction_positive[0] + friction_negative[0]) < 1e-12);
  const auto friction_limited = friction.compute({100.0, -100.0});
  assert(std::abs(friction_limited[0] - 0.30) < 1e-12);
  assert(std::abs(friction_limited[1] + 0.20) < 1e-12);

  // HT's two published impedance formulas differ only in where PD is
  // evaluated. The estimated physical torque must remain identical.
  const JointImpedanceInput impedance_input{
      {0.10, -0.20},
      {0.05, -0.10},
      {0.20, -0.10},
      {0.00, 0.05},
      {1.00, -2.00},
      {0.20, -0.10}};
  JointImpedanceController drive_side(JointImpedanceConfig{
      JointPdExecution::drive_side,
      {4.0, 10.0},
      {0.5, 0.8},
      {10.0, 20.0}});
  JointImpedanceController host_side(JointImpedanceConfig{
      JointPdExecution::host_side,
      {4.0, 10.0},
      {0.5, 0.8},
      {10.0, 20.0}});
  const auto drive_output = drive_side.compute(impedance_input);
  const auto host_output = host_side.compute(impedance_input);
  assert(drive_output.kp == std::vector<double>({4.0, 10.0}));
  assert(drive_output.kd == std::vector<double>({0.5, 0.8}));
  assert(host_output.kp == std::vector<double>({0.0, 0.0}));
  assert(host_output.kd == std::vector<double>({0.0, 0.0}));
  for (std::size_t index = 0; index < 2; ++index) {
    assert(std::abs(
        drive_output.estimated_total_torque_nm[index] -
        host_output.estimated_total_torque_nm[index]) < 1e-12);
    assert(std::abs(
        host_output.torque_ff_nm[index] -
        host_output.estimated_total_torque_nm[index]) < 1e-12);
    assert(std::abs(
        drive_output.torque_ff_nm[index] -
        impedance_input.model_feedforward_nm[index] -
        impedance_input.auxiliary_feedforward_nm[index]) < 1e-12);
  }

  return 0;
}

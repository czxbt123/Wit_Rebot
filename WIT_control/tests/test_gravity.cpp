#include "wit/control/commissioning/mit_autotune.hpp"
#include "wit/control/dynamics/friction_compensation.hpp"
#include "wit/control/gravity/gravity_feedforward.hpp"
#include "wit/control/gravity/gravity_closed_loop.hpp"
#include "wit/control/impedance/joint_impedance.hpp"
#include "wit/control/interfaces/gravity_model.hpp"
#include "wit/control/interfaces/kinematics_model.hpp"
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

class IdentityVelocityKinematics final
    : public wit::control::IKinematicsModel {
 public:
  std::size_t degreesOfFreedom() const noexcept override { return 6; }
  std::size_t controlledAxes() const noexcept override { return 6; }
  wit::control::CartesianPose forward(
      const std::vector<double>&) override {
    return {};
  }
  wit::control::KinematicsJacobian jacobian(
      const std::vector<double>& position) override {
    assert(position.size() == 6);
    wit::control::KinematicsJacobian result;
    result.columns = 6;
    result.values.assign(36, 0.0);
    for (std::size_t index = 0; index < 6; ++index) {
      result.values[index * 6 + index] = 1.0;
    }
    return result;
  }
  wit::control::KinematicsIkResult solvePose(
      const std::vector<double>&, const wit::control::CartesianPose&,
      std::size_t, double, double, double) override {
    return {};
  }
  wit::control::KinematicsIkResult solveTranslationOffset(
      const std::vector<double>&, const std::array<double, 3>&,
      std::size_t, double, double, double) override {
    return {};
  }
};

class ZeroDynamics final : public wit::control::IDynamicsModel {
 public:
  std::size_t degreesOfFreedom() const noexcept override { return 6; }
  std::size_t controlledAxes() const noexcept override { return 6; }
  std::vector<double> gravity(
      const std::vector<double>& position) override {
    return std::vector<double>(position.size(), 0.0);
  }
  wit::control::JointSpaceMatrix massMatrix(
      const std::vector<double>&) override {
    return {6, std::vector<double>(36, 0.0)};
  }
  wit::control::JointSpaceMatrix coriolisMatrix(
      const std::vector<double>&,
      const std::vector<double>&) override {
    return {6, std::vector<double>(36, 0.0)};
  }
  std::vector<double> coriolisVector(
      const std::vector<double>& position,
      const std::vector<double>&) override {
    return std::vector<double>(position.size(), 0.0);
  }
  std::vector<double> inertiaTerms(
      const std::vector<double>& position,
      const std::vector<double>&) override {
    return std::vector<double>(position.size(), 0.0);
  }
  std::vector<double> nonlinearEffects(
      const std::vector<double>& position,
      const std::vector<double>&) override {
    return std::vector<double>(position.size(), 0.0);
  }
  std::vector<double> inverseDynamics(
      const std::vector<double>& position,
      const std::vector<double>&,
      const std::vector<double>&) override {
    return std::vector<double>(position.size(), 0.0);
  }
  wit::control::PayloadGravityRegressor payloadGravityRegressor(
      const std::vector<double>& position,
      const std::string&) override {
    return {position.size(), std::vector<double>(position.size() * 4, 0.0)};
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

  // End-effector velocity lock releases when the arm is pushed, follows the
  // measured joints, then captures the new position after it remains quiet.
  auto lock_config = preload_config;
  lock_config.kp = std::vector<double>(6, 8.0);
  lock_config.kd = std::vector<double>(6, 1.0);
  lock_config.target_scales = std::vector<double>(6, 0.0);
  lock_config.torque_limits = std::vector<double>(6, 20.0);
  lock_config.velocity_lock_enabled = true;
  lock_config.velocity_lock_ki = std::vector<double>(6, 1.0);
  lock_config.velocity_lock_integral_limits_nm =
      std::vector<double>(6, 0.3);
  lock_config.velocity_lock_bias_preload_scales =
      std::vector<double>(6, 0.0);
  lock_config.pd_execution = JointPdExecution::drive_side;
  GravityClosedLoopController lock(
      lock_config, std::make_unique<ConstantGravity>(),
      std::make_unique<IdentityVelocityKinematics>());
  lock.reset(closed_position);

  GravityClosedLoopOutput lock_output;
  // Startup captures the initial lock. The minimum hold duration then
  // elapses independently before a manual push can release that lock.
  for (int cycle = 1; cycle <= 15; ++cycle) {
    lock_output = lock.update(
        closed_position, closed_velocity, 0.05, cycle * 0.05);
  }
  assert(!lock_output.velocity_lock_startup);
  assert(!lock_output.velocity_lock_following);

  auto moved_position = closed_position;
  auto moved_velocity = closed_velocity;
  moved_position[0] = 0.05;
  moved_velocity[0] = 0.10;
  lock_output = lock.update(
      moved_position, moved_velocity, 0.05, 0.80);
  assert(lock_output.velocity_lock_following);
  assert(lock_output.target_position == moved_position);
  assert(lock_output.kp == lock_config.kp);
  assert(lock_output.kd == lock_config.kd);

  moved_velocity[0] = 0.0;
  for (int cycle = 0; cycle < 5; ++cycle) {
    lock_output = lock.update(
        moved_position, moved_velocity, 0.05, 0.85 + cycle * 0.05);
  }
  assert(!lock_output.velocity_lock_following);
  assert(lock_output.target_position == moved_position);

  auto displaced_after_lock = moved_position;
  displaced_after_lock[0] += 0.01;
  lock_output = lock.update(
      displaced_after_lock, closed_velocity, 0.05, 1.10);
  assert(!lock_output.velocity_lock_following);
  assert(lock_output.target_position == moved_position);
  assert(lock_output.velocity_lock_integral_nm[0] < 0.0);

  // Respect the minimum hold interval after relocking, too.
  lock_output = lock.update(
      displaced_after_lock, closed_velocity, 0.05, 1.15);
  assert(!lock_output.velocity_lock_following);

  // Continuous drift cannot keep FOLLOW active forever. The controller first
  // enters damping-only BRAKING, then captures the stopped position.
  auto drifting_position = displaced_after_lock;
  drifting_position[0] += 0.05;
  lock_output = lock.update(
      drifting_position, closed_velocity, 0.05, 1.20);
  assert(lock_output.velocity_lock_following);
  for (int cycle = 1; cycle <= 16; ++cycle) {
    drifting_position[0] += 0.005;
    lock_output = lock.update(
        drifting_position, closed_velocity, 0.05, 1.20 + cycle * 0.05);
  }
  assert(!lock_output.velocity_lock_following);
  assert(lock_output.velocity_lock_braking);
  for (int cycle = 1; cycle <= 10; ++cycle) {
    lock_output = lock.update(
        drifting_position, closed_velocity, 0.05, 2.00 + cycle * 0.05);
  }
  assert(!lock_output.velocity_lock_braking);
  const auto captured_position = lock_output.target_position;
  lock_output = lock.update(
      drifting_position, closed_velocity, 0.05, 2.55);
  assert(!lock_output.velocity_lock_following);
  assert(lock_output.target_position == captured_position);

  // Contact-aware FOLLOW requires a sustained external torque residual. Once
  // that residual disappears, it immediately enters damping-only BRAKING.
  // The lock reference is captured only after motion has settled.
  auto contact_config = lock_config;
  contact_config.velocity_lock_startup_duration_s = 0.10;
  contact_config.velocity_lock_minimum_hold_duration_s = 0.0;
  contact_config.external_contact_detection_enabled = true;
  contact_config.external_contact_thresholds_nm =
      std::vector<double>(6, 0.5);
  contact_config.external_contact_bias_limits_nm =
      std::vector<double>(6, 1.0);
  contact_config.velocity_lock_braking_kd =
      std::vector<double>(6, 2.0);
  contact_config.velocity_lock_joint_relock_speed_limits_rad_s =
      std::vector<double>(6, 0.005);
  contact_config.external_contact_on_duration_s = 0.04;
  contact_config.external_contact_off_duration_s = 0.08;
  GravityClosedLoopController contact_lock(
      contact_config, std::make_unique<ConstantGravity>(),
      std::make_unique<IdentityVelocityKinematics>(),
      std::make_unique<ZeroDynamics>());
  contact_lock.reset(closed_position);
  const std::vector<double> no_external_torque(6, 0.0);
  for (int cycle = 1; cycle <= 2; ++cycle) {
    lock_output = contact_lock.update(
        closed_position, closed_velocity, no_external_torque,
        0.05, cycle * 0.05);
  }
  auto contact_position = closed_position;
  contact_position[0] = 0.01;
  auto contact_torque = no_external_torque;
  contact_torque[0] = -1.0;
  lock_output = contact_lock.update(
      contact_position, moved_velocity, contact_torque, 0.05, 0.15);
  assert(lock_output.external_contact_active);
  assert(lock_output.velocity_lock_following);

  for (int cycle = 1; cycle <= 3; ++cycle) {
    contact_position[0] += 0.005;
    lock_output = contact_lock.update(
        contact_position, moved_velocity, no_external_torque,
        0.05, 0.15 + cycle * 0.05);
  }
  assert(!lock_output.external_contact_active);
  assert(!lock_output.velocity_lock_following);
  assert(lock_output.velocity_lock_braking);
  assert(lock_output.kp == std::vector<double>(6, 0.0));
  assert(lock_output.kd == contact_config.velocity_lock_braking_kd);
  auto braking_position = contact_position;
  braking_position[0] += 0.01;
  lock_output = contact_lock.update(
      braking_position, moved_velocity, no_external_torque,
      0.05, 0.35);
  assert(lock_output.velocity_lock_braking);
  assert(lock_output.target_position == braking_position);

  // TCP motion can cancel even while an individual joint is still moving.
  // Exceeding the per-joint threshold must keep BRAKING active beyond the
  // configured timeout; timeout alone must never capture a moving arm.
  auto residual_joint_velocity = closed_velocity;
  residual_joint_velocity[0] = 0.01;
  for (int cycle = 1; cycle <= 10; ++cycle) {
    // Release speed is calculated from encoder displacements.
    braking_position[0] += 0.05 * residual_joint_velocity[0];
    lock_output = contact_lock.update(
        braking_position, residual_joint_velocity, no_external_torque,
        0.05, 0.35 + cycle * 0.05);
  }
  assert(lock_output.velocity_lock_braking);
  for (int cycle = 1; cycle <= 8; ++cycle) {
    lock_output = contact_lock.update(
        braking_position, closed_velocity, no_external_torque,
        0.05, 0.85 + cycle * 0.05);
  }
  assert(!lock_output.velocity_lock_braking);
  assert(lock_output.target_position == braking_position);

  // A learned positive model-minus-motor bias must be preloaded with the
  // opposite sign when BRAKING captures LOCKED. This prevents the new hold
  // from rebuilding the same static correction through position error.
  auto preload_bias_config = contact_config;
  preload_bias_config.external_contact_thresholds_nm =
      std::vector<double>(6, 10.0);
  preload_bias_config.external_contact_bias_limits_nm =
      std::vector<double>(6, 2.0);
  preload_bias_config.external_contact_bias_adaptation_time_constant_s = 0.01;
  preload_bias_config.velocity_lock_integral_limits_nm =
      std::vector<double>(6, 2.0);
  preload_bias_config.velocity_lock_bias_preload_scales =
      std::vector<double>(6, 1.0);
  GravityClosedLoopController preload_bias_lock(
      preload_bias_config, std::make_unique<ConstantGravity>(),
      std::make_unique<IdentityVelocityKinematics>(),
      std::make_unique<ZeroDynamics>());
  preload_bias_lock.reset(closed_position);
  const std::vector<double> positive_static_residual(6, -1.0);
  for (int cycle = 1; cycle <= 12; ++cycle) {
    lock_output = preload_bias_lock.update(
        closed_position, closed_velocity, positive_static_residual,
        0.05, cycle * 0.05);
  }
  auto preload_bias_position = closed_position;
  auto preload_bias_velocity = closed_velocity;
  preload_bias_position[0] = 0.02;
  preload_bias_velocity[0] = 0.10;
  const std::vector<double> strong_contact_torque(6, -25.0);
  lock_output = preload_bias_lock.update(
      preload_bias_position, preload_bias_velocity, strong_contact_torque,
      0.05, 0.65);
  lock_output = preload_bias_lock.update(
      preload_bias_position, preload_bias_velocity, strong_contact_torque,
      0.05, 0.70);
  assert(lock_output.velocity_lock_following);
  for (int cycle = 1; cycle <= 3; ++cycle) {
    lock_output = preload_bias_lock.update(
        preload_bias_position, closed_velocity, positive_static_residual,
        0.05, 0.70 + cycle * 0.05);
  }
  assert(lock_output.velocity_lock_braking);
  for (int cycle = 1; cycle <= 8; ++cycle) {
    lock_output = preload_bias_lock.update(
        preload_bias_position, closed_velocity, positive_static_residual,
        0.05, 0.85 + cycle * 0.05);
  }
  assert(!lock_output.velocity_lock_braking);
  assert(lock_output.velocity_lock_integral_nm[0] < -0.8);

  const auto transition_duration = MinimumJerkTransition::requiredDuration(
      {0.0, -0.4}, {1.0, 0.0}, {0.5, 0.2}, 1.0);
  assert(std::abs(transition_duration - 3.75) < 1e-12);
  const auto acceleration_limited_duration = MinimumJerkTransition::requiredDuration(
      {0.0, -0.4}, {1.0, 0.0}, {0.5, 0.2}, 1.0, 0.25);
  assert(std::abs(acceleration_limited_duration - std::sqrt(40.0 / std::sqrt(3.0))) < 1e-12);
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

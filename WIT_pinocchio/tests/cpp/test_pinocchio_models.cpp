// C++ integration checks for all production Pinocchio model adapters.
#include "wit/pinocchio/dynamics_model.hpp"
#include "wit/pinocchio/gravity_model.hpp"
#include "wit/pinocchio/kinematics_model.hpp"
#include "wit/control/kinematics/cartesian_endpoint_trim.hpp"

#include <cassert>
#include <cmath>
#include <stdexcept>
#include <vector>

int main() {
  wit::pinocchio::PinocchioGravityModel model(WIT_TEST_URDF_PATH);
  assert(model.degreesOfFreedom() > 0);
  const auto gravity = model.gravity(
      std::vector<double>(model.degreesOfFreedom(), 0.0));
  assert(gravity.size() == model.degreesOfFreedom());
  for (const auto value : gravity) assert(std::isfinite(value));

  wit::pinocchio::PinocchioKinematicsModel kinematics(
      WIT_TEST_URDF_PATH, "end_link", 6);
  const std::vector<double> seed{0.0, -0.5, -1.0, 0.0, 0.0, 0.0};
  const auto start_pose = kinematics.forward(seed);
  const auto jacobian = kinematics.jacobian(seed);
  assert(jacobian.columns == 6);
  assert(jacobian.values.size() == 36);
  for (const auto value : jacobian.values) assert(std::isfinite(value));
  const auto ik = kinematics.solveTranslationOffset(
      seed, {0.002, 0.0, 0.0});
  assert(ik.success);
  assert(ik.position.size() == 6);
  const auto end_pose = kinematics.forward(ik.position);
  assert(std::abs(
      end_pose.translation[0] - start_pose.translation[0] - 0.002) < 2e-4);
  assert(std::abs(end_pose.translation[1] - start_pose.translation[1]) < 2e-4);
  assert(std::abs(end_pose.translation[2] - start_pose.translation[2]) < 2e-4);
  for (std::size_t index = 0; index < start_pose.rotation.size(); ++index) {
    assert(std::abs(end_pose.rotation[index] - start_pose.rotation[index]) <
           2e-4);
  }

  auto absolute_target = start_pose;
  absolute_target.translation[1] += 0.001;
  const auto absolute_ik = kinematics.solvePose(seed, absolute_target);
  assert(absolute_ik.success);
  const auto absolute_pose = kinematics.forward(absolute_ik.position);
  assert(std::abs(absolute_pose.translation[0] -
                  absolute_target.translation[0]) < 2e-4);
  assert(std::abs(absolute_pose.translation[1] -
                  absolute_target.translation[1]) < 2e-4);
  assert(std::abs(absolute_pose.translation[2] -
                  absolute_target.translation[2]) < 2e-4);

  // 使用真实URDF验证笛卡尔外环：模拟电机存在固定关节静差，控制器必须
  // 通过累积命令偏置把实际末端重新带回目标，而不是重复发送原IK结果。
  wit::control::CartesianEndpointTrim endpoint_trim(
      {0.25, 0.002, 0.02, 0.0001});
  endpoint_trim.reset(6);
  const std::vector<double> simulated_servo_bias{
      0.0, 0.006, -0.010, -0.008, 0.0, 0.0};
  std::vector<double> simulated_actual = absolute_ik.position;
  for (std::size_t index = 0; index < simulated_actual.size(); ++index)
  {
    simulated_actual[index] -= simulated_servo_bias[index];
  }
  const std::vector<double> broad_lower_limits(6, -10.0);
  const std::vector<double> broad_upper_limits(6, 10.0);
  for (int iteration = 0; iteration < 30; ++iteration)
  {
    const auto result = endpoint_trim.update(
        kinematics, absolute_ik.position, simulated_actual,
        absolute_target, broad_lower_limits, broad_upper_limits);
    assert(result.ik_success);
    for (std::size_t index = 0; index < simulated_actual.size(); ++index)
    {
      simulated_actual[index] = absolute_ik.position[index] +
          endpoint_trim.trim()[index] - simulated_servo_bias[index];
    }
  }
  const auto corrected_pose = kinematics.forward(simulated_actual);
  double corrected_position_error_squared = 0.0;
  for (std::size_t index = 0; index < 3; ++index)
  {
    const auto error = corrected_pose.translation[index] -
        absolute_target.translation[index];
    corrected_position_error_squared += error * error;
  }
  assert(std::sqrt(corrected_position_error_squared) < 2e-4);

  auto invalid_target = start_pose;
  invalid_target.rotation[0] = 2.0;
  bool invalid_rotation_rejected = false;
  try {
    (void)kinematics.solvePose(seed, invalid_target);
  } catch (const std::invalid_argument&) {
    invalid_rotation_rejected = true;
  }
  assert(invalid_rotation_rejected);

  wit::pinocchio::PinocchioDynamicsModel dynamics(
      WIT_TEST_URDF_PATH, 6);
  const std::vector<double> zero_velocity(6, 0.0);
  const std::vector<double> zero_acceleration(6, 0.0);
  const auto dynamics_gravity = dynamics.gravity(seed);
  const auto nonlinear = dynamics.nonlinearEffects(seed, zero_velocity);
  const auto inverse = dynamics.inverseDynamics(
      seed, zero_velocity, zero_acceleration);
  assert(dynamics_gravity.size() == 6);
  assert(nonlinear.size() == 6);
  assert(inverse.size() == 6);
  for (std::size_t index = 0; index < 6; ++index) {
    assert(std::abs(dynamics_gravity[index] - nonlinear[index]) < 1e-10);
    assert(std::abs(dynamics_gravity[index] - inverse[index]) < 1e-10);
  }

  const auto mass_matrix = dynamics.massMatrix(seed);
  assert(mass_matrix.dimension == 6);
  assert(mass_matrix.values.size() == 36);
  for (std::size_t row = 0; row < 6; ++row) {
    assert(mass_matrix.at(row, row) > 0.0);
    for (std::size_t column = 0; column < 6; ++column) {
      assert(std::isfinite(mass_matrix.at(row, column)));
      assert(std::abs(
          mass_matrix.at(row, column) - mass_matrix.at(column, row)) < 1e-10);
    }
  }

  wit::control::PayloadInertia payload;
  payload.frame = "end_link";
  payload.mass_kg = 0.5;
  payload.center_of_mass_m = {0.05, 0.0, 0.0};
  payload.inertia_kg_m2 = {
      0.001, 0.0, 0.0,
      0.0, 0.001, 0.0,
      0.0, 0.0, 0.001};
  wit::pinocchio::PinocchioDynamicsModel loaded_dynamics(
      WIT_TEST_URDF_PATH, 6, payload);
  const auto loaded_gravity = loaded_dynamics.gravity(seed);
  double payload_delta = 0.0;
  for (std::size_t index = 0; index < 6; ++index) {
    payload_delta += std::abs(loaded_gravity[index] - dynamics_gravity[index]);
  }
  assert(payload_delta > 1e-4);
  return 0;
}

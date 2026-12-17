// C++ integration checks for all production Pinocchio model adapters.
#include "wit/pinocchio/dynamics_model.hpp"
#include "wit/pinocchio/gravity_model.hpp"
#include "wit/pinocchio/kinematics_model.hpp"
#include "wit/control/kinematics/cartesian_endpoint_trim.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <fstream>
#include <iterator>
#include <stdexcept>
#include <vector>

int main(int argc, char** argv) {
  const char* urdf_path = argc > 1 ? argv[1] : WIT_TEST_URDF_PATH;
  wit::pinocchio::PinocchioGravityModel model(urdf_path);
  assert(model.degreesOfFreedom() > 0);
  const auto gravity = model.gravity(
      std::vector<double>(model.degreesOfFreedom(), 0.0));
  assert(gravity.size() == model.degreesOfFreedom());
  for (const auto value : gravity) assert(std::isfinite(value));

  wit::pinocchio::PinocchioKinematicsModel kinematics(
      urdf_path, "tcp_link", 6);
  std::ifstream urdf_stream(urdf_path);
  assert(urdf_stream.good());
  const std::string urdf_xml{
      std::istreambuf_iterator<char>(urdf_stream),
      std::istreambuf_iterator<char>()};
  wit::pinocchio::PinocchioKinematicsModel xml_kinematics(
      urdf_xml, "tcp_link", 6, wit::pinocchio::UrdfSource::xml);
  const double direction = argc > 1 ? 1.0 : -1.0;
  const std::vector<double> seed{0.0, 0.5 * direction, direction, 0.0, 0.0, 0.0};
  const auto start_pose = kinematics.forward(seed);
  const auto xml_start_pose = xml_kinematics.forward(seed);
  for (std::size_t index = 0; index < 3; ++index) {
    assert(std::abs(start_pose.translation[index] -
                    xml_start_pose.translation[index]) < 1e-12);
  }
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
      urdf_path, 6);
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

  const std::vector<double> test_velocity{
      0.10, -0.15, 0.20, -0.05, 0.08, -0.12};
  const std::vector<double> test_acceleration{
      0.30, -0.20, 0.10, 0.05, -0.08, 0.12};
  const auto coriolis_matrix =
      dynamics.coriolisMatrix(seed, test_velocity);
  const auto coriolis_vector =
      dynamics.coriolisVector(seed, test_velocity);
  const auto inertia_terms =
      dynamics.inertiaTerms(seed, test_acceleration);
  const auto moving_nonlinear =
      dynamics.nonlinearEffects(seed, test_velocity);
  const auto moving_inverse = dynamics.inverseDynamics(
      seed, test_velocity, test_acceleration);
  assert(coriolis_matrix.dimension == 6);
  assert(coriolis_matrix.values.size() == 36);
  assert(coriolis_vector.size() == 6);
  assert(inertia_terms.size() == 6);
  for (std::size_t row = 0; row < 6; ++row) {
    double matrix_vector = 0.0;
    for (std::size_t column = 0; column < 6; ++column) {
      assert(std::isfinite(coriolis_matrix.at(row, column)));
      matrix_vector +=
          coriolis_matrix.at(row, column) * test_velocity[column];
    }
    assert(std::abs(matrix_vector - coriolis_vector[row]) < 1e-10);
    assert(std::abs(
        moving_nonlinear[row] -
        dynamics_gravity[row] - coriolis_vector[row]) < 1e-9);
    assert(std::abs(
        moving_inverse[row] -
        moving_nonlinear[row] - inertia_terms[row]) < 1e-9);
  }

  wit::control::PayloadInertia payload;
  payload.frame = "tcp_link";
  payload.mass_kg = 0.5;
  payload.center_of_mass_m = {0.05, 0.0, 0.0};
  payload.inertia_kg_m2 = {
      0.001, 0.0, 0.0,
      0.0, 0.001, 0.0,
      0.0, 0.0, 0.001};
  wit::pinocchio::PinocchioDynamicsModel loaded_dynamics(
      urdf_path, 6, payload);
  const auto loaded_gravity = loaded_dynamics.gravity(seed);
  double payload_delta = 0.0;
  for (std::size_t index = 0; index < 6; ++index) {
    payload_delta += std::abs(loaded_gravity[index] - dynamics_gravity[index]);
  }
  assert(payload_delta > 1e-4);

  // The gravity regressor must reproduce the exact torque contribution of a
  // static payload from [mass, mass*cx, mass*cy, mass*cz].
  const auto payload_regressor =
      dynamics.payloadGravityRegressor(seed, "tcp_link");
  assert(payload_regressor.rows == 6);
  const std::array<double, 4> payload_parameters{
      payload.mass_kg,
      payload.mass_kg * payload.center_of_mass_m[0],
      payload.mass_kg * payload.center_of_mass_m[1],
      payload.mass_kg * payload.center_of_mass_m[2]};
  for (std::size_t row = 0; row < 6; ++row) {
    double predicted_payload_torque = 0.0;
    for (std::size_t column = 0; column < 4; ++column) {
      predicted_payload_torque +=
          payload_regressor.at(row, column) * payload_parameters[column];
    }
    assert(std::abs(
        dynamics_gravity[row] + predicted_payload_torque -
        loaded_gravity[row]) < 1e-9);
  }

  // The lightweight gravity adapter used by witd must apply the identical
  // payload, not only the full dynamics API used by offline checks.
  wit::pinocchio::PinocchioGravityModel loaded_gravity_model(
      urdf_path, payload);
  std::vector<double> full_seed(
      loaded_gravity_model.degreesOfFreedom(), 0.0);
  std::copy(seed.begin(), seed.end(), full_seed.begin());
  const auto unloaded_gravity = model.gravity(full_seed);
  const auto loaded_gravity_only = loaded_gravity_model.gravity(full_seed);
  double gravity_adapter_delta = 0.0;
  for (std::size_t index = 0; index < 6; ++index) {
    gravity_adapter_delta +=
        std::abs(loaded_gravity_only[index] - unloaded_gravity[index]);
  }
  assert(gravity_adapter_delta > 1e-4);
  return 0;
}

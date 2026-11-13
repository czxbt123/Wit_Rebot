#include "wit/pinocchio/gravity_model.hpp"
#include "wit/pinocchio/kinematics_model.hpp"
#include "wit/control/gravity_model.hpp"
#include "wit/control/kinematics_model.hpp"

#include <cassert>
#include <cmath>
#include <stdexcept>
#include <type_traits>
#include <vector>

int main() {
  static_assert(std::is_same_v<wit::control::PinocchioGravityModel,
                               wit::pinocchio::PinocchioGravityModel>);
  static_assert(std::is_same_v<wit::control::PinocchioKinematicsModel,
                               wit::pinocchio::PinocchioKinematicsModel>);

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

  auto invalid_target = start_pose;
  invalid_target.rotation[0] = 2.0;
  bool invalid_rotation_rejected = false;
  try {
    (void)kinematics.solvePose(seed, invalid_target);
  } catch (const std::invalid_argument&) {
    invalid_rotation_rejected = true;
  }
  assert(invalid_rotation_rejected);
  return 0;
}

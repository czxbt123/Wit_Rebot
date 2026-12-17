#include "wit/control/kinematics/cartesian_endpoint_trim.hpp"
#include "wit/control/position/posvel_gravity_feedforward.hpp"

#include <cassert>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace {

class FakeKinematics final : public wit::control::IKinematicsModel
{
 public:
  std::size_t degreesOfFreedom() const noexcept override { return 2; }
  std::size_t controlledAxes() const noexcept override { return 2; }

  wit::control::CartesianPose forward(
      const std::vector<double>& position) override
  {
    wit::control::CartesianPose pose;
    pose.translation = {position.at(0), position.at(1), 0.0};
    pose.rotation = {1.0, 0.0, 0.0,
                     0.0, 1.0, 0.0,
                     0.0, 0.0, 1.0};
    return pose;
  }

  wit::control::KinematicsJacobian jacobian(
      const std::vector<double>&) override
  {
    return {};
  }

  wit::control::KinematicsIkResult solvePose(
      const std::vector<double>&,
      const wit::control::CartesianPose& target,
      std::size_t,
      double,
      double,
      double) override
  {
    return {{target.translation[0], target.translation[1]}, true, 0.0, 3};
  }

  wit::control::KinematicsIkResult solveTranslationOffset(
      const std::vector<double>&,
      const std::array<double, 3>&,
      std::size_t,
      double,
      double,
      double) override
  {
    return {};
  }
};

}  // namespace

int main()
{
  FakeKinematics model;
  wit::control::CartesianEndpointTrim trim(
      {0.25, 0.002, 0.02, 0.0002});
  trim.reset(2);

  wit::control::CartesianPose target;
  target.translation = {0.10, -0.10, 0.0};
  target.rotation = {1.0, 0.0, 0.0,
                     0.0, 1.0, 0.0,
                     0.0, 0.0, 1.0};
  const std::vector<double> nominal{0.10, -0.10};
  const std::vector<double> actual{0.09, -0.08};
  const std::vector<double> lower{-1.0, -0.101};
  const std::vector<double> upper{1.0, 1.0};

  const auto first = trim.update(
      model, nominal, actual, target, lower, upper);
  assert(first.ik_success);
  assert(first.updated);
  assert(first.ik_iterations == 3);
  assert(std::abs(trim.trim()[0] - 0.002) < 1.0e-12);
  assert(std::abs(trim.trim()[1] + 0.002) < 1.0e-12);
  trim.limitTrimToCommandBounds(nominal, lower, upper);
  // J2接近下限，累计偏置必须被关节安全边界截断到-0.001 rad。
  assert(std::abs(trim.trim()[1] + 0.001) < 1.0e-12);

  for (int iteration = 0; iteration < 20; ++iteration)
  {
    (void)trim.update(model, nominal, actual, target, lower, upper);
    trim.limitTrimToCommandBounds(nominal, lower, upper);
  }
  assert(std::abs(trim.trim()[0] - 0.02) < 1.0e-12);
  assert(std::abs(trim.trim()[1] + 0.001) < 1.0e-12);

  // Axis masks keep compensation out of joints that were not selected by
  // the active robot's POS_VEL profile.
  wit::control::CartesianEndpointTrim masked_trim(
      {0.25, 0.002, 0.02, 0.0002, {true, false}});
  masked_trim.reset(2);
  const auto masked = masked_trim.update(
      model, nominal, actual, target, lower, upper);
  assert(masked.ik_success);
  assert(masked.updated);
  assert(std::abs(masked_trim.trim()[0] - 0.002) < 1.0e-12);
  assert(std::abs(masked_trim.trim()[1]) < 1.0e-12);

  // Per-axis deadbands allow coarse-feedback load-bearing joints to stop
  // searching while low-load joints can still cross one encoder count.
  wit::control::CartesianEndpointTrim per_axis_deadband(
      {1.0, 0.02, 0.10, 0.0001,
       {true, true}, {0.005, 0.020}});
  per_axis_deadband.reset(2);
  const auto per_axis_result = per_axis_deadband.updateJointTracking(
      {0.01, 0.01}, {0.0, 0.0}, lower, upper);
  assert(per_axis_result.updated);
  assert(std::abs(per_axis_deadband.trim()[0] - 0.01) < 1.0e-12);
  assert(std::abs(per_axis_deadband.trim()[1]) < 1.0e-12);

  // At a nominal lower joint limit a negative trim must remain available to
  // cancel a positive feed-forward term. Runtime clamps the final composed
  // command to the physical limits.
  wit::control::CartesianEndpointTrim boundary_trim(
      {1.0, 0.02, 0.10, 0.0001, {true, false}});
  boundary_trim.reset(2);
  const auto boundary_result = boundary_trim.updateJointTracking(
      {0.0, 0.0}, {0.01, 0.0}, {0.0, -1.0}, upper);
  assert(boundary_result.updated);
  assert(std::abs(boundary_trim.trim()[0] + 0.01) < 1.0e-12);

  // A stuck encoder at the lower stop must not carry a hidden negative
  // correction into a subsequent move, regardless of the requested speed.
  wit::control::CartesianEndpointTrim bounded({0.01, 0.0002, 0.1, 0.0007});
  const std::vector<double> low{0.0};
  const std::vector<double> high{2.0};
  for (const auto speed : {0.5, 0.7, 0.8, 1.0, 1.5})
  {
    bounded.reset(1);
    for (int sample = 0; sample < 1000; ++sample)
    {
      bounded.updateJointTracking(low, {0.0012}, low, high);
      bounded.limitTrimToCommandBounds(low, low, high);
    }
    bounded.limitTrimToCommandBounds({speed * 0.005}, low, high);
    if (bounded.trim().front() != 0.0)
    {
      throw std::runtime_error("saturated position accumulated hidden tracking trim");
    }
  }
  bounded.applySelectedDelta(low, {-0.04}, low, high);
  bounded.limitTrimToCommandBounds({0.015}, low, high);
  if (std::abs(bounded.trim().front() + 0.015) > 1.0e-12)
  {
    throw std::runtime_error("command bound discarded usable feed-forward cancellation");
  }

  // The same bounded controller also works while the nominal target moves.
  // Runtime supplies the instantaneous target pose on every update, so the
  // correction starts before the final endpoint is reached.
  wit::control::CartesianEndpointTrim continuous_trim(
      {0.25, 0.002, 0.02, 0.0002, {true, false}});
  continuous_trim.reset(2);
  for (int sample = 1; sample <= 4; ++sample)
  {
    const std::vector<double> moving_nominal{
        0.02 * sample, -0.01 * sample};
    const std::vector<double> lagging_actual{
        moving_nominal[0] - 0.01, moving_nominal[1]};
    const auto result = continuous_trim.updateJointTracking(
        moving_nominal, lagging_actual, lower, upper);
    assert(result.ik_success);
    assert(result.updated);
  }
  assert(std::abs(continuous_trim.trim()[0] - 0.008) < 1.0e-12);
  assert(std::abs(continuous_trim.trim()[1]) < 1.0e-12);

  // Endpoint lattice selection searches neighbouring feedback counts in TCP
  // space and the selected displacement is added without removing the
  // already learned continuous trim.
  const auto quantized = wit::control::optimizeQuantizedEndpoint(
      model, {{0.01, 0.01}, 1, 0.01, -0.00005},
      {0.11, -0.09}, target, lower, upper);
  assert(quantized.improved);
  assert(std::abs(quantized.position[0] - 0.10) < 1.0e-12);
  assert(std::abs(quantized.position[1] + 0.10) < 1.0e-12);
  assert(quantized.position_error_m < 1.0e-12);
  const auto trim_before_selection = continuous_trim.trim();
  continuous_trim.applySelectedDelta(
      nominal, {-0.01, -0.01}, lower, upper);
  assert(std::abs(
      continuous_trim.trim()[0] - (trim_before_selection[0] - 0.01)) <
      1.0e-12);
  // The mask keeps J2 unchanged.
  assert(std::abs(continuous_trim.trim()[1]) < 1.0e-12);

  // POS_VEL drives cannot accept torque feed-forward.  The calibrated
  // compliance converts model gravity into a bounded position offset.
  wit::control::PosVelGravityFeedforward gravity_position_ff(
      {{0.01, 0.02}, {0.05, 0.03}});
  const auto gravity_offset = gravity_position_ff.compute({2.0, -4.0});
  assert(std::abs(gravity_offset[0] - 0.02) < 1.0e-12);
  assert(std::abs(gravity_offset[1] + 0.03) < 1.0e-12);
  return 0;
}

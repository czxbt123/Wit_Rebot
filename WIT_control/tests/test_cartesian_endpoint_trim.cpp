#include "wit/control/kinematics/cartesian_endpoint_trim.hpp"

#include <cassert>
#include <cmath>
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
  // J2接近下限，累计偏置必须被关节安全边界截断到-0.001 rad。
  assert(std::abs(trim.trim()[1] + 0.001) < 1.0e-12);

  for (int iteration = 0; iteration < 20; ++iteration)
  {
    (void)trim.update(model, nominal, actual, target, lower, upper);
  }
  assert(std::abs(trim.trim()[0] - 0.02) < 1.0e-12);
  assert(std::abs(trim.trim()[1] + 0.001) < 1.0e-12);
  return 0;
}

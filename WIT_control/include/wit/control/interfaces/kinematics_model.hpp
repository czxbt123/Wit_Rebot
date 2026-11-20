#pragma once

#include <array>
#include <cstddef>
#include <vector>

namespace wit::control {

struct CartesianPose {
  std::array<double, 3> translation{};
  // Row-major world-to-end rotation matrix.
  std::array<double, 9> rotation{};
};

struct KinematicsIkResult {
  std::vector<double> position;
  bool success{false};
  double error_norm{};
  std::size_t iterations{};
};

// Geometric Jacobian expressed in the base-aligned frame at the configured
// end-effector. Rows are [linear xyz, angular xyz], stored row-major.
struct KinematicsJacobian
{
  std::size_t columns{};
  std::vector<double> values;

  double at(std::size_t row, std::size_t column) const
  {
    return values.at(row * columns + column);
  }
};

class IKinematicsModel {
 public:
  virtual ~IKinematicsModel() = default;
  virtual std::size_t degreesOfFreedom() const noexcept = 0;
  virtual std::size_t controlledAxes() const noexcept = 0;
  virtual CartesianPose forward(const std::vector<double>& position) = 0;
  virtual KinematicsJacobian jacobian(
      const std::vector<double>& position) = 0;
  virtual KinematicsIkResult solvePose(
      const std::vector<double>& seed,
      const CartesianPose& target,
      std::size_t max_iterations = 500,
      double tolerance = 1.0e-4,
      double damping = 1.0e-6,
      double step_size = 0.5) = 0;
  virtual KinematicsIkResult solveTranslationOffset(
      const std::vector<double>& seed,
      const std::array<double, 3>& world_delta,
      std::size_t max_iterations = 500,
      double tolerance = 1.0e-4,
      double damping = 1.0e-6,
      double step_size = 0.5) = 0;
};

}  // namespace wit::control

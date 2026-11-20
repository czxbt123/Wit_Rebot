#pragma once

#include "wit/control/interfaces/kinematics_model.hpp"

#include <array>
#include <cstddef>
#include <memory>
#include <string>
#include <vector>

namespace wit::pinocchio {

// Pinocchio FK/IK adapter. It contains no transport, motor, runtime or ROS
// dependency and can therefore be reused by witd, ROS2 and offline tools.
class PinocchioKinematicsModel final : public control::IKinematicsModel {
 public:
  PinocchioKinematicsModel(
      const std::string& urdf_path,
      const std::string& end_frame,
      std::size_t controlled_axes);
  ~PinocchioKinematicsModel() override;

  PinocchioKinematicsModel(const PinocchioKinematicsModel&) = delete;
  PinocchioKinematicsModel& operator=(const PinocchioKinematicsModel&) = delete;

  std::size_t degreesOfFreedom() const noexcept override;
  std::size_t controlledAxes() const noexcept override;
  control::CartesianPose forward(
      const std::vector<double>& position) override;
  control::KinematicsJacobian jacobian(
      const std::vector<double>& position) override;
  control::KinematicsIkResult solvePose(
      const std::vector<double>& seed,
      const control::CartesianPose& target,
      std::size_t max_iterations = 500,
      double tolerance = 1.0e-4,
      double damping = 1.0e-6,
      double step_size = 0.5) override;
  control::KinematicsIkResult solveTranslationOffset(
      const std::vector<double>& seed,
      const std::array<double, 3>& world_delta,
      std::size_t max_iterations = 500,
      double tolerance = 1.0e-4,
      double damping = 1.0e-6,
      double step_size = 0.5) override;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace wit::pinocchio

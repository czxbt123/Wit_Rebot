#pragma once

#include "wit/control/interfaces/dynamics_model.hpp"

#include <cstddef>
#include <memory>
#include <string>
#include <vector>

namespace wit::pinocchio {

// Production dynamics adapter shared by witd, ROS2 and offline checks. It
// performs model calculations only and never opens a transport.
class PinocchioDynamicsModel final : public control::IDynamicsModel
{
 public:
  PinocchioDynamicsModel(
      const std::string& urdf_path,
      std::size_t controlled_axes);
  PinocchioDynamicsModel(
      const std::string& urdf_path,
      std::size_t controlled_axes,
      const control::PayloadInertia& payload);
  ~PinocchioDynamicsModel() override;

  PinocchioDynamicsModel(const PinocchioDynamicsModel&) = delete;
  PinocchioDynamicsModel& operator=(const PinocchioDynamicsModel&) = delete;

  std::size_t degreesOfFreedom() const noexcept override;
  std::size_t controlledAxes() const noexcept override;
  std::vector<double> gravity(
      const std::vector<double>& position) override;
  control::JointSpaceMatrix massMatrix(
      const std::vector<double>& position) override;
  control::JointSpaceMatrix coriolisMatrix(
      const std::vector<double>& position,
      const std::vector<double>& velocity) override;
  std::vector<double> coriolisVector(
      const std::vector<double>& position,
      const std::vector<double>& velocity) override;
  std::vector<double> inertiaTerms(
      const std::vector<double>& position,
      const std::vector<double>& acceleration) override;
  std::vector<double> nonlinearEffects(
      const std::vector<double>& position,
      const std::vector<double>& velocity) override;
  std::vector<double> inverseDynamics(
      const std::vector<double>& position,
      const std::vector<double>& velocity,
      const std::vector<double>& acceleration) override;
  control::PayloadGravityRegressor payloadGravityRegressor(
      const std::vector<double>& position,
      const std::string& frame) override;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace wit::pinocchio

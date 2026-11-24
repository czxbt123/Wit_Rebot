#pragma once

#include "wit/control/interfaces/dynamics_model.hpp"
#include "wit/control/interfaces/gravity_model.hpp"

#include <memory>
#include <string>
#include <vector>

namespace wit::pinocchio {

class PinocchioGravityModel final : public control::IGravityModel {
 public:
  explicit PinocchioGravityModel(const std::string& urdf_path);
  PinocchioGravityModel(
      const std::string& urdf_path,
      const control::PayloadInertia& payload);
  ~PinocchioGravityModel() override;
  PinocchioGravityModel(const PinocchioGravityModel&) = delete;
  PinocchioGravityModel& operator=(const PinocchioGravityModel&) = delete;

  std::size_t degreesOfFreedom() const noexcept override;
  std::vector<double> gravity(
      const std::vector<double>& position) override;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace wit::pinocchio

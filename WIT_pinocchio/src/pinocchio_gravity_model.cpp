// Pinocchio-backed gravity model implementation.
#include "wit/pinocchio/gravity_model.hpp"

#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/model.hpp>
#include <pinocchio/parsers/urdf.hpp>

#include <Eigen/Core>
#include <stdexcept>

namespace wit::pinocchio {

struct PinocchioGravityModel::Impl {
  ::pinocchio::Model model;
  ::pinocchio::Data data;

  explicit Impl(const std::string& urdf_path) : data(model) {
    ::pinocchio::urdf::buildModel(urdf_path, model);
    data = ::pinocchio::Data(model);
  }
};

PinocchioGravityModel::PinocchioGravityModel(const std::string& urdf_path)
    : impl_(std::make_unique<Impl>(urdf_path)) {}

PinocchioGravityModel::~PinocchioGravityModel() = default;

std::size_t PinocchioGravityModel::degreesOfFreedom() const noexcept {
  return static_cast<std::size_t>(impl_->model.nq);
}

std::vector<double> PinocchioGravityModel::gravity(
    const std::vector<double>& position) {
  if (position.size() != degreesOfFreedom()) {
    throw std::invalid_argument("Pinocchio position size mismatch");
  }
  const Eigen::Map<const Eigen::VectorXd> q(position.data(), position.size());
  const auto& torque =
      ::pinocchio::computeGeneralizedGravity(impl_->model, impl_->data, q);
  return {torque.data(), torque.data() + torque.size()};
}

}  // namespace wit::pinocchio

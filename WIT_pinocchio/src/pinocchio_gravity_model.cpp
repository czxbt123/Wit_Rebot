// Pinocchio-backed gravity model implementation.
#include "wit/pinocchio/gravity_model.hpp"

#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/model.hpp>
#include <pinocchio/parsers/urdf.hpp>
#include <pinocchio/spatial/inertia.hpp>

#include <Eigen/Core>
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>
#include <optional>
#include <stdexcept>

namespace wit::pinocchio {
namespace {

void appendPayload(
    ::pinocchio::Model& model,
    const control::PayloadInertia& payload)
{
  const auto finite = [](double value) { return std::isfinite(value); };
  if (payload.frame.empty() || !finite(payload.mass_kg) ||
      payload.mass_kg < 0.0 ||
      !std::all_of(payload.center_of_mass_m.begin(),
                   payload.center_of_mass_m.end(), finite) ||
      !std::all_of(payload.inertia_kg_m2.begin(),
                   payload.inertia_kg_m2.end(), finite))
  {
    throw std::invalid_argument("payload parameters are invalid");
  }

  Eigen::Matrix3d inertia;
  for (Eigen::Index row = 0; row < 3; ++row)
  {
    for (Eigen::Index column = 0; column < 3; ++column)
    {
      inertia(row, column) = payload.inertia_kg_m2[
          static_cast<std::size_t>(row * 3 + column)];
    }
  }
  if (!inertia.isApprox(inertia.transpose(), 1e-12) ||
      Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d>(inertia)
              .eigenvalues().minCoeff() < -1e-12)
  {
    throw std::invalid_argument(
        "payload inertia must be symmetric positive semidefinite");
  }
  if (payload.mass_kg == 0.0)
  {
    return;
  }
  if (!model.existFrame(payload.frame))
  {
    throw std::invalid_argument(
        "URDF has no payload frame named " + payload.frame);
  }

  const auto frame_id = model.getFrameId(payload.frame);
  const auto& frame = model.frames[frame_id];
  const Eigen::Vector3d center_of_mass(
      payload.center_of_mass_m[0],
      payload.center_of_mass_m[1],
      payload.center_of_mass_m[2]);
  model.appendBodyToJoint(
      frame.parentJoint,
      ::pinocchio::Inertia(payload.mass_kg, center_of_mass, inertia),
      frame.placement);
}

}  // namespace

struct PinocchioGravityModel::Impl {
  ::pinocchio::Model model;
  ::pinocchio::Data data;

  explicit Impl(
      const std::string& urdf_path,
      const std::optional<control::PayloadInertia>& payload)
      : data(model) {
    ::pinocchio::urdf::buildModel(urdf_path, model);
    if (payload.has_value())
    {
      appendPayload(model, *payload);
    }
    data = ::pinocchio::Data(model);
  }
};

PinocchioGravityModel::PinocchioGravityModel(const std::string& urdf_path)
    : impl_(std::make_unique<Impl>(urdf_path, std::nullopt)) {}

PinocchioGravityModel::PinocchioGravityModel(
    const std::string& urdf_path,
    const control::PayloadInertia& payload)
    : impl_(std::make_unique<Impl>(urdf_path, payload)) {}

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

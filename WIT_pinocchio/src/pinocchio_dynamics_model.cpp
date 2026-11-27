// Pinocchio-backed rigid-body dynamics implementation.
#include "wit/pinocchio/dynamics_model.hpp"

#include <pinocchio/algorithm/crba.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/model.hpp>
#include <pinocchio/parsers/urdf.hpp>
#include <pinocchio/spatial/inertia.hpp>

#include <Eigen/Core>
#include <Eigen/Eigenvalues>

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>

namespace wit::pinocchio {
namespace {

void requireFinite(const std::vector<double>& values, const char* label)
{
  if (!std::all_of(values.begin(), values.end(),
                   [](double value) { return std::isfinite(value); }))
  {
    throw std::invalid_argument(std::string(label) + " must be finite");
  }
}

void validatePayload(const control::PayloadInertia& payload)
{
  if (payload.frame.empty() || !std::isfinite(payload.mass_kg) ||
      payload.mass_kg < 0.0)
  {
    throw std::invalid_argument("payload frame or mass is invalid");
  }
  if (!std::all_of(
          payload.center_of_mass_m.begin(),
          payload.center_of_mass_m.end(),
          [](double value) { return std::isfinite(value); }) ||
      !std::all_of(
          payload.inertia_kg_m2.begin(),
          payload.inertia_kg_m2.end(),
          [](double value) { return std::isfinite(value); }))
  {
    throw std::invalid_argument("payload inertia values must be finite");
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
  if ((inertia - inertia.transpose()).norm() > 1.0e-10)
  {
    throw std::invalid_argument("payload inertia must be symmetric");
  }
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(inertia);
  if (solver.info() != Eigen::Success ||
      solver.eigenvalues().minCoeff() < -1.0e-12)
  {
    throw std::invalid_argument("payload inertia must be positive semidefinite");
  }
}

}  // namespace

struct PinocchioDynamicsModel::Impl
{
  struct PayloadBasis
  {
    std::array<::pinocchio::Model, 4> models;
    std::array<std::unique_ptr<::pinocchio::Data>, 4> data;

    PayloadBasis(const ::pinocchio::Model& source, const std::string& frame)
        : models{source, source, source, source}
    {
      if (!source.existFrame(frame))
      {
        throw std::invalid_argument(
            "URDF has no payload frame named " + frame);
      }

      const auto frame_id = source.getFrameId(frame);
      const auto& attachment = source.frames[frame_id];
      const std::array<Eigen::Vector3d, 4> centers{
          Eigen::Vector3d::Zero(),
          Eigen::Vector3d::UnitX(),
          Eigen::Vector3d::UnitY(),
          Eigen::Vector3d::UnitZ()};
      for (std::size_t index = 0; index < models.size(); ++index)
      {
        models[index].appendBodyToJoint(
            attachment.parentJoint,
            ::pinocchio::Inertia(
                1.0, centers[index], Eigen::Matrix3d::Zero()),
            attachment.placement);
        data[index] =
            std::make_unique<::pinocchio::Data>(models[index]);
      }
    }
  };

  ::pinocchio::Model model;
  ::pinocchio::Data data;
  std::size_t controlled_axes{};
  Eigen::VectorXd neutral;
  std::map<std::string, std::unique_ptr<PayloadBasis>> payload_bases;

  Impl(
      const std::string& urdf_path,
      std::size_t requested_axes,
      const std::optional<control::PayloadInertia>& payload)
      : data(model)
  {
    ::pinocchio::urdf::buildModel(urdf_path, model);
    controlled_axes = requested_axes;
    if (controlled_axes == 0 ||
        controlled_axes > static_cast<std::size_t>(model.nq) ||
        controlled_axes > static_cast<std::size_t>(model.nv))
    {
      throw std::invalid_argument("controlled-axis count is invalid");
    }
    for (std::size_t index = 0; index < controlled_axes; ++index)
    {
      const auto& joint = model.joints[index + 1];
      if (joint.nq() != 1 || joint.nv() != 1 ||
          static_cast<std::size_t>(joint.idx_q()) != index ||
          static_cast<std::size_t>(joint.idx_v()) != index)
      {
        throw std::invalid_argument(
            "controlled arm must be a scalar joint prefix");
      }
    }

    if (payload.has_value() && payload->mass_kg > 0.0)
    {
      validatePayload(*payload);
      if (!model.existFrame(payload->frame))
      {
        throw std::invalid_argument(
            "URDF has no payload frame named " + payload->frame);
      }
      const auto frame_id = model.getFrameId(payload->frame);
      const auto& frame = model.frames[frame_id];
      Eigen::Matrix3d rotational_inertia;
      for (Eigen::Index row = 0; row < 3; ++row)
      {
        for (Eigen::Index column = 0; column < 3; ++column)
        {
          rotational_inertia(row, column) = payload->inertia_kg_m2[
              static_cast<std::size_t>(row * 3 + column)];
        }
      }
      const Eigen::Vector3d center_of_mass(
          payload->center_of_mass_m[0],
          payload->center_of_mass_m[1],
          payload->center_of_mass_m[2]);
      model.appendBodyToJoint(
          frame.parentJoint,
          ::pinocchio::Inertia(
              payload->mass_kg, center_of_mass, rotational_inertia),
          frame.placement);
    }
    else if (payload.has_value())
    {
      validatePayload(*payload);
    }

    data = ::pinocchio::Data(model);
    neutral = ::pinocchio::neutral(model);
  }

  Eigen::VectorXd fullPosition(const std::vector<double>& position) const
  {
    if (position.size() != controlled_axes)
    {
      throw std::invalid_argument("dynamics position size mismatch");
    }
    requireFinite(position, "dynamics position");
    auto result = neutral;
    for (std::size_t index = 0; index < controlled_axes; ++index)
    {
      result[static_cast<Eigen::Index>(index)] = position[index];
    }
    return result;
  }

  Eigen::VectorXd fullTangent(
      const std::vector<double>& value,
      const char* label) const
  {
    if (value.size() != controlled_axes)
    {
      throw std::invalid_argument(std::string(label) + " size mismatch");
    }
    requireFinite(value, label);
    Eigen::VectorXd result = Eigen::VectorXd::Zero(model.nv);
    for (std::size_t index = 0; index < controlled_axes; ++index)
    {
      result[static_cast<Eigen::Index>(index)] = value[index];
    }
    return result;
  }

  std::vector<double> controlledVector(const Eigen::VectorXd& value) const
  {
    std::vector<double> result(controlled_axes);
    for (std::size_t index = 0; index < controlled_axes; ++index)
    {
      result[index] = value[static_cast<Eigen::Index>(index)];
    }
    return result;
  }

  control::JointSpaceMatrix controlledMatrix(
      const Eigen::MatrixXd& matrix,
      bool mirror_upper_triangle = false) const
  {
    control::JointSpaceMatrix result;
    result.dimension = controlled_axes;
    result.values.resize(result.dimension * result.dimension);
    for (std::size_t row = 0; row < result.dimension; ++row)
    {
      for (std::size_t column = 0; column < result.dimension; ++column)
      {
        const auto source_row = mirror_upper_triangle
            ? std::min(row, column)
            : row;
        const auto source_column = mirror_upper_triangle
            ? std::max(row, column)
            : column;
        result.values[row * result.dimension + column] = matrix(
            static_cast<Eigen::Index>(source_row),
            static_cast<Eigen::Index>(source_column));
      }
    }
    return result;
  }

  PayloadBasis& payloadBasis(const std::string& frame)
  {
    const auto found = payload_bases.find(frame);
    if (found != payload_bases.end())
    {
      return *found->second;
    }
    auto inserted = payload_bases.emplace(
        frame, std::make_unique<PayloadBasis>(model, frame));
    return *inserted.first->second;
  }
};

PinocchioDynamicsModel::PinocchioDynamicsModel(
    const std::string& urdf_path,
    std::size_t controlled_axes)
    : impl_(std::make_unique<Impl>(
          urdf_path,
          controlled_axes,
          std::nullopt))
{
}

PinocchioDynamicsModel::PinocchioDynamicsModel(
    const std::string& urdf_path,
    std::size_t controlled_axes,
    const control::PayloadInertia& payload)
    : impl_(std::make_unique<Impl>(
          urdf_path,
          controlled_axes,
          payload))
{
}

PinocchioDynamicsModel::~PinocchioDynamicsModel() = default;

std::size_t PinocchioDynamicsModel::degreesOfFreedom() const noexcept
{
  return static_cast<std::size_t>(impl_->model.nq);
}

std::size_t PinocchioDynamicsModel::controlledAxes() const noexcept
{
  return impl_->controlled_axes;
}

std::vector<double> PinocchioDynamicsModel::gravity(
    const std::vector<double>& position)
{
  const auto q = impl_->fullPosition(position);
  const auto& torque =
      ::pinocchio::computeGeneralizedGravity(impl_->model, impl_->data, q);
  return impl_->controlledVector(torque);
}

control::PayloadGravityRegressor
PinocchioDynamicsModel::payloadGravityRegressor(
    const std::vector<double>& position,
    const std::string& frame)
{
  if (frame.empty())
  {
    throw std::invalid_argument("payload-regressor frame is empty");
  }

  const auto q = impl_->fullPosition(position);
  const auto& base_torque =
      ::pinocchio::computeGeneralizedGravity(impl_->model, impl_->data, q);
  auto& basis = impl_->payloadBasis(frame);

  std::array<Eigen::VectorXd, 4> gravity;
  for (std::size_t index = 0; index < gravity.size(); ++index)
  {
    gravity[index] = ::pinocchio::computeGeneralizedGravity(
        basis.models[index], *basis.data[index], q);
  }

  control::PayloadGravityRegressor result;
  result.rows = impl_->controlled_axes;
  result.values.resize(
      result.rows * control::PayloadGravityRegressor::parameter_count);
  for (std::size_t row = 0; row < result.rows; ++row)
  {
    const auto source = static_cast<Eigen::Index>(row);
    const double mass_column = gravity[0][source] - base_torque[source];
    result.values[row * 4] = mass_column;
    // A unit mass located one metre along an axis has parameters [1, h].
    // Subtract the origin unit-mass response to isolate each first moment.
    result.values[row * 4 + 1] =
        gravity[1][source] - gravity[0][source];
    result.values[row * 4 + 2] =
        gravity[2][source] - gravity[0][source];
    result.values[row * 4 + 3] =
        gravity[3][source] - gravity[0][source];
  }
  return result;
}

control::JointSpaceMatrix PinocchioDynamicsModel::massMatrix(
    const std::vector<double>& position)
{
  const auto q = impl_->fullPosition(position);
  const auto& matrix = ::pinocchio::crba(impl_->model, impl_->data, q);
  // CRBA guarantees one triangle. Mirror it explicitly so callers receive a
  // complete symmetric matrix independent of Pinocchio internals.
  return impl_->controlledMatrix(matrix, true);
}

control::JointSpaceMatrix PinocchioDynamicsModel::coriolisMatrix(
    const std::vector<double>& position,
    const std::vector<double>& velocity)
{
  const auto q = impl_->fullPosition(position);
  const auto v = impl_->fullTangent(velocity, "dynamics velocity");
  const auto& matrix =
      ::pinocchio::computeCoriolisMatrix(impl_->model, impl_->data, q, v);
  return impl_->controlledMatrix(matrix);
}

std::vector<double> PinocchioDynamicsModel::coriolisVector(
    const std::vector<double>& position,
    const std::vector<double>& velocity)
{
  const auto matrix = coriolisMatrix(position, velocity);
  std::vector<double> result(impl_->controlled_axes, 0.0);
  for (std::size_t row = 0; row < impl_->controlled_axes; ++row)
  {
    for (std::size_t column = 0; column < impl_->controlled_axes; ++column)
    {
      result[row] += matrix.at(row, column) * velocity[column];
    }
  }
  return result;
}

std::vector<double> PinocchioDynamicsModel::inertiaTerms(
    const std::vector<double>& position,
    const std::vector<double>& acceleration)
{
  requireFinite(acceleration, "dynamics acceleration");
  if (acceleration.size() != impl_->controlled_axes)
  {
    throw std::invalid_argument("dynamics acceleration size mismatch");
  }
  const auto matrix = massMatrix(position);
  std::vector<double> result(impl_->controlled_axes, 0.0);
  for (std::size_t row = 0; row < impl_->controlled_axes; ++row)
  {
    for (std::size_t column = 0; column < impl_->controlled_axes; ++column)
    {
      result[row] += matrix.at(row, column) * acceleration[column];
    }
  }
  return result;
}

std::vector<double> PinocchioDynamicsModel::nonlinearEffects(
    const std::vector<double>& position,
    const std::vector<double>& velocity)
{
  const auto q = impl_->fullPosition(position);
  const auto v = impl_->fullTangent(velocity, "dynamics velocity");
  const auto& torque =
      ::pinocchio::nonLinearEffects(impl_->model, impl_->data, q, v);
  return impl_->controlledVector(torque);
}

std::vector<double> PinocchioDynamicsModel::inverseDynamics(
    const std::vector<double>& position,
    const std::vector<double>& velocity,
    const std::vector<double>& acceleration)
{
  const auto q = impl_->fullPosition(position);
  const auto v = impl_->fullTangent(velocity, "dynamics velocity");
  const auto a = impl_->fullTangent(acceleration, "dynamics acceleration");
  const auto& torque =
      ::pinocchio::rnea(impl_->model, impl_->data, q, v, a);
  return impl_->controlledVector(torque);
}

}  // namespace wit::pinocchio

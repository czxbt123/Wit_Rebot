// Pinocchio-backed FK, IK and Jacobian implementation.
#include "wit/pinocchio/kinematics_model.hpp"

#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/parsers/urdf.hpp>
#include <pinocchio/spatial/explog.hpp>

#include <Eigen/Cholesky>
#include <Eigen/Core>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace wit::pinocchio {

using control::CartesianPose;
using control::KinematicsIkResult;
namespace {

void requireFinite(const std::vector<double>& values, const char* label) {
  if (!std::all_of(values.begin(), values.end(),
                   [](double value) { return std::isfinite(value); })) {
    throw std::invalid_argument(std::string(label) + " must be finite");
  }
}

}  // namespace

struct PinocchioKinematicsModel::Impl {
  ::pinocchio::Model model;
  ::pinocchio::Data data;
  ::pinocchio::FrameIndex end_frame_id{};
  std::size_t controlled_axes{};
  Eigen::VectorXd neutral;

  Impl(const std::string& urdf, const std::string& end_frame,
       std::size_t requested_axes, UrdfSource source)
      : data(model) {
    if (source == UrdfSource::xml) {
      ::pinocchio::urdf::buildModelFromXML(urdf, model);
    } else {
      ::pinocchio::urdf::buildModel(urdf, model);
    }
    data = ::pinocchio::Data(model);
    if (!model.existFrame(end_frame)) {
      throw std::invalid_argument("URDF has no end frame named " + end_frame);
    }
    end_frame_id = model.getFrameId(end_frame);
    controlled_axes = requested_axes;
    if (controlled_axes == 0 ||
        controlled_axes > static_cast<std::size_t>(model.nq) ||
        controlled_axes > static_cast<std::size_t>(model.nv)) {
      throw std::invalid_argument("controlled-axis count is invalid");
    }
    for (std::size_t index = 0; index < controlled_axes; ++index) {
      const auto& joint = model.joints[index + 1];
      if (joint.nq() != 1 || joint.nv() != 1 ||
          static_cast<std::size_t>(joint.idx_q()) != index ||
          static_cast<std::size_t>(joint.idx_v()) != index) {
        throw std::invalid_argument(
            "controlled arm must be a scalar joint prefix");
      }
    }
    neutral = ::pinocchio::neutral(model);
  }

  Eigen::VectorXd fullPosition(const std::vector<double>& position) const {
    if (position.size() != controlled_axes) {
      throw std::invalid_argument("arm position size mismatch");
    }
    requireFinite(position, "arm position");
    auto q = neutral;
    for (std::size_t index = 0; index < controlled_axes; ++index) {
      q[static_cast<Eigen::Index>(index)] = position[index];
    }
    return q;
  }

  std::pair<double, Eigen::VectorXd> error(
      const Eigen::VectorXd& q, const ::pinocchio::SE3& target) {
    ::pinocchio::forwardKinematics(model, data, q);
    ::pinocchio::updateFramePlacements(model, data);
    const auto local_error =
        ::pinocchio::log6(data.oMf[end_frame_id].actInv(target)).toVector();
    return {local_error.norm(), local_error};
  }

  Eigen::VectorXd dampedStep(
      const Eigen::VectorXd& q, const Eigen::MatrixXd& jacobian,
      const Eigen::VectorXd& error_vector, double damping,
      double step_size) const {
    std::vector<bool> free(controlled_axes, true);
    Eigen::VectorXd result = Eigen::VectorXd::Zero(model.nv);
    constexpr double limit_epsilon = 1.0e-10;

    for (std::size_t pass = 0; pass <= controlled_axes; ++pass) {
      std::vector<std::size_t> indices;
      for (std::size_t index = 0; index < controlled_axes; ++index) {
        if (free[index]) indices.push_back(index);
      }
      result.setZero();
      if (indices.empty()) return result;

      Eigen::MatrixXd reduced(jacobian.rows(), indices.size());
      for (std::size_t column = 0; column < indices.size(); ++column) {
        reduced.col(static_cast<Eigen::Index>(column)) =
            jacobian.col(static_cast<Eigen::Index>(indices[column]));
      }
      Eigen::MatrixXd system = reduced * reduced.transpose();
      system.diagonal().array() += damping;
      // Eigen expressions are lazy.  Keeping the expression returned by
      // system.ldlt().solve(...) in an `auto` would leave it referring to a
      // destroyed temporary decomposition.  Materialise both stages before
      // reading individual joint values below.
      const Eigen::VectorXd solved = system.ldlt().solve(error_vector);
      const Eigen::VectorXd reduced_step =
          step_size * reduced.transpose() * solved;
      for (std::size_t column = 0; column < indices.size(); ++column) {
        result[static_cast<Eigen::Index>(indices[column])] =
            reduced_step[static_cast<Eigen::Index>(column)];
      }

      bool blocked = false;
      for (std::size_t index = 0; index < controlled_axes; ++index) {
        if (!free[index]) continue;
        const auto q_index = static_cast<Eigen::Index>(index);
        const auto lower = model.lowerPositionLimit[q_index];
        const auto upper = model.upperPositionLimit[q_index];
        const bool at_lower = std::isfinite(lower) &&
                              q[q_index] <= lower + limit_epsilon;
        const bool at_upper = std::isfinite(upper) &&
                              q[q_index] >= upper - limit_epsilon;
        if ((at_lower && result[q_index] < 0.0) ||
            (at_upper && result[q_index] > 0.0)) {
          free[index] = false;
          blocked = true;
        }
      }
      if (!blocked) return result;
    }
    return result;
  }

  void clamp(Eigen::VectorXd& q) const {
    for (std::size_t index = 0; index < controlled_axes; ++index) {
      const auto eigen_index = static_cast<Eigen::Index>(index);
      const auto lower = model.lowerPositionLimit[eigen_index];
      const auto upper = model.upperPositionLimit[eigen_index];
      if (std::isfinite(lower)) q[eigen_index] = std::max(q[eigen_index], lower);
      if (std::isfinite(upper)) q[eigen_index] = std::min(q[eigen_index], upper);
    }
  }
};

PinocchioKinematicsModel::PinocchioKinematicsModel(
    const std::string& urdf, const std::string& end_frame,
    std::size_t controlled_axes, UrdfSource source)
    : impl_(std::make_unique<Impl>(
          urdf, end_frame, controlled_axes, source)) {}

PinocchioKinematicsModel::~PinocchioKinematicsModel() = default;

std::size_t PinocchioKinematicsModel::degreesOfFreedom() const noexcept {
  return static_cast<std::size_t>(impl_->model.nq);
}

std::size_t PinocchioKinematicsModel::controlledAxes() const noexcept {
  return impl_->controlled_axes;
}

CartesianPose PinocchioKinematicsModel::forward(
    const std::vector<double>& position) {
  const auto q = impl_->fullPosition(position);
  ::pinocchio::framesForwardKinematics(impl_->model, impl_->data, q);
  const auto& transform = impl_->data.oMf[impl_->end_frame_id];
  CartesianPose result;
  for (Eigen::Index index = 0; index < 3; ++index) {
    result.translation[static_cast<std::size_t>(index)] =
        transform.translation()[index];
  }
  for (Eigen::Index row = 0; row < 3; ++row) {
    for (Eigen::Index column = 0; column < 3; ++column) {
      result.rotation[static_cast<std::size_t>(row * 3 + column)] =
          transform.rotation()(row, column);
    }
  }
  return result;
}

control::KinematicsJacobian PinocchioKinematicsModel::jacobian(
    const std::vector<double>& position)
{
  const auto q = impl_->fullPosition(position);
  ::pinocchio::computeJointJacobians(impl_->model, impl_->data, q);
  ::pinocchio::updateFramePlacements(impl_->model, impl_->data);

  Eigen::MatrixXd full_jacobian(6, impl_->model.nv);
  full_jacobian.setZero();
  ::pinocchio::getFrameJacobian(
      impl_->model,
      impl_->data,
      impl_->end_frame_id,
      ::pinocchio::LOCAL_WORLD_ALIGNED,
      full_jacobian);

  control::KinematicsJacobian result;
  result.columns = impl_->controlled_axes;
  result.values.resize(6 * result.columns);
  for (std::size_t row = 0; row < 6; ++row)
  {
    for (std::size_t column = 0; column < result.columns; ++column)
    {
      result.values[row * result.columns + column] = full_jacobian(
          static_cast<Eigen::Index>(row),
          static_cast<Eigen::Index>(column));
    }
  }
  return result;
}

KinematicsIkResult PinocchioKinematicsModel::solveTranslationOffset(
    const std::vector<double>& seed,
    const std::array<double, 3>& world_delta,
    std::size_t max_iterations, double tolerance, double damping,
    double step_size) {
  if (!std::all_of(world_delta.begin(), world_delta.end(),
                   [](double value) { return std::isfinite(value); })) {
    throw std::invalid_argument("IK translation offset must be finite");
  }
  auto target = forward(seed);
  for (std::size_t index = 0; index < 3; ++index) {
    target.translation[index] += world_delta[index];
  }
  return solvePose(
      seed, target, max_iterations, tolerance, damping, step_size);
}

KinematicsIkResult PinocchioKinematicsModel::solvePose(
    const std::vector<double>& seed,
    const CartesianPose& target_pose,
    std::size_t max_iterations, double tolerance, double damping,
    double step_size) {
  if (max_iterations == 0 || !std::isfinite(tolerance) || tolerance <= 0.0 ||
      !std::isfinite(damping) || damping <= 0.0 ||
      !std::isfinite(step_size) || step_size <= 0.0 || step_size > 1.0 ||
      !std::all_of(target_pose.translation.begin(),
                   target_pose.translation.end(),
                   [](double value) { return std::isfinite(value); }) ||
      !std::all_of(target_pose.rotation.begin(), target_pose.rotation.end(),
                   [](double value) { return std::isfinite(value); })) {
    throw std::invalid_argument("IK pose or solver parameters are invalid");
  }
  Eigen::Matrix3d rotation;
  for (Eigen::Index row = 0; row < 3; ++row) {
    for (Eigen::Index column = 0; column < 3; ++column) {
      rotation(row, column) = target_pose.rotation[
          static_cast<std::size_t>(row * 3 + column)];
    }
  }
  if ((rotation.transpose() * rotation - Eigen::Matrix3d::Identity()).norm() >
          1.0e-6 ||
      std::abs(rotation.determinant() - 1.0) > 1.0e-6) {
    throw std::invalid_argument("IK target rotation is not a valid SO(3)");
  }
  const ::pinocchio::SE3 target(
      rotation,
      Eigen::Vector3d(target_pose.translation[0], target_pose.translation[1],
                      target_pose.translation[2]));
  auto q = impl_->fullPosition(seed);

  auto [previous_error, error_vector] = impl_->error(q, target);
  KinematicsIkResult result;
  result.error_norm = previous_error;
  if (previous_error < tolerance) {
    result.success = true;
  }

  for (std::size_t iteration = 0;
       !result.success && iteration < max_iterations; ++iteration) {
    ::pinocchio::computeJointJacobians(impl_->model, impl_->data, q);
    ::pinocchio::updateFramePlacements(impl_->model, impl_->data);
    Eigen::MatrixXd jacobian(6, impl_->model.nv);
    jacobian.setZero();
    ::pinocchio::getFrameJacobian(
        impl_->model, impl_->data, impl_->end_frame_id,
        ::pinocchio::LOCAL, jacobian);
    const auto adaptive_damping =
        damping * std::max(1.0, previous_error * 10.0);
    const auto step = impl_->dampedStep(
        q, jacobian, error_vector, adaptive_damping, step_size);
    if (step.norm() < 1.0e-12) {
      result.iterations = iteration;
      break;
    }

    double alpha = 1.0;
    bool accepted = false;
    for (int line_search = 0; line_search < 8; ++line_search) {
      auto candidate = ::pinocchio::integrate(impl_->model, q, alpha * step);
      impl_->clamp(candidate);
      auto [candidate_error, candidate_vector] =
          impl_->error(candidate, target);
      if (candidate_error < previous_error) {
        q = candidate;
        previous_error = candidate_error;
        error_vector = candidate_vector;
        result.error_norm = candidate_error;
        result.iterations = iteration + 1;
        result.success = candidate_error < tolerance;
        accepted = true;
        break;
      }
      alpha *= 0.5;
    }
    if (!accepted) {
      result.iterations = iteration + 1;
      break;
    }
  }

  result.position.resize(impl_->controlled_axes);
  for (std::size_t index = 0; index < impl_->controlled_axes; ++index) {
    result.position[index] = q[static_cast<Eigen::Index>(index)];
  }
  return result;
}

}  // namespace wit::pinocchio

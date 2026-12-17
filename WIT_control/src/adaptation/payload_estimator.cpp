#include "wit/control/adaptation/payload_estimator.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace wit::control {
namespace {

bool finite(const std::vector<double>& values)
{
  return std::all_of(
      values.begin(), values.end(),
      [](double value) { return std::isfinite(value); });
}

}  // namespace

RecursivePayloadEstimator::RecursivePayloadEstimator(
    PayloadEstimatorConfig config)
    : config_(config)
{
  validateConfig();
  reset();
}

void RecursivePayloadEstimator::validateConfig() const
{
  if (!std::isfinite(config_.forgetting_factor) ||
      config_.forgetting_factor <= 0.0 ||
      config_.forgetting_factor > 1.0 ||
      !std::isfinite(config_.initial_covariance) ||
      config_.initial_covariance <= 0.0 ||
      !std::isfinite(config_.residual_gate_nm) ||
      config_.residual_gate_nm <= 0.0 ||
      !std::isfinite(config_.maximum_mass_kg) ||
      config_.maximum_mass_kg <= 0.0 ||
      !std::isfinite(config_.maximum_com_distance_m) ||
      config_.maximum_com_distance_m <= 0.0 ||
      !std::isfinite(config_.minimum_reportable_mass_kg) ||
      config_.minimum_reportable_mass_kg < 0.0 ||
      config_.minimum_reportable_mass_kg > config_.maximum_mass_kg ||
      config_.minimum_samples == 0 ||
      !std::isfinite(config_.ready_mass_stddev_kg) ||
      config_.ready_mass_stddev_kg <= 0.0 ||
      !std::isfinite(config_.ready_first_moment_stddev_kg_m) ||
      config_.ready_first_moment_stddev_kg_m <= 0.0)
  {
    throw std::invalid_argument("payload-estimator configuration is invalid");
  }
}

void RecursivePayloadEstimator::reset()
{
  parameters_.fill(0.0);
  covariance_.fill(0.0);
  for (std::size_t index = 0; index < 4; ++index)
  {
    covariance_[index * 4 + index] = config_.initial_covariance;
  }
  residual_mean_square_ = 0.0;
  accepted_samples_ = 0;
  rejected_samples_ = 0;
}

bool RecursivePayloadEstimator::update(
    const PayloadGravityRegressor& regressor,
    const std::vector<double>& torque_residual_nm)
{
  if (regressor.rows == 0 ||
      regressor.values.size() != regressor.rows * 4 ||
      torque_residual_nm.size() != regressor.rows ||
      !finite(regressor.values) || !finite(torque_residual_nm))
  {
    throw std::invalid_argument("payload-estimator sample shape is invalid");
  }

  double sample_squared_error = 0.0;
  for (std::size_t row = 0; row < regressor.rows; ++row)
  {
    double prediction = 0.0;
    for (std::size_t column = 0; column < 4; ++column)
    {
      prediction += regressor.at(row, column) * parameters_[column];
    }
    const double innovation = torque_residual_nm[row] - prediction;
    if (std::abs(innovation) > config_.residual_gate_nm)
    {
      ++rejected_samples_;
      return false;
    }
    sample_squared_error += innovation * innovation;
  }

  // Process each joint equation sequentially. This is equivalent to a batch
  // RLS update for independent scalar measurements and avoids matrix inversion.
  // Keep the sample private until every row passes numerical validation.
  auto parameters = parameters_;
  auto covariance = covariance_;
  for (std::size_t row = 0; row < regressor.rows; ++row)
  {
    std::array<double, 4> phi{};
    std::array<double, 4> covariance_phi{};
    double prediction = 0.0;
    for (std::size_t column = 0; column < 4; ++column)
    {
      phi[column] = regressor.at(row, column);
      prediction += phi[column] * parameters[column];
    }
    // Off-diagonal covariance terms depend on the entire regressor row.
    for (std::size_t column = 0; column < 4; ++column)
    {
      for (std::size_t inner = 0; inner < 4; ++inner)
      {
        covariance_phi[column] +=
            covariance[column * 4 + inner] * phi[inner];
      }
    }

    double denominator = config_.forgetting_factor;
    for (std::size_t column = 0; column < 4; ++column)
    {
      denominator += phi[column] * covariance_phi[column];
    }
    if (!std::isfinite(denominator) || denominator <= 1.0e-12)
    {
      ++rejected_samples_;
      return false;
    }

    std::array<double, 4> gain{};
    for (std::size_t column = 0; column < 4; ++column)
    {
      gain[column] = covariance_phi[column] / denominator;
    }
    const double innovation = torque_residual_nm[row] - prediction;
    for (std::size_t column = 0; column < 4; ++column)
    {
      parameters[column] += gain[column] * innovation;
      if (!std::isfinite(parameters[column]))
      {
        ++rejected_samples_;
        return false;
      }
    }

    const auto previous_covariance = covariance;
    for (std::size_t matrix_row = 0; matrix_row < 4; ++matrix_row)
    {
      for (std::size_t column = 0; column < 4; ++column)
      {
        double phi_covariance = 0.0;
        for (std::size_t inner = 0; inner < 4; ++inner)
        {
          phi_covariance +=
              phi[inner] * previous_covariance[inner * 4 + column];
        }
        covariance[matrix_row * 4 + column] =
            (previous_covariance[matrix_row * 4 + column] -
             gain[matrix_row] * phi_covariance) /
            config_.forgetting_factor;
        if (!std::isfinite(covariance[matrix_row * 4 + column]))
        {
          ++rejected_samples_;
          return false;
        }
      }
    }
  }

  parameters_ = parameters;
  covariance_ = covariance;
  projectPhysicalParameters();
  const double sample_mean_square =
      sample_squared_error / static_cast<double>(regressor.rows);
  residual_mean_square_ = accepted_samples_ == 0
      ? sample_mean_square
      : 0.98 * residual_mean_square_ + 0.02 * sample_mean_square;
  ++accepted_samples_;
  return true;
}

void RecursivePayloadEstimator::projectPhysicalParameters()
{
  parameters_[0] =
      std::clamp(parameters_[0], 0.0, config_.maximum_mass_kg);
  if (parameters_[0] < config_.minimum_reportable_mass_kg)
  {
    parameters_[1] = 0.0;
    parameters_[2] = 0.0;
    parameters_[3] = 0.0;
    return;
  }

  const double maximum_first_moment =
      parameters_[0] * config_.maximum_com_distance_m;
  const double norm = std::sqrt(
      parameters_[1] * parameters_[1] +
      parameters_[2] * parameters_[2] +
      parameters_[3] * parameters_[3]);
  if (norm > maximum_first_moment && norm > 0.0)
  {
    const double scale = maximum_first_moment / norm;
    for (std::size_t index = 1; index < 4; ++index)
    {
      parameters_[index] *= scale;
    }
  }
}

PayloadEstimate RecursivePayloadEstimator::estimate() const
{
  PayloadEstimate result;
  result.parameters = parameters_;
  for (std::size_t index = 0; index < 4; ++index)
  {
    result.standard_deviation[index] = std::sqrt(std::max(
        0.0, covariance_[index * 4 + index]));
  }
  result.mass_kg = parameters_[0];
  if (result.mass_kg >= config_.minimum_reportable_mass_kg)
  {
    for (std::size_t index = 0; index < 3; ++index)
    {
      result.center_of_mass_m[index] =
          parameters_[index + 1] / result.mass_kg;
    }
  }
  result.residual_rms_nm = std::sqrt(std::max(0.0, residual_mean_square_));
  result.accepted_samples = accepted_samples_;
  result.rejected_samples = rejected_samples_;
  result.ready = accepted_samples_ >= config_.minimum_samples &&
      result.mass_kg >= config_.minimum_reportable_mass_kg &&
      result.standard_deviation[0] <= config_.ready_mass_stddev_kg &&
      result.standard_deviation[1] <=
          config_.ready_first_moment_stddev_kg_m &&
      result.standard_deviation[2] <=
          config_.ready_first_moment_stddev_kg_m &&
      result.standard_deviation[3] <=
          config_.ready_first_moment_stddev_kg_m;
  return result;
}

PayloadInertia RecursivePayloadEstimator::gravityPayload(
    const std::string& frame) const
{
  if (frame.empty())
  {
    throw std::invalid_argument("estimated payload frame is empty");
  }
  const auto current = estimate();
  PayloadInertia result;
  result.frame = frame;
  result.mass_kg = current.mass_kg;
  result.center_of_mass_m = current.center_of_mass_m;
  // Static gravity identification cannot observe rotational inertia.
  result.inertia_kg_m2.fill(0.0);
  return result;
}

}  // namespace wit::control

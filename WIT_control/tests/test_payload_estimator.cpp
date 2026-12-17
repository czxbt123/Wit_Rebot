#include "wit/control/adaptation/payload_estimator.hpp"

#include <array>
#include <cassert>
#include <cmath>
#include <vector>

namespace {

wit::control::PayloadGravityRegressor regressorForSample(int sample)
{
  wit::control::PayloadGravityRegressor result;
  result.rows = 6;
  result.values.resize(result.rows * 4);
  const double t = static_cast<double>(sample) * 0.071;
  for (std::size_t row = 0; row < result.rows; ++row)
  {
    const double axis = static_cast<double>(row + 1);
    result.values[row * 4] = 0.4 + 0.12 * axis + std::sin(t + axis);
    result.values[row * 4 + 1] = std::sin(0.7 * t + 0.3 * axis);
    result.values[row * 4 + 2] = std::cos(1.1 * t - 0.2 * axis);
    result.values[row * 4 + 3] = std::sin(1.7 * t + 0.5 * axis);
  }
  return result;
}

std::vector<double> apply(
    const wit::control::PayloadGravityRegressor& regressor,
    const std::array<double, 4>& parameters)
{
  std::vector<double> result(regressor.rows, 0.0);
  for (std::size_t row = 0; row < regressor.rows; ++row)
  {
    for (std::size_t column = 0; column < 4; ++column)
    {
      result[row] += regressor.at(row, column) * parameters[column];
    }
  }
  return result;
}

}  // namespace

int main()
{
  wit::control::PayloadEstimatorConfig config;
  config.forgetting_factor = 1.0;
  config.initial_covariance = 1000.0;
  config.residual_gate_nm = 10.0;
  config.maximum_mass_kg = 2.0;
  config.maximum_com_distance_m = 0.30;
  config.minimum_samples = 50;
  config.ready_mass_stddev_kg = 0.05;
  config.ready_first_moment_stddev_kg_m = 0.05;
  wit::control::RecursivePayloadEstimator estimator(config);

  // The first row alone changes the fit. The second is finite on input
  // but overflows the denominator, so neither row may affect future fits.
  wit::control::PayloadGravityRegressor singular;
  singular.rows = 2;
  singular.values = {1.0, 0.0, 0.0, 0.0, 0.0, 1e300, 0.0, 0.0};
  const auto initial = estimator.estimate();
  assert(!estimator.update(singular, {0.35, 0.0}));
  const auto rejected = estimator.estimate();
  assert(rejected.parameters == initial.parameters);
  assert(rejected.standard_deviation == initial.standard_deviation);
  assert(rejected.accepted_samples == 0 && rejected.rejected_samples == 1);
  assert(rejected.residual_rms_nm == 0.0);

  const std::array<double, 4> expected{
      0.35, 0.035, -0.0175, 0.014};
  for (int sample = 0; sample < 300; ++sample)
  {
    const auto regressor = regressorForSample(sample);
    assert(estimator.update(regressor, apply(regressor, expected)));
  }

  const auto estimate = estimator.estimate();
  assert(estimate.ready);
  assert(std::abs(estimate.mass_kg - 0.35) < 1.0e-4);
  assert(std::abs(estimate.center_of_mass_m[0] - 0.10) < 1.0e-4);
  assert(std::abs(estimate.center_of_mass_m[1] + 0.05) < 1.0e-4);
  assert(std::abs(estimate.center_of_mass_m[2] - 0.04) < 1.0e-4);

  const auto payload = estimator.gravityPayload("tcp_link");
  assert(payload.frame == "tcp_link");
  assert(std::abs(payload.mass_kg - estimate.mass_kg) < 1.0e-12);

  // A likely external-contact sample is rejected without changing the model.
  const auto before = estimator.estimate();
  auto outlier = apply(regressorForSample(301), expected);
  outlier[2] += 20.0;
  assert(!estimator.update(regressorForSample(301), outlier));
  const auto after = estimator.estimate();
  assert(after.rejected_samples == before.rejected_samples + 1);
  assert(after.parameters == before.parameters);

  estimator.reset();
  const auto reset = estimator.estimate();
  assert(reset.accepted_samples == 0);
  assert(reset.mass_kg == 0.0);
  return 0;
}

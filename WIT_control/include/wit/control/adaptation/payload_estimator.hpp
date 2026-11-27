#pragma once

#include "wit/control/interfaces/dynamics_model.hpp"

#include <array>
#include <cstddef>
#include <string>
#include <vector>

namespace wit::control {

// Configuration for passive online payload identification. The estimator
// must only receive low-speed, low-acceleration, no-contact samples selected
// by the runtime safety state machine.
struct PayloadEstimatorConfig
{
  double forgetting_factor{0.999};
  double initial_covariance{100.0};
  double residual_gate_nm{2.5};
  double maximum_mass_kg{2.0};
  double maximum_com_distance_m{0.30};
  double minimum_reportable_mass_kg{0.02};
  std::size_t minimum_samples{100};
  double ready_mass_stddev_kg{0.05};
  double ready_first_moment_stddev_kg_m{0.02};
};

struct PayloadEstimate
{
  // Parameters are [m, m*cx, m*cy, m*cz].
  std::array<double, 4> parameters{};
  std::array<double, 4> standard_deviation{};
  double mass_kg{};
  std::array<double, 3> center_of_mass_m{};
  double residual_rms_nm{};
  std::size_t accepted_samples{};
  std::size_t rejected_samples{};
  bool ready{};
};

// Four-parameter, constrained recursive least-squares estimator for the
// gravity contribution of a rigid payload. It never sends motor commands.
class RecursivePayloadEstimator
{
 public:
  explicit RecursivePayloadEstimator(PayloadEstimatorConfig config = {});

  void reset();

  // torque_residual_nm must already have the empty-arm gravity, calibrated
  // no-load bias and known friction removed. Returns false when the complete
  // sample is rejected as invalid or as likely external contact.
  bool update(
      const PayloadGravityRegressor& regressor,
      const std::vector<double>& torque_residual_nm);

  PayloadEstimate estimate() const;
  PayloadInertia gravityPayload(const std::string& frame) const;

 private:
  void validateConfig() const;
  void projectPhysicalParameters();

  PayloadEstimatorConfig config_;
  std::array<double, 4> parameters_{};
  std::array<double, 16> covariance_{};
  double residual_mean_square_{};
  std::size_t accepted_samples_{};
  std::size_t rejected_samples_{};
};

}  // namespace wit::control

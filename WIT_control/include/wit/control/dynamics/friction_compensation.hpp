#pragma once

#include <vector>

namespace wit::control {

struct FrictionCompensationConfig
{
  // Positive magnitudes, ordered J1..Jn.
  std::vector<double> coulomb_nm;
  std::vector<double> viscous_nm_per_rad_s;
  // tanh transition width around zero speed. A non-zero width avoids the
  // discontinuity and chatter produced by sign(velocity).
  std::vector<double> smoothing_velocity_rad_s;
  std::vector<double> torque_limit_nm;
};

class FrictionCompensator
{
 public:
  explicit FrictionCompensator(FrictionCompensationConfig config);

  const FrictionCompensationConfig& config() const noexcept;
  std::vector<double> compute(
      const std::vector<double>& velocity_rad_s) const;

 private:
  FrictionCompensationConfig config_;
};

}  // namespace wit::control

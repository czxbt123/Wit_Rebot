#pragma once

#include <vector>

namespace wit::control {

// Converts model gravity torque into a small position offset for drives whose
// POS_VEL interface has no torque feed-forward field.  The compliance is
// calibrated per joint; the result remains bounded independently per axis.
struct PosVelGravityFeedforwardConfig
{
  std::vector<double> compliance_rad_per_nm;
  std::vector<double> maximum_offset_rad;
};

class PosVelGravityFeedforward
{
 public:
  explicit PosVelGravityFeedforward(PosVelGravityFeedforwardConfig config);

  std::vector<double> compute(
      const std::vector<double>& gravity_torque_nm) const;

 private:
  PosVelGravityFeedforwardConfig config_;
};

}  // namespace wit::control

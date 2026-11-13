#pragma once

#include <cstddef>
#include <vector>

namespace wit::control {

// Reproduces the TFF field used by the current Python DM-compatible MIT
// controller. Kp/Kd remain separate MIT fields and must not be added again to
// torque_ff, otherwise the motor firmware would apply the PD term twice.
class GravityFeedforwardController final {
 public:
  explicit GravityFeedforwardController(
      std::vector<double> torque_limits, std::size_t j4_index);

  std::size_t size() const noexcept;
  std::vector<double> compute(
      const std::vector<double>& model_gravity,
      const std::vector<double>& applied_scales,
      double j4_effective_bias,
      double j4_hold_integral) const;

 private:
  std::vector<double> torque_limits_;
  std::size_t j4_index_{};
};

}  // namespace wit::control

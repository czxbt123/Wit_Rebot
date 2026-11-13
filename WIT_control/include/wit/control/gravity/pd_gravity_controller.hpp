#pragma once

#include <cstddef>
#include <vector>

namespace wit::control {

struct PdGravityConfig {
  std::vector<double> kp;
  std::vector<double> kd;
  std::vector<double> torque_limit;
  std::vector<double> torque_bias;
  double gravity_scale{1.0};
};

class PdGravityController final {
 public:
  explicit PdGravityController(PdGravityConfig config);

  std::size_t size() const noexcept;
  const PdGravityConfig& config() const noexcept;
  void setGravityScale(double scale);

  std::vector<double> compute(
      const std::vector<double>& position,
      const std::vector<double>& velocity,
      const std::vector<double>& target_position,
      const std::vector<double>& target_velocity,
      const std::vector<double>& gravity_torque) const;

 private:
  PdGravityConfig config_;
};

}  // namespace wit::control

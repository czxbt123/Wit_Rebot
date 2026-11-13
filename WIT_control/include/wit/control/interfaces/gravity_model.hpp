#pragma once

#include <cstddef>
#include <vector>

namespace wit::control {

class IGravityModel {
 public:
  virtual ~IGravityModel() = default;
  virtual std::size_t degreesOfFreedom() const noexcept = 0;
  virtual std::vector<double> gravity(
      const std::vector<double>& position) = 0;
};

}  // namespace wit::control

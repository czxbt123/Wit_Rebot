#pragma once

#include <array>
#include <cstddef>
#include <stdexcept>
#include <string>
#include <vector>

namespace wit::control {

// Optional rigid payload attached to an existing model frame. The center of
// mass and inertia are expressed in that frame. Inertia is about the payload
// center of mass and stored row-major in kg*m^2.
struct PayloadInertia
{
  std::string frame;
  double mass_kg{};
  std::array<double, 3> center_of_mass_m{};
  std::array<double, 9> inertia_kg_m2{};
};

// Dense square joint-space matrix stored row-major.
struct JointSpaceMatrix
{
  std::size_t dimension{};
  std::vector<double> values;

  double at(std::size_t row, std::size_t column) const
  {
    if (row >= dimension || column >= dimension)
    {
      throw std::out_of_range("joint-space matrix index is out of range");
    }
    return values[row * dimension + column];
  }
};

// Model-only interface. Implementations must not communicate with motors or
// own a control loop. Inputs and outputs contain the configured arm axes only;
// auxiliary URDF joints are held at the model neutral position.
class IDynamicsModel
{
 public:
  virtual ~IDynamicsModel() = default;

  virtual std::size_t degreesOfFreedom() const noexcept = 0;
  virtual std::size_t controlledAxes() const noexcept = 0;
  virtual std::vector<double> gravity(
      const std::vector<double>& position) = 0;
  virtual JointSpaceMatrix massMatrix(
      const std::vector<double>& position) = 0;
  // C(q, v) using Pinocchio's Christoffel-consistent convention.
  virtual JointSpaceMatrix coriolisMatrix(
      const std::vector<double>& position,
      const std::vector<double>& velocity) = 0;
  // C(q, v) * v, kept separate from gravity for model comparison and
  // feed-forward composition.
  virtual std::vector<double> coriolisVector(
      const std::vector<double>& position,
      const std::vector<double>& velocity) = 0;
  // M(q) * a.
  virtual std::vector<double> inertiaTerms(
      const std::vector<double>& position,
      const std::vector<double>& acceleration) = 0;
  // C(q, v) * v + g(q).
  virtual std::vector<double> nonlinearEffects(
      const std::vector<double>& position,
      const std::vector<double>& velocity) = 0;
  // M(q) * a + C(q, v) * v + g(q), evaluated with RNEA.
  virtual std::vector<double> inverseDynamics(
      const std::vector<double>& position,
      const std::vector<double>& velocity,
      const std::vector<double>& acceleration) = 0;
};

}  // namespace wit::control

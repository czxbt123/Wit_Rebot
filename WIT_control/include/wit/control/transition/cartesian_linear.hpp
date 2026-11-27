#pragma once

#include "wit/control/interfaces/kinematics_model.hpp"

namespace wit::control {

struct CartesianTransitionSample
{
  CartesianPose pose;
  bool complete{false};
};

// Straight Cartesian path with a minimum-jerk time law. Translation follows
// a line in the base frame and orientation follows the shortest quaternion
// arc. This class performs no IK and has no hardware dependency.
class CartesianLinearTransition final
{
 public:
  CartesianLinearTransition(
      CartesianPose start,
      CartesianPose target,
      double duration_s);

  double duration() const noexcept;
  double translationDistance() const noexcept;
  double rotationDistance() const noexcept;
  CartesianTransitionSample sample(double elapsed_s) const;

 private:
  CartesianPose start_;
  CartesianPose target_;
  double duration_s_{};
  double translation_distance_m_{};
  double rotation_distance_rad_{};
};

}  // namespace wit::control

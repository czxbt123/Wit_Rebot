#pragma once

// Compatibility include. New code should include the interface directly.
#include "wit/control/interfaces/gravity_model.hpp"

#ifdef WIT_WITH_PINOCCHIO
#include "wit/pinocchio/gravity_model.hpp"
namespace wit::control {
using PinocchioGravityModel = wit::pinocchio::PinocchioGravityModel;
}  // namespace wit::control
#endif

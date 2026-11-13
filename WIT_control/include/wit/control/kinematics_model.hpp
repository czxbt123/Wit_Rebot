#pragma once

// Compatibility include. New code should include the interface or the
// concrete Pinocchio adapter explicitly.
#include "wit/control/interfaces/kinematics_model.hpp"

#ifdef WIT_WITH_PINOCCHIO
#include "wit/pinocchio/kinematics_model.hpp"
namespace wit::control {
using PinocchioKinematicsModel = wit::pinocchio::PinocchioKinematicsModel;
}  // namespace wit::control
#endif

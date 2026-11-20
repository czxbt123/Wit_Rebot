#pragma once

#include "wit/core/backend/motor_backend.hpp"

#include <memory>
#include <string>

namespace wit::core {

// Constructs a vendor backend around an already-selected transport.
// Supported names: "wit" and "dm".
std::unique_ptr<IMotorBackend> makeMotorBackend(
    const std::string& backend_name,
    std::unique_ptr<ICanTransport> transport);

}  // namespace wit::core

#pragma once

#include "wit/core/backend/motor_backend.hpp"
#include "wit/core/transport/can_transport.hpp"

#include <memory>
#include <string>

namespace wit::core {

// Constructs a vendor backend around an already-selected transport.
// Supported name: "dm".
std::unique_ptr<IMotorBackend> makeMotorBackend(
    const std::string& backend_name,
    std::unique_ptr<ICanTransport> transport);

// Constructs the optional Panthera backend around the official HighTorque
// SDK.  The vendor config describes the serial board, CAN port and motor
// models; no raw CAN transport is passed through the generic DM boundary.
bool highTorqueBackendAvailable() noexcept;
std::unique_ptr<IMotorBackend> makeHighTorqueMotorBackend(
    const std::string& vendor_config_path);

}  // namespace wit::core

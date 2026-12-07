#pragma once

#include "wit/core/backend/motor_backend.hpp"
#include "wit/core/backend/mujoco_motor_client.hpp"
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

std::unique_ptr<IMotorBackend> makeMujocoMotorBackend(
    const std::string& host,
    std::uint16_t port,
    const std::string& product_id,
    std::vector<MujocoMotorMapping> mappings);

// All local physics engines implement the same WIT_SIMULATOR/1 motor
// exchange boundary.  The legacy MuJoCo factory remains as a compatibility
// wrapper, while new code selects mujoco, gazebo or isaac explicitly.
std::unique_ptr<IMotorBackend> makeSimulatorMotorBackend(
    const std::string& simulator_name,
    const std::string& host,
    std::uint16_t port,
    const std::string& product_id,
    std::vector<MujocoMotorMapping> mappings);

std::unique_ptr<IMotorBackend> makeShadowMotorBackend(
    std::unique_ptr<IMotorBackend> primary,
    std::unique_ptr<IMotorBackend> shadow,
    const std::string& comparison_csv_path);

}  // namespace wit::core

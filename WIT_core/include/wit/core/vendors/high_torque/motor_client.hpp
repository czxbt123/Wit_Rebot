#pragma once

#include "wit/core/backend/motor_backend.hpp"

#include <memory>
#include <string>

namespace wit::core {

// Adapter for the official HighTorque/Panthera C++ SDK.  The SDK owns the
// USB-CDC/CAN-FD board and its receive thread; WIT still owns command timing,
// safety state, calibration and all higher-level control decisions.
class HighTorqueMotorClient final : public IMotorBackend
{
 public:
  explicit HighTorqueMotorClient(std::string vendor_config_path);
  ~HighTorqueMotorClient() override;

  HighTorqueMotorClient(const HighTorqueMotorClient&) = delete;
  HighTorqueMotorClient& operator=(const HighTorqueMotorClient&) = delete;

  bool isOpen() const noexcept override;
  MotorBackendCapabilities capabilities() const override;
  std::optional<HardwareVersionInfo> hardwareVersionInfo() const override;
  void configureMotor(
      std::uint8_t motor_id,
      std::uint16_t feedback_id,
      const MotionLimits& limits) override;

  void enable(std::uint8_t motor_id) override;
  void disable(std::uint8_t motor_id) override;
  void clearError(std::uint8_t motor_id) override;
  void setZero(std::uint8_t motor_id) override;
  void setAllZeros(const std::vector<std::uint8_t>& motor_ids) override;
  void storeParameters(std::uint8_t motor_id) override;

  void sendMit(
      std::uint8_t motor_id,
      const JointCommand& command,
      const MotionLimits& limits) override;
  void sendPositionVelocity(
      std::uint8_t motor_id,
      const JointCommand& command) override;
  void sendVelocity(
      std::uint8_t motor_id,
      const JointCommand& command) override;

  // HighTorque commands are aggregated by the vendor SDK.  Runtime calls
  // this exactly once after staging the whole active joint group.
  void flushCommands() override;
  void requestFeedback() override;
  std::optional<MotionFeedback> receiveFeedback(
      std::chrono::milliseconds timeout = std::chrono::milliseconds(0)) override;

  void close() noexcept override;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace wit::core

#pragma once

#include "wit/core/backend/compact_motion_client.hpp"
#include "wit/core/backend/motor_backend.hpp"

#include <map>
#include <memory>

namespace wit::core {

// Damiao backend for the shared compact MIT/POS_VEL/velocity wire protocol.
// Damiao register access remains a separate vendor extension and is not
// exposed through the generic motion backend.
class DmMotorClient final : public IMotorBackend
{
 public:
  explicit DmMotorClient(
      std::unique_ptr<ICanTransport> transport);
  ~DmMotorClient() override = default;

  DmMotorClient(const DmMotorClient&) = delete;
  DmMotorClient& operator=(const DmMotorClient&) = delete;

  bool isOpen() const noexcept override;
  MotorBackendCapabilities capabilities() const override;
  void configureMotor(
      std::uint8_t motor_id,
      std::uint16_t feedback_id,
      const MotionLimits& limits) override;
  void enable(std::uint8_t motor_id) override;
  void disable(std::uint8_t motor_id) override;
  void clearError(std::uint8_t motor_id) override;
  void setZero(std::uint8_t motor_id) override;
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
  void flushCommands() override;
  std::optional<MotionFeedback> receiveFeedback(
      std::chrono::milliseconds timeout = std::chrono::milliseconds(0)) override;
  void close() noexcept override;

 private:
  CompactMotionClient motion_client_;
  std::map<std::uint8_t, MotionLimits> motion_limits_;
  std::map<std::uint8_t, std::uint16_t> feedback_ids_;
};

}  // namespace wit::core

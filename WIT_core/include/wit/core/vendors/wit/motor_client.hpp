#pragma once

#include "wit/core/backend/compact_motion_client.hpp"
#include "wit/core/backend/motor_backend.hpp"

#include <cstdint>
#include <chrono>
#include <memory>
#include <optional>
#include <vector>

namespace wit::core {

// Protocol-facing client. It owns exactly one transport so upper layers cannot
// bypass command serialization or open the same adapter through this object.
class WitMotorClient final : public IMotorBackend {
 public:
  explicit WitMotorClient(
      std::unique_ptr<ICanTransport> transport);
  ~WitMotorClient();

  WitMotorClient(const WitMotorClient&) = delete;
  WitMotorClient& operator=(const WitMotorClient&) = delete;
  WitMotorClient(WitMotorClient&&) noexcept = default;
  WitMotorClient& operator=(WitMotorClient&&) noexcept = default;

  bool isOpen() const noexcept override;
  MotorBackendCapabilities capabilities() const override;
  void sendPrivate(std::uint8_t node_id,
                   const std::vector<std::uint8_t>& encoded_packet) override;
  void requestPrivateFeedback(std::uint8_t node_id) override;
  void enable(std::uint8_t motor_id) override;
  void disable(std::uint8_t motor_id) override;
  void clearError(std::uint8_t motor_id) override;
  void setZero(std::uint8_t motor_id) override;
  void storeParameters(std::uint8_t motor_id) override;
  void sendMit(std::uint8_t motor_id,
               const JointCommand& command,
               const MotionLimits& limits) override;
  void sendPositionVelocity(std::uint8_t motor_id,
                            const JointCommand& command) override;
  void sendVelocity(std::uint8_t motor_id,
                    const JointCommand& command) override;
  std::optional<CanFrame> receiveFrame(
      std::chrono::milliseconds timeout = std::chrono::milliseconds(0)) override;
  void close() noexcept override;

 private:
  CompactMotionClient motion_client_;
};

}  // namespace wit::core

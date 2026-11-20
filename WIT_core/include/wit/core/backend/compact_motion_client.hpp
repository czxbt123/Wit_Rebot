#pragma once

#include "wit/core/transport/can_transport.hpp"
#include "wit/core/types.hpp"

#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>

namespace wit::core {

// Shared DM-compatible motion channel. It contains no vendor object dictionary
// or register semantics, so WIT and DM backends can reuse it independently.
class CompactMotionClient final
{
 public:
  explicit CompactMotionClient(
      std::unique_ptr<ICanTransport> transport);
  ~CompactMotionClient();

  CompactMotionClient(const CompactMotionClient&) = delete;
  CompactMotionClient& operator=(const CompactMotionClient&) = delete;
  CompactMotionClient(CompactMotionClient&&) noexcept = default;
  CompactMotionClient& operator=(CompactMotionClient&&) noexcept = default;

  bool isOpen() const noexcept;
  void sendFrame(const CanFrame& frame);
  void enable(std::uint8_t motor_id);
  void disable(std::uint8_t motor_id);
  void clearError(std::uint8_t motor_id);
  void setZero(std::uint8_t motor_id);
  void storeParameters(std::uint8_t motor_id);
  void sendMit(
      std::uint8_t motor_id,
      const JointCommand& command,
      const MotionLimits& limits);
  void sendPositionVelocity(
      std::uint8_t motor_id,
      const JointCommand& command);
  void sendVelocity(
      std::uint8_t motor_id,
      const JointCommand& command);
  std::optional<CanFrame> receiveFrame(
      std::chrono::milliseconds timeout = std::chrono::milliseconds(0));
  void close() noexcept;

 private:
  std::unique_ptr<ICanTransport> transport_;
};

}  // namespace wit::core

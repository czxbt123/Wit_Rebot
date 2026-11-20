#pragma once

#include "wit/core/transport/can_transport.hpp"
#include "wit/core/types.hpp"

#include <chrono>
#include <cstdint>
#include <optional>
#include <string>

namespace wit::core {

// Describes protocol features exposed by one hardware-owning backend.
// Runtime and UI layers use this instead of assuming a specific motor vendor.
struct MotorBackendCapabilities
{
  std::string backend_name{"unknown"};
  std::string motion_protocol{"unknown"};
  std::string vendor_extension{"none"};
  bool mit{false};
  bool position_velocity{false};
  bool velocity{false};
  bool vendor_parameter_access{false};
};

// Common motor-bus boundary. One backend owns exactly one physical adapter.
// Vendor-specific parameter access is intentionally kept outside this generic
// motion boundary.
class IMotorBackend
{
 public:
  virtual ~IMotorBackend() = default;

  virtual bool isOpen() const noexcept = 0;
  virtual MotorBackendCapabilities capabilities() const = 0;

  virtual void enable(std::uint8_t motor_id) = 0;
  virtual void disable(std::uint8_t motor_id) = 0;
  virtual void clearError(std::uint8_t motor_id) = 0;
  virtual void setZero(std::uint8_t motor_id) = 0;
  virtual void storeParameters(std::uint8_t motor_id) = 0;

  virtual void sendMit(
      std::uint8_t motor_id,
      const JointCommand& command,
      const MotionLimits& limits) = 0;
  virtual void sendPositionVelocity(
      std::uint8_t motor_id,
      const JointCommand& command) = 0;
  virtual void sendVelocity(
      std::uint8_t motor_id,
      const JointCommand& command) = 0;

  virtual std::optional<CanFrame> receiveFrame(
      std::chrono::milliseconds timeout = std::chrono::milliseconds(0)) = 0;

  virtual void close() noexcept = 0;
};

}  // namespace wit::core

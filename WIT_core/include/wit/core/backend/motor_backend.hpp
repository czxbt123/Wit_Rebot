#pragma once

#include "wit/core/types.hpp"

#include <chrono>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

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
  bool temperature_feedback{true};
  bool posvel_torque_limit{false};
  bool broadcast_zero{false};
  bool hardware_info{false};
};

struct MotorFirmwareVersion
{
  std::uint8_t motor_id{};
  int major{};
  int minor{};
  int patch{};
};

struct HardwareVersionInfo
{
  std::string sdk_version;
  std::vector<MotorFirmwareVersion> motors;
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
  // Hardware-owning backends may expose versions already cached by their
  // driver.  This must not open another serial/CAN session.
  virtual std::optional<HardwareVersionInfo> hardwareVersionInfo() const
  {
    return std::nullopt;
  }

  // Registers the feedback identifier and wire limits needed by a vendor
  // encoder/decoder. Runtime calls this once per joint before motion starts.
  virtual void configureMotor(
      std::uint8_t motor_id,
      std::uint16_t feedback_id,
      const MotionLimits& limits) = 0;

  virtual void enable(std::uint8_t motor_id) = 0;
  virtual void disable(std::uint8_t motor_id) = 0;
  virtual void clearError(std::uint8_t motor_id) = 0;
  virtual void setZero(std::uint8_t motor_id) = 0;
  // Backends with a vendor-provided atomic/broadcast zero operation should
  // override this method. The default keeps existing backends compatible.
  virtual void setAllZeros(const std::vector<std::uint8_t>& motor_ids)
  {
    for (const auto motor_id : motor_ids)
    {
      setZero(motor_id);
    }
  }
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

  // Commits all commands staged during the current control cycle. Backends
  // that transmit each command immediately may implement this as a no-op.
  virtual void flushCommands() = 0;

  // Requests a fresh feedback snapshot before the runtime consumes cached
  // samples. Self-reporting CAN backends can keep the default no-op; vendor
  // SDKs that require an explicit state query override it.
  virtual void requestFeedback() {}

  // Returns feedback already decoded into the vendor-neutral runtime type.
  // Raw CAN/serial frames must not cross this backend boundary.
  virtual std::optional<MotionFeedback> receiveFeedback(
      std::chrono::milliseconds timeout = std::chrono::milliseconds(0)) = 0;

  virtual void close() noexcept = 0;
};

}  // namespace wit::core

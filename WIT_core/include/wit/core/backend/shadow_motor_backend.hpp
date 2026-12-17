#pragma once

#include "wit/core/backend/motor_backend.hpp"

#include <chrono>
#include <cstdint>
#include <fstream>
#include <map>
#include <memory>
#include <optional>
#include <string>

namespace wit::core {

// Copies each command to a simulator while keeping real hardware as the only
// feedback and safety source. Simulator feedback is diagnostic-only.
class ShadowMotorBackend final : public IMotorBackend
{
 public:
  ShadowMotorBackend(
      std::unique_ptr<IMotorBackend> primary,
      std::unique_ptr<IMotorBackend> shadow,
      std::string comparison_csv_path);
  ~ShadowMotorBackend() override;

  ShadowMotorBackend(const ShadowMotorBackend&) = delete;
  ShadowMotorBackend& operator=(const ShadowMotorBackend&) = delete;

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
  void flushCommands() override;
  void requestFeedback() override;
  std::optional<MotionFeedback> receiveFeedback(
      std::chrono::milliseconds timeout = std::chrono::milliseconds(0)) override;
  void close() noexcept override;

 private:
  template <typename Operation>
  void shadowCall(const char* operation, Operation&& callback) noexcept;
  void drainShadowFeedback() noexcept;
  void logComparison(const MotionFeedback& primary);
  void disableShadow(const char* operation, const std::string& message) noexcept;

  std::unique_ptr<IMotorBackend> primary_;
  std::unique_ptr<IMotorBackend> shadow_;
  bool shadow_healthy_{true};
  std::map<std::uint8_t, MotionFeedback> shadow_feedback_;
  std::ofstream comparison_log_;
  std::chrono::steady_clock::time_point started_at_;
};

}  // namespace wit::core

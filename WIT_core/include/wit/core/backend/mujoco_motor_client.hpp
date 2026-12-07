#pragma once

#include "wit/core/backend/motor_backend.hpp"

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace wit::core {

// Coordinate mapping kept at the simulated hardware boundary.  Runtime still
// sends the same raw motor coordinates used on the real robot, while MuJoCo
// receives model joint coordinates.
struct MujocoMotorMapping
{
  std::uint8_t motor_id{};
  int direction{1};
  double zero_offset_rad{};
};

// Localhost client for the low-level WIT_MUJOCO motor bridge. Commands are
// staged per axis and submitted atomically without blocking witd's control
// cycle on the simulator's rendering cadence.
class MujocoMotorClient final : public IMotorBackend
{
 public:
  MujocoMotorClient(
      std::string simulator_name,
      std::string host,
      std::uint16_t port,
      std::string product_id,
      std::vector<MujocoMotorMapping> mappings);
  // Compatibility constructor for existing MuJoCo callers.
  MujocoMotorClient(
      std::string host,
      std::uint16_t port,
      std::string product_id,
      std::vector<MujocoMotorMapping> mappings);
  ~MujocoMotorClient() override;

  MujocoMotorClient(const MujocoMotorClient&) = delete;
  MujocoMotorClient& operator=(const MujocoMotorClient&) = delete;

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
  void requestFeedback() override;
  std::optional<MotionFeedback> receiveFeedback(
      std::chrono::milliseconds timeout = std::chrono::milliseconds(0)) override;
  void close() noexcept override;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace wit::core

#include "wit/core/vendors/dm/motor_client.hpp"

#include "wit/core/protocol/compact_motion.hpp"

#include <algorithm>
#include <stdexcept>
#include <utility>

namespace wit::core {

DmMotorClient::DmMotorClient(
    std::unique_ptr<ICanTransport> transport)
    : motion_client_(std::move(transport))
{
}

bool DmMotorClient::isOpen() const noexcept
{
  return motion_client_.isOpen();
}

MotorBackendCapabilities DmMotorClient::capabilities() const
{
  return MotorBackendCapabilities{
      "dm",
      "dm_compatible",
      "damiao_registers",
      true,
      true,
      true,
      false,
      true};
}

void DmMotorClient::configureMotor(
    std::uint8_t motor_id,
    std::uint16_t feedback_id,
    const MotionLimits& limits)
{
  if (motor_id == 0 || feedback_id == 0 || feedback_id > 0x7FF ||
      !(limits.position_max > 0.0) ||
      !(limits.velocity_max > 0.0) || !(limits.torque_max > 0.0))
  {
    throw std::invalid_argument("invalid DM motor configuration");
  }
  motion_limits_[motor_id] = limits;
  feedback_ids_[motor_id] = feedback_id;
}

void DmMotorClient::enable(std::uint8_t motor_id)
{
  motion_client_.enable(motor_id);
}

void DmMotorClient::disable(std::uint8_t motor_id)
{
  motion_client_.disable(motor_id);
}

void DmMotorClient::clearError(std::uint8_t motor_id)
{
  motion_client_.clearError(motor_id);
}

void DmMotorClient::setZero(std::uint8_t motor_id)
{
  motion_client_.setZero(motor_id);
}

void DmMotorClient::storeParameters(std::uint8_t motor_id)
{
  motion_client_.storeParameters(motor_id);
}

void DmMotorClient::sendMit(
    std::uint8_t motor_id,
    const JointCommand& command,
    const MotionLimits& limits)
{
  motion_client_.sendMit(motor_id, command, limits);
}

void DmMotorClient::sendPositionVelocity(
    std::uint8_t motor_id,
    const JointCommand& command)
{
  motion_client_.sendPositionVelocity(motor_id, command);
}

void DmMotorClient::sendVelocity(
    std::uint8_t motor_id,
    const JointCommand& command)
{
  motion_client_.sendVelocity(motor_id, command);
}

void DmMotorClient::flushCommands()
{
  // Compact DM frames are transmitted immediately by each send call.
}

std::optional<MotionFeedback> DmMotorClient::receiveFeedback(
    std::chrono::milliseconds timeout)
{
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  bool first_attempt = true;
  while (first_attempt || std::chrono::steady_clock::now() < deadline)
  {
    first_attempt = false;
    auto remaining = std::chrono::milliseconds(0);
    if (timeout.count() > 0)
    {
      const auto now = std::chrono::steady_clock::now();
      if (now >= deadline)
      {
        return std::nullopt;
      }
      remaining = std::max(
          std::chrono::milliseconds(1),
          std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now));
    }

    const auto frame = motion_client_.receiveFrame(remaining);
    if (!frame.has_value())
    {
      return std::nullopt;
    }
    if (frame->data.size() != 8)
    {
      continue;
    }
    const auto motor_id = static_cast<std::uint8_t>(frame->data[0] & 0x0FU);
    const auto limits = motion_limits_.find(motor_id);
    if (motor_id == 0 || limits == motion_limits_.end())
    {
      continue;
    }
    const auto feedback_id = feedback_ids_.find(motor_id);
    if (feedback_id == feedback_ids_.end())
    {
      continue;
    }
    if (frame->arbitration_id != 0 &&
        frame->arbitration_id != feedback_id->second)
    {
      continue;
    }
    return decodeMotionFeedback(frame->data, limits->second);
  }
  return std::nullopt;
}

void DmMotorClient::close() noexcept
{
  motion_client_.close();
}

}  // namespace wit::core

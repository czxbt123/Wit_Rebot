#include "wit/core/vendors/dm/motor_client.hpp"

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
      false};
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

std::optional<CanFrame> DmMotorClient::receiveFrame(
    std::chrono::milliseconds timeout)
{
  return motion_client_.receiveFrame(timeout);
}

void DmMotorClient::close() noexcept
{
  motion_client_.close();
}

}  // namespace wit::core

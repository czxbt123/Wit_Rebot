#include "wit/core/vendors/wit/motor_client.hpp"

#include "wit/core/vendors/wit/private_protocol.hpp"

#include <stdexcept>
#include <utility>

namespace wit::core {

WitMotorClient::WitMotorClient(
    std::unique_ptr<ICanTransport> transport)
    : motion_client_(std::move(transport))
{
}

WitMotorClient::~WitMotorClient()
{
  close();
}

bool WitMotorClient::isOpen() const noexcept
{
  return motion_client_.isOpen();
}

MotorBackendCapabilities WitMotorClient::capabilities() const
{
  return MotorBackendCapabilities{
      "wit",
      "dm_compatible",
      "wit_private",
      true,
      true,
      true,
      true,
      false};
}

void WitMotorClient::sendPrivate(
    std::uint8_t node_id,
    const std::vector<std::uint8_t>& encoded_packet)
{
  for (const auto& frame : fragmentPrivatePacket(node_id, encoded_packet))
  {
    motion_client_.sendFrame(frame);
  }
}

void WitMotorClient::requestPrivateFeedback(std::uint8_t node_id)
{
  sendPrivate(node_id, privateFeedbackRequest(node_id));
}

void WitMotorClient::enable(std::uint8_t motor_id)
{
  motion_client_.enable(motor_id);
}

void WitMotorClient::disable(std::uint8_t motor_id)
{
  motion_client_.disable(motor_id);
}

void WitMotorClient::clearError(std::uint8_t motor_id)
{
  motion_client_.clearError(motor_id);
}

void WitMotorClient::setZero(std::uint8_t motor_id)
{
  motion_client_.setZero(motor_id);
}

void WitMotorClient::storeParameters(std::uint8_t motor_id)
{
  motion_client_.storeParameters(motor_id);
}

void WitMotorClient::sendMit(
    std::uint8_t motor_id,
    const JointCommand& command,
    const MotionLimits& limits)
{
  motion_client_.sendMit(motor_id, command, limits);
}

void WitMotorClient::sendPositionVelocity(
    std::uint8_t motor_id,
    const JointCommand& command)
{
  motion_client_.sendPositionVelocity(motor_id, command);
}

void WitMotorClient::sendVelocity(
    std::uint8_t motor_id,
    const JointCommand& command)
{
  motion_client_.sendVelocity(motor_id, command);
}

std::optional<CanFrame> WitMotorClient::receiveFrame(
    std::chrono::milliseconds timeout)
{
  auto frame = motion_client_.receiveFrame(timeout);
  if (!frame.has_value() || frame->arbitration_id < 0x680U ||
      frame->arbitration_id > 0x6FFU)
  {
    return frame;
  }
  return frame;
}

void WitMotorClient::close() noexcept
{
  motion_client_.close();
}

}  // namespace wit::core

#include "wit/core/backend/compact_motion_client.hpp"

#include "wit/core/protocol/compact_motion.hpp"

#include <stdexcept>
#include <utility>

namespace wit::core {

CompactMotionClient::CompactMotionClient(
    std::unique_ptr<ICanTransport> transport)
    : transport_(std::move(transport))
{
  if (!transport_)
  {
    throw std::invalid_argument("CompactMotionClient requires a transport");
  }
}

CompactMotionClient::~CompactMotionClient()
{
  close();
}

bool CompactMotionClient::isOpen() const noexcept
{
  return transport_ && transport_->isOpen();
}

void CompactMotionClient::sendFrame(const CanFrame& frame)
{
  if (!isOpen())
  {
    throw std::runtime_error("compact motion transport is not open");
  }
  if (frame.data.size() > 8U)
  {
    throw std::invalid_argument("Classic CAN payload exceeds eight bytes");
  }
  transport_->send(frame);
}

void CompactMotionClient::enable(std::uint8_t motor_id)
{
  const auto bytes = enablePayload();
  sendFrame(CanFrame{motor_id, {bytes.begin(), bytes.end()}, false});
}

void CompactMotionClient::disable(std::uint8_t motor_id)
{
  const auto bytes = disablePayload();
  sendFrame(CanFrame{motor_id, {bytes.begin(), bytes.end()}, false});
}

void CompactMotionClient::clearError(std::uint8_t motor_id)
{
  const auto bytes = clearErrorPayload();
  sendFrame(CanFrame{motor_id, {bytes.begin(), bytes.end()}, false});
}

void CompactMotionClient::setZero(std::uint8_t motor_id)
{
  const auto bytes = setZeroPayload();
  sendFrame(CanFrame{motor_id, {bytes.begin(), bytes.end()}, false});
}

void CompactMotionClient::storeParameters(std::uint8_t motor_id)
{
  const auto bytes = storeParametersPayload(motor_id);
  sendFrame(CanFrame{0x7FF, {bytes.begin(), bytes.end()}, false});
}

void CompactMotionClient::sendMit(
    std::uint8_t motor_id,
    const JointCommand& command,
    const MotionLimits& limits)
{
  if (command.mode != ControlMode::mit)
  {
    throw std::invalid_argument("sendMit requires a MIT command");
  }
  const auto bytes = encodeMit(
      command.position,
      command.velocity,
      command.kp,
      command.kd,
      command.torque_ff,
      limits);
  sendFrame(CanFrame{motor_id, {bytes.begin(), bytes.end()}, false});
}

void CompactMotionClient::sendPositionVelocity(
    std::uint8_t motor_id,
    const JointCommand& command)
{
  if (command.mode != ControlMode::position_velocity)
  {
    throw std::invalid_argument(
        "sendPositionVelocity requires a POS_VEL command");
  }
  const auto bytes = encodePositionVelocity(command.position, command.velocity);
  sendFrame(CanFrame{
      static_cast<std::uint32_t>(0x100U + motor_id),
      {bytes.begin(), bytes.end()},
      false});
}

void CompactMotionClient::sendVelocity(
    std::uint8_t motor_id,
    const JointCommand& command)
{
  if (command.mode != ControlMode::velocity)
  {
    throw std::invalid_argument("sendVelocity requires a velocity command");
  }
  const auto bytes = encodeVelocity(command.velocity);
  sendFrame(CanFrame{
      static_cast<std::uint32_t>(0x200U + motor_id),
      {bytes.begin(), bytes.end()},
      false});
}

std::optional<CanFrame> CompactMotionClient::receiveFrame(
    std::chrono::milliseconds timeout)
{
  if (!isOpen())
  {
    throw std::runtime_error("compact motion transport is not open");
  }
  return transport_->receive(timeout);
}

void CompactMotionClient::close() noexcept
{
  if (transport_)
  {
    transport_->close();
  }
}

}  // namespace wit::core

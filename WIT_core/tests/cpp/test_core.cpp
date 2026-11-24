#include "wit/core/backend/backend_factory.hpp"
#include "wit/core/protocol/compact_motion.hpp"
#include "wit/core/transport/dm_usb2can_serial.hpp"
#include "wit/core/vendors/dm/motor_client.hpp"

#include <cassert>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <memory>
#include <optional>
#include <stdexcept>
#include <vector>

namespace {

class FakeTransport final : public wit::core::ICanTransport {
 public:
  bool isOpen() const noexcept override { return open; }
  void send(const wit::core::CanFrame& frame) override { frames.push_back(frame); }
  std::optional<wit::core::CanFrame> receive(
      std::chrono::milliseconds) override {
    if (receive_frames.empty())
    {
      return std::nullopt;
    }
    auto frame = std::move(receive_frames.front());
    receive_frames.pop_front();
    return frame;
  }
  void close() noexcept override { open = false; }

  bool open{true};
  std::vector<wit::core::CanFrame> frames;
  std::deque<wit::core::CanFrame> receive_frames;

};

}  // namespace

int main() {
  using namespace wit::core;

  const auto mit = encodeMit(0, 0, 0, 0, 0, MotionLimits{});
  const std::array<std::uint8_t, 8> mit_golden{
      0x7F, 0xFF, 0x7F, 0xF0, 0x00, 0x00, 0x07, 0xFF};
  assert(mit == mit_golden);

  const auto pos_vel = encodePositionVelocity(-0.2, 0.5);
  const std::array<std::uint8_t, 8> pos_vel_golden{
      0xCD, 0xCC, 0x4C, 0xBE, 0x00, 0x00, 0x00, 0x3F};
  assert(pos_vel == pos_vel_golden);
  const auto velocity = encodeVelocity(-0.25);
  const std::array<std::uint8_t, 8> velocity_golden{
      0x00, 0x00, 0x80, 0xBE, 0x00, 0x00, 0x00, 0x00};
  assert(velocity == velocity_golden);

  const std::vector<std::uint8_t> rx_packet{
      0xAA, 0x11, 0x08, 0x87, 0x02, 0x00, 0x00,
      0x00, 0x00, 0x80, 0x3F, 0x00, 0x00, 0x00, 0x40, 0x55};
  std::vector<std::uint8_t> rx_buffer{'n', 'o', 'i', 's', 'e'};
  rx_buffer.insert(rx_buffer.end(), rx_packet.begin(), rx_packet.end());
  rx_buffer.insert(rx_buffer.end(), rx_packet.begin(), rx_packet.begin() + 5);
  const auto rx_frames = extractDmUsb2CanRxFrames(rx_buffer);
  assert(rx_frames.size() == 1);
  assert(rx_frames.front().arbitration_id == 0x287);
  assert(rx_frames.front().data == std::vector<std::uint8_t>(
      {0x00, 0x00, 0x80, 0x3F, 0x00, 0x00, 0x00, 0x40}));
  assert(rx_buffer == std::vector<std::uint8_t>(
      rx_packet.begin(), rx_packet.begin() + 5));

  const std::vector<std::uint8_t> feedback_bytes{
      0x14, 0x80, 0x00, 0x80, 0x07, 0xFF, 35, 33};
  const auto motion = decodeMotionFeedback(feedback_bytes, MotionLimits{});
  assert(motion.motor_id == 4);
  assert(motion.status_code == 1);
  assert(motion.mos_temperature_c == 35.0);
  assert(motion.motor_temperature_c == 33.0);
  assert(std::abs(motion.position) < 0.001);
  assert(std::abs(motion.velocity) < 0.01);
  assert(std::abs(motion.torque) < 0.01);

  auto fake = std::make_unique<FakeTransport>();
  auto* fake_view = fake.get();
  DmMotorClient client(std::move(fake));
  // Feedback arbitration IDs come from the product profile rather than a
  // backend-wide hard-coded 0x10 offset.
  client.configureMotor(4, 0x24, MotionLimits{});

  JointCommand command;
  command.motor_id = 4;
  command.mode = ControlMode::mit;
  client.sendMit(4, command, MotionLimits{});
  assert(fake_view->frames.back().arbitration_id == 4);
  assert(fake_view->frames.back().data ==
         std::vector<std::uint8_t>(mit_golden.begin(), mit_golden.end()));

  command.mode = ControlMode::position_velocity;
  command.position = -0.2;
  command.velocity = 0.5;
  client.sendPositionVelocity(4, command);
  assert(fake_view->frames.back().arbitration_id == 0x104);
  assert(fake_view->frames.back().data ==
         std::vector<std::uint8_t>(
             pos_vel_golden.begin(), pos_vel_golden.end()));

  command.mode = ControlMode::velocity;
  command.velocity = -0.25;
  client.sendVelocity(4, command);
  assert(fake_view->frames.back().arbitration_id == 0x204);

  client.storeParameters(4);
  assert(fake_view->frames.back().arbitration_id == 0x7FF);
  assert(fake_view->frames.back().data ==
         std::vector<std::uint8_t>({4, 0, 0xAA, 1, 0, 0, 0, 0}));

  client.disable(4);
  assert(fake_view->frames.back().data.back() == 0xFD);
  fake_view->receive_frames.push_back(
      CanFrame{0x24, feedback_bytes, false});
  const auto decoded_feedback = client.receiveFeedback();
  assert(decoded_feedback.has_value());
  assert(decoded_feedback->motor_id == 4);
  assert(decoded_feedback->status_code == 1);
  client.close();
  assert(!fake_view->open);

  // The factory exposes only the retained DM backend.
  auto dm_transport = std::make_unique<FakeTransport>();
  auto* dm_transport_view = dm_transport.get();
  auto dm = makeMotorBackend("dm", std::move(dm_transport));
  const auto dm_capabilities = dm->capabilities();
  assert(dm_capabilities.backend_name == "dm");
  assert(dm_capabilities.motion_protocol == "dm_compatible");
  assert(!dm_capabilities.vendor_parameter_access);
  command.mode = ControlMode::position_velocity;
  command.position = -0.2;
  command.velocity = 0.5;
  dm->sendPositionVelocity(4, command);
  assert(dm_transport_view->frames.back().arbitration_id == 0x104);

  bool unknown_backend_rejected = false;
  try {
    auto unused = makeMotorBackend("unknown", std::make_unique<FakeTransport>());
    (void)unused;
  } catch (const std::invalid_argument&) {
    unknown_backend_rejected = true;
  }
  assert(unknown_backend_rejected);
  return 0;
}

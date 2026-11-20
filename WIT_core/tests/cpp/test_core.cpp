#include "wit/core/backend/backend_factory.hpp"
#include "wit/core/protocol/compact_motion.hpp"
#include "wit/core/transport/dm_usb2can_serial.hpp"
#include "wit/core/vendors/dm/motor_client.hpp"
#include "wit/core/vendors/wit/motor_client.hpp"
#include "wit/core/vendors/wit/private_protocol.hpp"

#include <cassert>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <memory>
#include <optional>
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

  const std::vector<std::uint8_t> feedback_golden{
      0x03, 0x01, 0x20, 0x01, 0x03, 0x72, 0xF0, 0x00};
  assert(privateFeedbackRequest(1) == feedback_golden);
  const auto decoded = decodePrivatePacket(feedback_golden);
  assert(decoded.message_id == 0x2001);
  assert(decoded.payload.empty());

  const std::vector<std::uint8_t> nmt_golden{
      0x04, 0x01, 0x40, 0x01, 0x04, 0x01, 0xDC, 0xE3, 0x00};
  assert(privateNmtRequest(1, 1) == nmt_golden);

  const std::vector<std::uint8_t> sdo_golden{
      0x04, 0x01, 0x42, 0x08, 0x03, 0x41, 0x60, 0x02,
      0x40, 0x01, 0x01, 0x01, 0x03, 0x29, 0xBE, 0x00};
  assert(privateSdoUploadRequest(1, 0x6041, 0) == sdo_golden);

  const std::array<std::uint8_t, 4> object_value{0x34, 0x12, 0x00, 0x00};
  const auto download = privateSdoDownloadRequest(
      1, 0x2002, 2, 0x2B, object_value);
  const auto decoded_download = decodePrivatePacket(download);
  assert(decoded_download.message_id == 0x4101);
  assert(decoded_download.payload == std::vector<std::uint8_t>(
      {0x02, 0x20, 0x02, 0x2B, 0x34, 0x12, 0x00, 0x00}));

  const PrivatePacket upload_ack{
      0x5201, {0x02, 0x20, 0x02, 0x4B, 0x34, 0x12, 0x00, 0x00}};
  const auto ack = decodePrivateSdoAck(upload_ack);
  assert(ack.node_id == 1 && ack.index == 0x2002 && ack.subindex == 2);
  assert(ack.value == std::vector<std::uint8_t>({0x34, 0x12}));
  PrivatePacketStream packet_stream;
  const auto encoded_ack = encodePrivatePacket(upload_ack.message_id,
                                                upload_ack.payload);
  const auto split = encoded_ack.size() / 2;
  assert(packet_stream.feed(std::vector<std::uint8_t>(
      encoded_ack.begin(), encoded_ack.begin() + split)).empty());
  const auto streamed = packet_stream.feed(std::vector<std::uint8_t>(
      encoded_ack.begin() + split, encoded_ack.end()));
  assert(streamed.size() == 1 && streamed.front().message_id == 0x5201);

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
  WitMotorClient client(std::move(fake));
  client.requestPrivateFeedback(1);
  assert(fake_view->frames.size() == 1);
  assert(fake_view->frames.front().arbitration_id == 0x781);
  assert(fake_view->frames.front().data == feedback_golden);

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
  client.close();
  assert(!fake_view->open);

  // DM and WIT share the compact motion protocol, but vendor extensions stay
  // isolated behind backend capabilities.
  auto dm_transport = std::make_unique<FakeTransport>();
  auto* dm_transport_view = dm_transport.get();
  auto dm = makeMotorBackend("dm", std::move(dm_transport));
  const auto dm_capabilities = dm->capabilities();
  assert(dm_capabilities.backend_name == "dm");
  assert(dm_capabilities.motion_protocol == "dm_compatible");
  assert(!dm_capabilities.private_object_access);
  assert(!dm_capabilities.vendor_parameter_access);
  command.mode = ControlMode::position_velocity;
  command.position = -0.2;
  command.velocity = 0.5;
  dm->sendPositionVelocity(4, command);
  assert(dm_transport_view->frames.back().arbitration_id == 0x104);

  bool private_access_rejected = false;
  try {
    dm->requestPrivateFeedback(1);
  } catch (const std::logic_error&) {
    private_access_rejected = true;
  }
  assert(private_access_rejected);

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

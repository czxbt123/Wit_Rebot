#pragma once

#include "wit/core/types.hpp"

#include <cstdint>
#include <array>
#include <optional>
#include <vector>

namespace wit::core {

// WIT/HY private-object extension; it is intentionally not exposed by DM.
constexpr std::uint16_t kPrivateFeedbackRequestBase = 0x2000;
constexpr std::uint16_t kPrivateFeedbackAckBase = 0x3000;
constexpr std::uint16_t kPrivateNmtRequestBase = 0x4000;
constexpr std::uint16_t kPrivateSdoDownloadBase = 0x4100;
constexpr std::uint16_t kPrivateSdoUploadBase = 0x4200;
constexpr std::uint16_t kPrivateSdoDownloadAckBase = 0x5100;
constexpr std::uint16_t kPrivateSdoUploadAckBase = 0x5200;

struct PrivatePacket {
  std::uint16_t message_id{};
  std::vector<std::uint8_t> payload;
};

struct PrivateSdoAck {
  std::uint8_t node_id{};
  std::uint16_t index{};
  std::uint8_t subindex{};
  std::vector<std::uint8_t> value;
  std::optional<std::uint32_t> abort_code;
};

// Feedback payload returned by the WIT private 0x30 function. Torque remains
// in the vendor milli-peak unit because conversion to Nm is motor-model
// dependent and must not be guessed in the protocol layer.
struct PrivateMotionFeedback
{
  std::uint8_t node_id{};
  double position_rev{};
  double velocity_rps{};
  std::int16_t torque_milli_peak{};
  double driver_temperature_c{};
  double motor_temperature_c{};
  std::uint16_t statusword{};
  std::uint16_t error_code{};
  std::int8_t operation_mode{};
};

class PrivatePacketStream final {
 public:
  std::vector<PrivatePacket> feed(const std::vector<std::uint8_t>& data);
  std::size_t invalidFrames() const noexcept { return invalid_frames_; }

 private:
  std::vector<std::uint8_t> buffer_;
  std::size_t invalid_frames_{};
};

std::uint16_t crc16Xmodem(const std::vector<std::uint8_t>& data);
std::vector<std::uint8_t> cobsEncode(const std::vector<std::uint8_t>& data);
std::vector<std::uint8_t> cobsDecode(const std::vector<std::uint8_t>& data);
std::vector<std::uint8_t> encodePrivatePacket(
    std::uint16_t message_id,
    const std::vector<std::uint8_t>& payload = {});
PrivatePacket decodePrivatePacket(const std::vector<std::uint8_t>& frame);

std::vector<std::uint8_t> privateFeedbackRequest(std::uint8_t node_id);
std::vector<std::uint8_t> privateNmtRequest(
    std::uint8_t node_id, std::uint8_t command);
std::vector<std::uint8_t> privateSdoUploadRequest(
    std::uint8_t node_id, std::uint16_t index, std::uint8_t subindex = 0);
std::vector<std::uint8_t> privateSdoDownloadRequest(
    std::uint8_t node_id, std::uint16_t index, std::uint8_t subindex,
    std::uint8_t command, const std::array<std::uint8_t, 4>& raw_value);
PrivateSdoAck decodePrivateSdoAck(const PrivatePacket& packet);
PrivateMotionFeedback decodePrivateMotionFeedback(const PrivatePacket& packet);

std::vector<CanFrame> fragmentPrivatePacket(
    std::uint8_t node_id,
    const std::vector<std::uint8_t>& encoded_packet);

}  // namespace wit::core

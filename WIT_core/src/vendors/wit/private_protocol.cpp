#include "wit/core/vendors/wit/private_protocol.hpp"

#include <algorithm>
#include <cstring>
#include <stdexcept>
#include <utility>

namespace wit::core {
namespace {

void appendLe16(std::vector<std::uint8_t>& out, std::uint16_t value) {
  out.push_back(static_cast<std::uint8_t>(value & 0xFF));
  out.push_back(static_cast<std::uint8_t>((value >> 8) & 0xFF));
}

std::uint16_t readLe16(const std::vector<std::uint8_t>& data,
                       std::size_t offset) {
  if (offset + 2 > data.size()) {
    throw std::invalid_argument("truncated uint16");
  }
  return static_cast<std::uint16_t>(data[offset]) |
         static_cast<std::uint16_t>(data[offset + 1] << 8);
}

std::uint32_t readLe32(const std::vector<std::uint8_t>& data,
                       std::size_t offset) {
  if (offset + 4 > data.size()) {
    throw std::invalid_argument("truncated uint32");
  }
  return static_cast<std::uint32_t>(data[offset]) |
         (static_cast<std::uint32_t>(data[offset + 1]) << 8U) |
         (static_cast<std::uint32_t>(data[offset + 2]) << 16U) |
         (static_cast<std::uint32_t>(data[offset + 3]) << 24U);
}

float readLeFloat32(
    const std::vector<std::uint8_t>& data, std::size_t offset)
{
  const auto raw = readLe32(data, offset);
  float value{};
  static_assert(sizeof(value) == sizeof(raw), "float32 is required");
  std::memcpy(&value, &raw, sizeof(value));
  return value;
}

void validateNode(std::uint8_t node_id) {
  if (node_id > 0x7F) {
    throw std::invalid_argument("node ID must be in range 0..127");
  }
}

}  // namespace

std::uint16_t crc16Xmodem(const std::vector<std::uint8_t>& data) {
  std::uint16_t crc = 0;
  for (const auto byte : data) {
    crc ^= static_cast<std::uint16_t>(byte << 8);
    for (int bit = 0; bit < 8; ++bit) {
      crc = (crc & 0x8000U) != 0U
                ? static_cast<std::uint16_t>((crc << 1U) ^ 0x1021U)
                : static_cast<std::uint16_t>(crc << 1U);
    }
  }
  return crc;
}

std::vector<std::uint8_t> cobsEncode(const std::vector<std::uint8_t>& data) {
  std::vector<std::uint8_t> output{0};
  std::size_t code_index = 0;
  std::uint8_t code = 1;
  for (const auto byte : data) {
    if (byte == 0) {
      output[code_index] = code;
      code_index = output.size();
      output.push_back(0);
      code = 1;
      continue;
    }
    output.push_back(byte);
    ++code;
    if (code == 0xFF) {
      output[code_index] = code;
      code_index = output.size();
      output.push_back(0);
      code = 1;
    }
  }
  output[code_index] = code;
  return output;
}

std::vector<std::uint8_t> cobsDecode(const std::vector<std::uint8_t>& data) {
  if (data.empty()) {
    throw std::invalid_argument("empty COBS frame");
  }
  std::vector<std::uint8_t> output;
  std::size_t offset = 0;
  while (offset < data.size()) {
    const auto code = data[offset++];
    if (code == 0) {
      throw std::invalid_argument("embedded zero in COBS frame");
    }
    const auto end = offset + static_cast<std::size_t>(code - 1);
    if (end > data.size()) {
      throw std::invalid_argument("truncated COBS block");
    }
    output.insert(output.end(), data.begin() + offset, data.begin() + end);
    offset = end;
    if (code != 0xFF && offset < data.size()) {
      output.push_back(0);
    }
  }
  return output;
}

std::vector<std::uint8_t> encodePrivatePacket(
    std::uint16_t message_id, const std::vector<std::uint8_t>& payload) {
  if (payload.size() > 0xFFFFU) {
    throw std::invalid_argument("private payload is too long");
  }
  std::vector<std::uint8_t> body;
  body.reserve(payload.size() + 6);
  appendLe16(body, message_id);
  appendLe16(body, static_cast<std::uint16_t>(payload.size()));
  body.insert(body.end(), payload.begin(), payload.end());
  appendLe16(body, crc16Xmodem(body));
  auto encoded = cobsEncode(body);
  encoded.push_back(0);
  return encoded;
}

PrivatePacket decodePrivatePacket(const std::vector<std::uint8_t>& frame) {
  auto encoded = frame;
  if (!encoded.empty() && encoded.back() == 0) {
    encoded.pop_back();
  }
  const auto decoded = cobsDecode(encoded);
  if (decoded.size() < 6) {
    throw std::invalid_argument("private frame is too short");
  }
  const auto message_id = readLe16(decoded, 0);
  const auto payload_length = readLe16(decoded, 2);
  const auto expected = static_cast<std::size_t>(payload_length) + 6;
  if (decoded.size() != expected) {
    throw std::invalid_argument("private payload length mismatch");
  }
  const auto received_crc = readLe16(decoded, decoded.size() - 2);
  const std::vector<std::uint8_t> crc_input(decoded.begin(), decoded.end() - 2);
  if (received_crc != crc16Xmodem(crc_input)) {
    throw std::invalid_argument("private frame CRC mismatch");
  }
  return PrivatePacket{
      message_id,
      std::vector<std::uint8_t>(decoded.begin() + 4, decoded.end() - 2)};
}

std::vector<PrivatePacket> PrivatePacketStream::feed(
    const std::vector<std::uint8_t>& data) {
  buffer_.insert(buffer_.end(), data.begin(), data.end());
  std::vector<PrivatePacket> packets;
  while (true) {
    const auto boundary = std::find(buffer_.begin(), buffer_.end(), 0);
    if (boundary == buffer_.end()) {
      break;
    }
    std::vector<std::uint8_t> encoded(buffer_.begin(), boundary);
    buffer_.erase(buffer_.begin(), boundary + 1);
    if (encoded.empty()) {
      continue;
    }
    try {
      packets.push_back(decodePrivatePacket(encoded));
    } catch (const std::invalid_argument&) {
      ++invalid_frames_;
    }
  }
  return packets;
}

std::vector<std::uint8_t> privateFeedbackRequest(std::uint8_t node_id) {
  validateNode(node_id);
  return encodePrivatePacket(
      static_cast<std::uint16_t>(kPrivateFeedbackRequestBase + node_id));
}

std::vector<std::uint8_t> privateNmtRequest(
    std::uint8_t node_id, std::uint8_t command) {
  validateNode(node_id);
  return encodePrivatePacket(
      static_cast<std::uint16_t>(kPrivateNmtRequestBase + node_id), {command});
}

std::vector<std::uint8_t> privateSdoUploadRequest(
    std::uint8_t node_id, std::uint16_t index, std::uint8_t subindex) {
  validateNode(node_id);
  std::vector<std::uint8_t> payload;
  payload.reserve(8);
  appendLe16(payload, index);
  payload.push_back(subindex);
  payload.push_back(0x40);
  payload.resize(8, 0);
  return encodePrivatePacket(
      static_cast<std::uint16_t>(kPrivateSdoUploadBase + node_id), payload);
}

std::vector<std::uint8_t> privateSdoDownloadRequest(
    std::uint8_t node_id, std::uint16_t index, std::uint8_t subindex,
    std::uint8_t command, const std::array<std::uint8_t, 4>& raw_value) {
  validateNode(node_id);
  if (command != 0x2F && command != 0x2B && command != 0x23) {
    throw std::invalid_argument("unsupported expedited SDO command");
  }
  std::vector<std::uint8_t> payload;
  payload.reserve(8);
  appendLe16(payload, index);
  payload.push_back(subindex);
  payload.push_back(command);
  payload.insert(payload.end(), raw_value.begin(), raw_value.end());
  return encodePrivatePacket(
      static_cast<std::uint16_t>(kPrivateSdoDownloadBase + node_id), payload);
}

PrivateSdoAck decodePrivateSdoAck(const PrivatePacket& packet) {
  std::uint8_t node_id{};
  if (packet.message_id >= kPrivateSdoUploadAckBase &&
      packet.message_id <= kPrivateSdoUploadAckBase + 0x7F) {
    node_id = static_cast<std::uint8_t>(
        packet.message_id - kPrivateSdoUploadAckBase);
  } else if (packet.message_id >= kPrivateSdoDownloadAckBase &&
             packet.message_id <= kPrivateSdoDownloadAckBase + 0x7F) {
    node_id = static_cast<std::uint8_t>(
        packet.message_id - kPrivateSdoDownloadAckBase);
  } else {
    throw std::invalid_argument("not a private SDO acknowledgement");
  }
  if (packet.payload.size() != 8) {
    throw std::invalid_argument("private SDO acknowledgement must be 8 bytes");
  }
  const auto index = readLe16(packet.payload, 0);
  const auto subindex = packet.payload[2];
  const auto command = packet.payload[3];
  if (command == 0x80) {
    return {node_id, index, subindex, {}, readLe32(packet.payload, 4)};
  }
  if (command == 0x60) {
    return {node_id, index, subindex, {}, std::nullopt};
  }
  if ((command & 0xE0U) != 0x40U || (command & 0x02U) == 0U) {
    throw std::invalid_argument("unsupported private SDO response command");
  }
  const auto unused = (command & 0x01U) != 0U
                          ? static_cast<std::size_t>((command >> 2U) & 0x03U)
                          : 0U;
  return {node_id, index, subindex,
          std::vector<std::uint8_t>(packet.payload.begin() + 4,
                                    packet.payload.end() - unused),
          std::nullopt};
}

PrivateMotionFeedback decodePrivateMotionFeedback(const PrivatePacket& packet)
{
  if (packet.message_id <= kPrivateFeedbackAckBase ||
      packet.message_id > kPrivateFeedbackAckBase + 0x7FU)
  {
    throw std::invalid_argument("not a private motion feedback packet");
  }
  if (packet.payload.size() != 20U)
  {
    throw std::invalid_argument(
        "private motion feedback payload must be 20 bytes");
  }
  const auto read_i16 = [&packet](std::size_t offset)
  {
    return static_cast<std::int16_t>(readLe16(packet.payload, offset));
  };
  return PrivateMotionFeedback{
      static_cast<std::uint8_t>(
          packet.message_id - kPrivateFeedbackAckBase),
      static_cast<double>(readLeFloat32(packet.payload, 0)),
      static_cast<double>(readLeFloat32(packet.payload, 4)),
      read_i16(8),
      static_cast<double>(read_i16(10)) * 0.1,
      static_cast<double>(read_i16(12)) * 0.1,
      readLe16(packet.payload, 14),
      readLe16(packet.payload, 16),
      static_cast<std::int8_t>(packet.payload[18])};
}

std::vector<CanFrame> fragmentPrivatePacket(
    std::uint8_t node_id,
    const std::vector<std::uint8_t>& encoded_packet)
{
  validateNode(node_id);
  if (encoded_packet.empty())
  {
    throw std::invalid_argument("cannot fragment an empty private packet");
  }
  const auto arbitration_id = static_cast<std::uint32_t>(0x780U + node_id);
  constexpr std::size_t payload_limit = 8U;
  std::vector<CanFrame> frames;
  for (std::size_t offset = 0;
       offset < encoded_packet.size();
       offset += payload_limit)
  {
    const auto end = std::min(offset + payload_limit, encoded_packet.size());
    std::vector<std::uint8_t> payload(
        encoded_packet.begin() + offset, encoded_packet.begin() + end);
    frames.push_back(CanFrame{
        arbitration_id,
        std::move(payload),
        false});
  }
  return frames;
}

}  // namespace wit::core

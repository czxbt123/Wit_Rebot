#include "wit/core/compact_motion.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <stdexcept>

namespace wit::core {
namespace {

std::uint32_t floatToUInt(double value, double low, double high, int bits) {
  const auto clipped = std::clamp(value, low, high);
  const auto span = static_cast<double>((1U << bits) - 1U);
  return static_cast<std::uint32_t>((clipped - low) * span / (high - low));
}

double uintToFloat(std::uint32_t value, double low, double high, int bits) {
  const auto span = static_cast<double>((1U << bits) - 1U);
  return static_cast<double>(value) * (high - low) / span + low;
}

std::array<std::uint8_t, 4> float32LittleEndian(double value) {
  if (!std::isfinite(value)) {
    throw std::invalid_argument("float32 command value must be finite");
  }
  static_assert(sizeof(float) == sizeof(std::uint32_t),
                "WIT protocol requires IEEE-754 float32");
  const auto narrowed = static_cast<float>(value);
  std::uint32_t raw{};
  std::memcpy(&raw, &narrowed, sizeof(raw));
  return {
      static_cast<std::uint8_t>(raw & 0xFFU),
      static_cast<std::uint8_t>((raw >> 8U) & 0xFFU),
      static_cast<std::uint8_t>((raw >> 16U) & 0xFFU),
      static_cast<std::uint8_t>((raw >> 24U) & 0xFFU),
  };
}

}  // namespace

std::array<std::uint8_t, 8> enablePayload() {
  return {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC};
}

std::array<std::uint8_t, 8> disablePayload() {
  return {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFD};
}

std::array<std::uint8_t, 8> clearErrorPayload() {
  return {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFB};
}

std::array<std::uint8_t, 8> setZeroPayload() {
  return {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFE};
}

std::array<std::uint8_t, 8> encodeMit(
    double position, double velocity, double kp, double kd, double torque,
    const MotionLimits& limits) {
  if (!(limits.position_max > 0 && limits.velocity_max > 0 &&
        limits.torque_max > 0)) {
    throw std::invalid_argument("MIT limits must be positive");
  }
  const auto p = floatToUInt(
      position, -limits.position_max, limits.position_max, 16);
  const auto v = floatToUInt(
      velocity, -limits.velocity_max, limits.velocity_max, 12);
  const auto k_p = floatToUInt(kp, 0.0, 500.0, 12);
  const auto k_d = floatToUInt(kd, 0.0, 5.0, 12);
  const auto t = floatToUInt(
      torque, -limits.torque_max, limits.torque_max, 12);
  return {
      static_cast<std::uint8_t>((p >> 8) & 0xFF),
      static_cast<std::uint8_t>(p & 0xFF),
      static_cast<std::uint8_t>((v >> 4) & 0xFF),
      static_cast<std::uint8_t>(((v & 0xF) << 4) | ((k_p >> 8) & 0xF)),
      static_cast<std::uint8_t>(k_p & 0xFF),
      static_cast<std::uint8_t>((k_d >> 4) & 0xFF),
      static_cast<std::uint8_t>(((k_d & 0xF) << 4) | ((t >> 8) & 0xF)),
      static_cast<std::uint8_t>(t & 0xFF),
  };
}

std::array<std::uint8_t, 8> encodePositionVelocity(
    double position, double velocity_limit) {
  if (!std::isfinite(position) || !std::isfinite(velocity_limit) ||
      velocity_limit <= 0.0) {
    throw std::invalid_argument(
        "POS_VEL position must be finite and velocity limit positive");
  }
  const auto p = float32LittleEndian(position);
  const auto v = float32LittleEndian(velocity_limit);
  return {p[0], p[1], p[2], p[3], v[0], v[1], v[2], v[3]};
}

std::array<std::uint8_t, 8> encodeVelocity(double velocity) {
  const auto v = float32LittleEndian(velocity);
  return {v[0], v[1], v[2], v[3], 0, 0, 0, 0};
}

std::array<std::uint8_t, 8> storeParametersPayload(std::uint8_t motor_id) {
  return {motor_id, 0, 0xAA, 0x01, 0, 0, 0, 0};
}

std::array<std::uint8_t, 30> encodeWitUsb2CanTx(const CanFrame& frame) {
  if (frame.extended || frame.arbitration_id > 0x7FFU) {
    throw std::invalid_argument("only 11-bit CAN identifiers are supported");
  }
  if (frame.data.size() > 8) {
    throw std::invalid_argument("classic CAN payload exceeds eight bytes");
  }
  std::array<std::uint8_t, 30> output{
      0x55, 0xAA, 0x1E, 0x03, 0x01, 0x00, 0x00, 0x00,
      0x0A, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
      0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
      0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
  output[13] = static_cast<std::uint8_t>(frame.arbitration_id & 0xFF);
  output[14] = static_cast<std::uint8_t>((frame.arbitration_id >> 8) & 0xFF);
  output[15] = static_cast<std::uint8_t>((frame.arbitration_id >> 16) & 0xFF);
  output[16] = static_cast<std::uint8_t>((frame.arbitration_id >> 24) & 0xFF);
  output[18] = static_cast<std::uint8_t>(frame.data.size());
  std::copy(frame.data.begin(), frame.data.end(), output.begin() + 21);
  return output;
}

std::vector<CanFrame> extractWitUsb2CanRxFrames(
    std::vector<std::uint8_t>& buffer) {
  std::vector<CanFrame> frames;
  constexpr std::size_t packet_size = 16;
  while (buffer.size() >= packet_size) {
    const auto start = std::find(buffer.begin(), buffer.end(), 0xAA);
    if (start == buffer.end()) {
      buffer.clear();
      break;
    }
    buffer.erase(buffer.begin(), start);
    if (buffer.size() < packet_size) {
      break;
    }
    if (buffer[15] != 0x55) {
      buffer.erase(buffer.begin());
      continue;
    }
    const auto data_length = static_cast<std::size_t>(buffer[2] & 0x0F);
    if (data_length <= 8) {
      const auto arbitration_id =
          static_cast<std::uint32_t>(buffer[3]) |
          (static_cast<std::uint32_t>(buffer[4]) << 8U) |
          (static_cast<std::uint32_t>(buffer[5]) << 16U) |
          (static_cast<std::uint32_t>(buffer[6]) << 24U);
      frames.push_back(CanFrame{
          arbitration_id,
          std::vector<std::uint8_t>(buffer.begin() + 7,
                                    buffer.begin() + 7 + data_length),
          false});
    }
    buffer.erase(buffer.begin(), buffer.begin() + packet_size);
  }
  return frames;
}

MotionFeedback decodeMotionFeedback(
    const std::vector<std::uint8_t>& data,
    const MotionLimits& limits) {
  if (data.size() != 8) {
    throw std::invalid_argument("motion feedback must contain eight bytes");
  }
  if (!(limits.position_max > 0 && limits.velocity_max > 0 &&
        limits.torque_max > 0)) {
    throw std::invalid_argument("motion-feedback limits must be positive");
  }
  const auto position_raw =
      (static_cast<std::uint32_t>(data[1]) << 8U) | data[2];
  const auto velocity_raw =
      (static_cast<std::uint32_t>(data[3]) << 4U) | (data[4] >> 4U);
  const auto torque_raw =
      (static_cast<std::uint32_t>(data[4] & 0x0F) << 8U) | data[5];
  return MotionFeedback{
      static_cast<std::uint8_t>(data[0] & 0x0F),
      static_cast<std::uint8_t>(data[0] >> 4U),
      uintToFloat(position_raw, -limits.position_max, limits.position_max, 16),
      uintToFloat(velocity_raw, -limits.velocity_max, limits.velocity_max, 12),
      uintToFloat(torque_raw, -limits.torque_max, limits.torque_max, 12),
      static_cast<double>(data[6]),
      static_cast<double>(data[7])};
}

}  // namespace wit::core

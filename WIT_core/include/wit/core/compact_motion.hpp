#pragma once

#include "wit/core/types.hpp"

#include <array>
#include <cstdint>
#include <vector>

namespace wit::core {

std::array<std::uint8_t, 8> enablePayload();
std::array<std::uint8_t, 8> disablePayload();
std::array<std::uint8_t, 8> clearErrorPayload();
std::array<std::uint8_t, 8> setZeroPayload();

std::array<std::uint8_t, 8> encodeMit(
    double position,
    double velocity,
    double kp,
    double kd,
    double torque,
    const MotionLimits& limits);

std::array<std::uint8_t, 8> encodePositionVelocity(
    double position, double velocity_limit);
std::array<std::uint8_t, 8> encodeVelocity(double velocity);
std::array<std::uint8_t, 8> storeParametersPayload(std::uint8_t motor_id);

std::array<std::uint8_t, 30> encodeWitUsb2CanTx(const CanFrame& frame);

std::vector<CanFrame> extractWitUsb2CanRxFrames(
    std::vector<std::uint8_t>& buffer);

MotionFeedback decodeMotionFeedback(
    const std::vector<std::uint8_t>& data,
    const MotionLimits& limits);

}  // namespace wit::core

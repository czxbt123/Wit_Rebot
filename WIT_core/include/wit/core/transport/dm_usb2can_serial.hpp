#pragma once

#include "wit/core/transport/can_transport.hpp"

#include <array>
#include <memory>
#include <string>
#include <vector>

namespace wit::core {

// Encode/decode the serial bridge envelope around classic CAN frames. Keeping
// this framing beside the adapter prevents transport details leaking into the
// shared motor protocol.
std::array<std::uint8_t, 30> encodeDmUsb2CanTx(const CanFrame& frame);
std::vector<CanFrame> extractDmUsb2CanRxFrames(
    std::vector<std::uint8_t>& buffer);

// Serial transport for the classic Damiao USB2CAN adapter used by both current
// arms. The adapter is transport only; WIT and DM protocol selection happens
// in their respective motor backends.
class DmUsb2CanSerialTransport final : public ICanTransport
{
 public:
  explicit DmUsb2CanSerialTransport(
      const std::string& device, int baud_rate = 921600);
  ~DmUsb2CanSerialTransport() override;

  DmUsb2CanSerialTransport(const DmUsb2CanSerialTransport&) = delete;
  DmUsb2CanSerialTransport& operator=(
      const DmUsb2CanSerialTransport&) = delete;

  bool isOpen() const noexcept override;
  void send(const CanFrame& frame) override;
  std::optional<CanFrame> receive(
      std::chrono::milliseconds timeout) override;
  void close() noexcept override;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace wit::core

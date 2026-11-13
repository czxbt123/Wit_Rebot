#pragma once

#include "wit/core/transport.hpp"

#include <memory>
#include <string>

namespace wit::core {

// Serial-side transport for the WIT USB2CAN adapter. On Ubuntu the adapter
// normally appears as /dev/ttyACM0 while the motor side remains classic CAN.
class WitUsb2CanSerialTransport final : public ICanTransport {
 public:
  explicit WitUsb2CanSerialTransport(
      const std::string& device, int baud_rate = 921600);
  ~WitUsb2CanSerialTransport() override;

  WitUsb2CanSerialTransport(const WitUsb2CanSerialTransport&) = delete;
  WitUsb2CanSerialTransport& operator=(const WitUsb2CanSerialTransport&) = delete;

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

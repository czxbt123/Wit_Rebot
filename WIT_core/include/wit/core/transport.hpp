#pragma once

#include "wit/core/types.hpp"

#include <chrono>
#include <optional>

namespace wit::core {

class ICanTransport {
 public:
  virtual ~ICanTransport() = default;
  virtual bool isOpen() const noexcept = 0;
  virtual void send(const CanFrame& frame) = 0;
  virtual std::optional<CanFrame> receive(std::chrono::milliseconds timeout) = 0;
  virtual void close() noexcept = 0;
};

}  // namespace wit::core

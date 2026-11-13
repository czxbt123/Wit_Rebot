#include "wit/core/wit_usb2can_serial.hpp"

#include "wit/core/compact_motion.hpp"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <cstdint>
#include <deque>
#include <stdexcept>
#include <system_error>
#include <vector>

#ifdef _WIN32

namespace wit::core {

struct WitUsb2CanSerialTransport::Impl {};

WitUsb2CanSerialTransport::WitUsb2CanSerialTransport(
    const std::string&, int)
    : impl_(std::make_unique<Impl>()) {
  throw std::runtime_error(
      "C++ WIT_USB2CAN serial transport currently requires Ubuntu/Linux");
}
WitUsb2CanSerialTransport::~WitUsb2CanSerialTransport() = default;
bool WitUsb2CanSerialTransport::isOpen() const noexcept { return false; }
void WitUsb2CanSerialTransport::send(const CanFrame&) {
  throw std::runtime_error("WIT_USB2CAN transport is not open");
}
std::optional<CanFrame> WitUsb2CanSerialTransport::receive(
    std::chrono::milliseconds) { return std::nullopt; }
void WitUsb2CanSerialTransport::close() noexcept {}

}  // namespace wit::core

#else

#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

namespace wit::core {
namespace {

speed_t baudConstant(int baud_rate) {
  switch (baud_rate) {
    case 115200: return B115200;
#ifdef B460800
    case 460800: return B460800;
#endif
#ifdef B921600
    case 921600: return B921600;
#endif
    default:
      throw std::invalid_argument("unsupported WIT_USB2CAN serial baud rate");
  }
}

void throwSystemError(const char* operation) {
  throw std::system_error(errno, std::generic_category(), operation);
}

}  // namespace

struct WitUsb2CanSerialTransport::Impl {
  int fd{-1};
  std::vector<std::uint8_t> receive_buffer;
  std::deque<CanFrame> pending;

  Impl(const std::string& device, int baud_rate) {
    fd = ::open(device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) {
      throwSystemError("open WIT_USB2CAN serial device");
    }
    try {
      termios settings{};
      if (::tcgetattr(fd, &settings) != 0) {
        throwSystemError("read WIT_USB2CAN serial settings");
      }
      ::cfmakeraw(&settings);
      const auto speed = baudConstant(baud_rate);
      if (::cfsetispeed(&settings, speed) != 0 ||
          ::cfsetospeed(&settings, speed) != 0) {
        throwSystemError("set WIT_USB2CAN serial speed");
      }
      settings.c_cflag |= CLOCAL | CREAD;
      settings.c_cflag &= ~CSTOPB;
      settings.c_cflag &= ~PARENB;
      settings.c_cflag &= ~CSIZE;
      settings.c_cflag |= CS8;
      settings.c_cc[VMIN] = 0;
      settings.c_cc[VTIME] = 0;
      if (::tcsetattr(fd, TCSANOW, &settings) != 0) {
        throwSystemError("configure WIT_USB2CAN serial device");
      }
      ::tcflush(fd, TCIOFLUSH);
    } catch (...) {
      ::close(fd);
      fd = -1;
      throw;
    }
  }

  ~Impl() {
    if (fd >= 0) {
      ::close(fd);
    }
  }

  void parsePending() {
    auto frames = extractWitUsb2CanRxFrames(receive_buffer);
    for (auto& frame : frames) {
      pending.push_back(std::move(frame));
    }
  }
};

WitUsb2CanSerialTransport::WitUsb2CanSerialTransport(
    const std::string& device, int baud_rate)
    : impl_(std::make_unique<Impl>(device, baud_rate)) {}

WitUsb2CanSerialTransport::~WitUsb2CanSerialTransport() = default;

bool WitUsb2CanSerialTransport::isOpen() const noexcept {
  return impl_ && impl_->fd >= 0;
}

void WitUsb2CanSerialTransport::send(const CanFrame& frame) {
  if (!isOpen()) {
    throw std::runtime_error("WIT_USB2CAN transport is not open");
  }
  const auto packet = encodeWitUsb2CanTx(frame);
  std::size_t written = 0;
  while (written < packet.size()) {
    const auto result = ::write(
        impl_->fd, packet.data() + written, packet.size() - written);
    if (result > 0) {
      written += static_cast<std::size_t>(result);
      continue;
    }
    if (result < 0 && errno == EINTR) {
      continue;
    }
    if (result < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
      pollfd descriptor{impl_->fd, POLLOUT, 0};
      const auto ready = ::poll(&descriptor, 1, 10);
      if (ready > 0) {
        continue;
      }
      if (ready == 0) {
        throw std::runtime_error("WIT_USB2CAN serial write timed out");
      }
    }
    throwSystemError("write WIT_USB2CAN serial frame");
  }
}

std::optional<CanFrame> WitUsb2CanSerialTransport::receive(
    std::chrono::milliseconds timeout) {
  if (!isOpen()) {
    throw std::runtime_error("WIT_USB2CAN transport is not open");
  }
  impl_->parsePending();
  if (!impl_->pending.empty()) {
    auto frame = std::move(impl_->pending.front());
    impl_->pending.pop_front();
    return frame;
  }

  const auto deadline = std::chrono::steady_clock::now() + timeout;
  bool first_poll = true;
  while (first_poll || std::chrono::steady_clock::now() < deadline) {
    first_poll = false;
    const auto now = std::chrono::steady_clock::now();
    const auto remaining = deadline > now
                               ? std::chrono::duration_cast<std::chrono::milliseconds>(
                                     deadline - now).count()
                               : 0;
    pollfd descriptor{impl_->fd, POLLIN, 0};
    const auto ready = ::poll(
        &descriptor, 1, static_cast<int>(std::max<std::int64_t>(0, remaining)));
    if (ready < 0) {
      if (errno == EINTR) {
        continue;
      }
      throwSystemError("poll WIT_USB2CAN serial device");
    }
    if (ready == 0) {
      break;
    }
    std::uint8_t chunk[512];
    const auto count = ::read(impl_->fd, chunk, sizeof(chunk));
    if (count > 0) {
      impl_->receive_buffer.insert(
          impl_->receive_buffer.end(), chunk, chunk + count);
      impl_->parsePending();
      if (!impl_->pending.empty()) {
        auto frame = std::move(impl_->pending.front());
        impl_->pending.pop_front();
        return frame;
      }
      continue;
    }
    if (count < 0 && errno != EAGAIN && errno != EWOULDBLOCK &&
        errno != EINTR) {
      throwSystemError("read WIT_USB2CAN serial device");
    }
  }
  return std::nullopt;
}

void WitUsb2CanSerialTransport::close() noexcept {
  if (impl_ && impl_->fd >= 0) {
    ::close(impl_->fd);
    impl_->fd = -1;
  }
}

}  // namespace wit::core

#endif

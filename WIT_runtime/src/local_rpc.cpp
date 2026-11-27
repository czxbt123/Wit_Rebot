#include "wit/runtime/local_rpc.hpp"

#include <array>
#include <atomic>
#include <cerrno>
#include <cstring>
#include <stdexcept>
#include <thread>
#include <utility>
#include <vector>

#ifdef _WIN32
#define NOMINMAX
#include <winsock2.h>
#include <ws2tcpip.h>
using SocketHandle = SOCKET;
constexpr SocketHandle kInvalidSocket = INVALID_SOCKET;
static void closeSocket(SocketHandle socket) { closesocket(socket); }
#else
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>
using SocketHandle = int;
constexpr SocketHandle kInvalidSocket = -1;
static void closeSocket(SocketHandle socket) { ::close(socket); }
#endif

namespace wit::runtime {
namespace {

class SocketGuard final {
 public:
  explicit SocketGuard(SocketHandle handle = kInvalidSocket) : handle_(handle) {}
  ~SocketGuard() { reset(); }
  SocketGuard(const SocketGuard&) = delete;
  SocketGuard& operator=(const SocketGuard&) = delete;
  SocketHandle get() const { return handle_; }
  bool valid() const { return handle_ != kInvalidSocket; }
  void reset(SocketHandle replacement = kInvalidSocket) {
    if (valid()) closeSocket(handle_);
    handle_ = replacement;
  }
 private:
  SocketHandle handle_;
};

bool waitReadable(SocketHandle socket, long milliseconds) {
  fd_set read_set;
  FD_ZERO(&read_set);
  FD_SET(socket, &read_set);
  timeval timeout{milliseconds / 1000, (milliseconds % 1000) * 1000};
#ifdef _WIN32
  return select(0, &read_set, nullptr, nullptr, &timeout) > 0;
#else
  return select(socket + 1, &read_set, nullptr, nullptr, &timeout) > 0;
#endif
}

void sendAll(SocketHandle socket, const std::string& data) {
  // A monitor can close its socket while a reply is in flight.
#ifdef MSG_NOSIGNAL
  constexpr int flags = MSG_NOSIGNAL;
#else
  constexpr int flags = 0;
#endif
  std::size_t sent = 0;
  while (sent < data.size()) {
    const auto count = ::send(socket, data.data() + sent,
                              static_cast<int>(data.size() - sent), flags);
    if (count <= 0) throw std::runtime_error("witd RPC response send failed");
    sent += static_cast<std::size_t>(count);
  }
}

}  // namespace

LocalRpcServer::LocalRpcServer(std::string host, std::uint16_t port)
    : host_(std::move(host)), port_(port) {
  if (host_ != "127.0.0.1" && host_ != "localhost") {
    throw std::invalid_argument("witd RPC must bind to localhost");
  }
  if (port_ == 0) throw std::invalid_argument("witd RPC port must be non-zero");
}

void LocalRpcServer::serve(const Handler& handler,
                           const DisconnectHandler& on_disconnect,
                           const std::atomic_bool& stop_requested,
                           const std::function<bool()>& should_yield) {
#ifdef _WIN32
  WSADATA data{};
  if (WSAStartup(MAKEWORD(2, 2), &data) != 0) {
    throw std::runtime_error("WSAStartup failed");
  }
#endif
  SocketGuard server(::socket(AF_INET, SOCK_STREAM, 0));
  if (!server.valid()) throw std::runtime_error("witd RPC socket failed");
  int reuse = 1;
  setsockopt(server.get(), SOL_SOCKET, SO_REUSEADDR,
             reinterpret_cast<const char*>(&reuse), sizeof(reuse));
  sockaddr_in address{};
  address.sin_family = AF_INET;
  address.sin_port = htons(port_);
  address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  if (::bind(server.get(), reinterpret_cast<sockaddr*>(&address),
             sizeof(address)) != 0 ||
      ::listen(server.get(), 1) != 0) {
    throw std::runtime_error("witd RPC could not bind/listen on localhost");
  }

  std::atomic<ClientId> next_client_id{1};
  std::atomic_bool yielding{false};
  std::vector<std::thread> clients;
  while (!stop_requested.load()) {
    if (should_yield && should_yield()) {
      yielding.store(true);
      break;
    }
    if (!waitReadable(server.get(), 100)) continue;
    sockaddr_in peer{};
#ifdef _WIN32
    int peer_size = sizeof(peer);
#else
    socklen_t peer_size = sizeof(peer);
#endif
    const auto accepted = ::accept(
        server.get(), reinterpret_cast<sockaddr*>(&peer), &peer_size);
    if (accepted == kInvalidSocket) continue;
    const auto client_id = next_client_id.fetch_add(1);
    clients.emplace_back([accepted, client_id, &handler, &on_disconnect,
                          &stop_requested, &yielding] {
      SocketGuard client(accepted);
      std::string buffer;
      try {
        while (!stop_requested.load() && !yielding.load()) {
          if (!waitReadable(client.get(), 100)) continue;
          std::array<char, 4096> chunk{};
          const auto count = ::recv(client.get(), chunk.data(),
                                    static_cast<int>(chunk.size()), 0);
          if (count <= 0) break;
          buffer.append(chunk.data(), static_cast<std::size_t>(count));
          if (buffer.size() > 65536) {
            throw std::runtime_error("witd RPC request exceeds 64 KiB");
          }
          std::size_t boundary{};
          while ((boundary = buffer.find('\n')) != std::string::npos) {
            auto request = buffer.substr(0, boundary);
            buffer.erase(0, boundary + 1);
            if (!request.empty() && request.back() == '\r') request.pop_back();
            auto response = handler(client_id, request);
            response.push_back('\n');
            sendAll(client.get(), response);
          }
        }
      } catch (...) {
        // A broken client is treated exactly like a normal disconnect.
      }
      on_disconnect(client_id);
    });
  }
  for (auto& client : clients) {
    if (client.joinable()) client.join();
  }
#ifdef _WIN32
  WSACleanup();
#endif
}

}  // namespace wit::runtime

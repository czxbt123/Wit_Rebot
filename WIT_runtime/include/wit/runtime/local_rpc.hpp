#pragma once

#include <atomic>
#include <cstdint>
#include <functional>
#include <string>

namespace wit::runtime {

// Small localhost-only request/response transport.  It deliberately owns no
// robot logic: witd remains the sole hardware owner and supplies the handler.
class LocalRpcServer final {
 public:
  using ClientId = std::uint64_t;
  using Handler = std::function<std::string(ClientId, const std::string&)>;
  using DisconnectHandler = std::function<void(ClientId)>;

  LocalRpcServer(std::string host, std::uint16_t port);
  void serve(const Handler& handler,
             const DisconnectHandler& on_disconnect,
             const std::atomic_bool& stop_requested,
             const std::function<bool()>& should_yield = {});

 private:
  std::string host_;
  std::uint16_t port_{};
};

}  // namespace wit::runtime

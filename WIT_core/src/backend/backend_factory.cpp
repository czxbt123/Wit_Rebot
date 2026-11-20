#include "wit/core/backend/backend_factory.hpp"

#include "wit/core/vendors/dm/motor_client.hpp"
#include "wit/core/vendors/wit/motor_client.hpp"

#include <stdexcept>
#include <utility>

namespace wit::core {

std::unique_ptr<IMotorBackend> makeMotorBackend(
    const std::string& backend_name,
    std::unique_ptr<ICanTransport> transport)
{
  if (backend_name == "wit")
  {
    return std::make_unique<WitMotorClient>(std::move(transport));
  }
  if (backend_name == "dm")
  {
    return std::make_unique<DmMotorClient>(std::move(transport));
  }
  throw std::invalid_argument("backend must be 'wit' or 'dm'");
}

}  // namespace wit::core

#include "wit/core/backend/backend_factory.hpp"

#include "wit/core/vendors/dm/motor_client.hpp"

#ifdef WIT_WITH_HIGH_TORQUE
#include "wit/core/vendors/high_torque/motor_client.hpp"
#endif

#include <stdexcept>
#include <utility>

namespace wit::core {

std::unique_ptr<IMotorBackend> makeMotorBackend(
    const std::string& backend_name,
    std::unique_ptr<ICanTransport> transport)
{
  if (backend_name == "dm")
  {
    return std::make_unique<DmMotorClient>(std::move(transport));
  }
  throw std::invalid_argument("backend must be 'dm'");
}

bool highTorqueBackendAvailable() noexcept
{
#ifdef WIT_WITH_HIGH_TORQUE
  return true;
#else
  return false;
#endif
}

std::unique_ptr<IMotorBackend> makeHighTorqueMotorBackend(
    const std::string& vendor_config_path)
{
#ifdef WIT_WITH_HIGH_TORQUE
  return std::make_unique<HighTorqueMotorClient>(vendor_config_path);
#else
  (void)vendor_config_path;
  throw std::runtime_error(
      "HighTorque backend is not compiled; configure with "
      "-DWIT_WITH_HIGH_TORQUE=ON");
#endif
}

}  // namespace wit::core

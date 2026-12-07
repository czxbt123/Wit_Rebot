#include "wit/core/backend/backend_factory.hpp"

#include "wit/core/backend/shadow_motor_backend.hpp"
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

std::unique_ptr<IMotorBackend> makeMujocoMotorBackend(
    const std::string& host,
    std::uint16_t port,
    const std::string& product_id,
    std::vector<MujocoMotorMapping> mappings)
{
  return makeSimulatorMotorBackend(
      "mujoco", host, port, product_id, std::move(mappings));
}

std::unique_ptr<IMotorBackend> makeSimulatorMotorBackend(
    const std::string& simulator_name,
    const std::string& host,
    std::uint16_t port,
    const std::string& product_id,
    std::vector<MujocoMotorMapping> mappings)
{
  return std::make_unique<MujocoMotorClient>(
      simulator_name, host, port, product_id, std::move(mappings));
}

std::unique_ptr<IMotorBackend> makeShadowMotorBackend(
    std::unique_ptr<IMotorBackend> primary,
    std::unique_ptr<IMotorBackend> shadow,
    const std::string& comparison_csv_path)
{
  return std::make_unique<ShadowMotorBackend>(
      std::move(primary), std::move(shadow), comparison_csv_path);
}

}  // namespace wit::core

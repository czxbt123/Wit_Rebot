#include "../src/runtime_identity.hpp"

#include <stdexcept>
#include <string>

using wit_runtime_ros2_control::matchesRuntime;

namespace
{
constexpr auto hardware = "WitRebotHTRuntimeSystem";
constexpr auto simulator = "WitRebotHTSimulationSystem";

std::string hello(const std::string & backend, const std::string & motion)
{
  return R"({"ok":true,"protocol":"WIT_RPC/1","service":"witd","product":"WIT_REBOT_HT_V1",)"
         R"("backend":")" + backend + R"(","motion_protocol":")" + motion +
         R"(","read_only":false,"features":["arm_path"]})";
}

void check(bool condition)
{
  if (!condition) {throw std::runtime_error("unexpected runtime identity decision");}
}
}  // namespace

int main()
{
  const auto real = hello("high_torque", "panthera_ht_sdk_serial");
  check(matchesRuntime(hardware, "hardware", real));
  check(matchesRuntime(hardware, "", hello("panthera_ht", "panthera_ht_sdk_serial")));
  check(!matchesRuntime(hardware, "mujoco", real));
  check(!matchesRuntime(hardware, "hardware", hello("high_torque", "wit_simulator_motor_bridge")));
  for (const auto * model : {"mujoco", "isaac", "gazebo"}) {
    const auto simulated = hello(model, "wit_simulator_motor_bridge");
    check(matchesRuntime(simulator, model, simulated));
    check(!matchesRuntime(hardware, "hardware", simulated));
    check(!matchesRuntime(hardware, model, simulated));
    check(!matchesRuntime(simulator, model, real));
    check(!matchesRuntime(simulator, "", simulated));
    check(!matchesRuntime(simulator, model, hello(model, "panthera_ht_sdk_serial")));
  }
  check(!matchesRuntime(simulator, "isaac", hello("gazebo", "wit_simulator_motor_bridge")));
  const auto expect_invalid = [&real](const std::string & field, const std::string & replacement) {
      auto bad = real;
      bad.replace(bad.find(field), field.size(), replacement);
      check(!matchesRuntime(hardware, "hardware", bad));
    };
  expect_invalid("WIT_REBOT_HT_V1", "DM_REBOT_V1");
  expect_invalid("WIT_RPC/1", "WIT_RPC/2");
  expect_invalid("witd", "wrong_service");
  expect_invalid("false", "true");
  expect_invalid("false", "0");
  expect_invalid("false", "\"false\"");
  expect_invalid("false", "null");
  expect_invalid("read_only", "missing");
  expect_invalid("false", "true,\"read_only\":false");
  check(!matchesRuntime(hardware, "hardware", real + "{}"));
  check(!matchesRuntime(hardware, "hardware", "{}"));
  const std::string legacy = R"({"ok":true,"protocol":"WIT_RPC/1"})";
  check(matchesRuntime("RebotArmRuntimeSystem", "", legacy));
  check(!matchesRuntime(hardware, "", legacy));
}

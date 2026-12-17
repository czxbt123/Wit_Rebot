#pragma once

#include <json/json.h>

#include <memory>
#include <string>

namespace wit_runtime_ros2_control
{

// The HT hardware component name is also the identity exposed to drawing
// clients. A simulator must never qualify for that name, even on port 8765.
inline bool matchesRuntime(
  const std::string & component, const std::string & expected_backend,
  const std::string & response)
{
  Json::CharReaderBuilder settings;
  Json::CharReaderBuilder::strictMode(&settings.settings_);
  settings["stackLimit"] = 32;
  std::unique_ptr<Json::CharReader> reader(settings.newCharReader());
  Json::Value hello;
  try {
    if (!reader->parse(response.data(), response.data() + response.size(), &hello, nullptr) ||
      !hello.isObject() || hello["ok"] != true || hello["protocol"] != "WIT_RPC/1")
    {
      return false;
    }
  } catch (const Json::Exception &) {
    return false;
  }
  if (component == "RebotArmRuntimeSystem" && expected_backend.empty()) {
    // The DM workspace has its own deployment and still uses protocol-only HELLO.
    return true;
  }
  if (hello["service"] != "witd" || hello["product"] != "WIT_REBOT_HT_V1" ||
    hello["read_only"] != false)
  {
    return false;
  }
  const auto & backend = hello["backend"];
  const auto & protocol = hello["motion_protocol"];
  if (component == "WitRebotHTRuntimeSystem") {
    return (expected_backend.empty() || expected_backend == "hardware") &&
           (backend == "high_torque" || backend == "panthera_ht") &&
           protocol == "panthera_ht_sdk_serial";
  }
  return component == "WitRebotHTSimulationSystem" &&
         (expected_backend == "mujoco" || expected_backend == "isaac" ||
         expected_backend == "gazebo") &&
         backend == expected_backend && protocol == "wit_simulator_motor_bridge";
}

}  // namespace wit_runtime_ros2_control

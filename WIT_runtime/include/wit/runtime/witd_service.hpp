#pragma once

#include "wit/runtime/runtime.hpp"
#include "wit/runtime/wit_profile.hpp"

#include <cstdint>
#include <functional>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

namespace wit::runtime {

// Application protocol used by Web/ROS adapters.  This class is deliberately
// above RuntimeCore so no client can write a CAN frame or own the serial port.
class WitdService final {
 public:
  using ArmPosVelFilter = std::function<std::vector<double>(
      const std::vector<double>& nominal_positions,
      const std::vector<double>& velocity_limits,
      const std::vector<double>& actual_positions,
      const std::vector<double>& actual_velocities)>;

  explicit WitdService(
      RuntimeCore& runtime,
      std::string instance_id = "default",
      ArmPosVelFilter arm_posvel_filter = {});
  std::string handle(std::uint64_t client_id, const std::string& request) noexcept;
  void clientDisconnected(std::uint64_t client_id) noexcept;

 private:
  struct MotorSession {
    std::string mode;
    double software_min{};
    double software_max{};
    bool limits_initialized{false};
    double target_position{};
  };

  std::string dispatch(std::uint64_t client_id, const std::string& request);
  void claimControl(std::uint64_t client_id);
  std::string snapshotJson(bool heartbeat, bool live_only = false);
  std::string motorJson(std::uint8_t motor_id) const;
  std::string motorJson(
      std::uint8_t motor_id, const std::vector<std::uint8_t>& active,
      const RuntimeFeedback* sample) const;
  const WitJointProfile& profile(std::uint8_t motor_id) const;
  void ensureScanned(std::uint8_t motor_id);

  RuntimeCore& runtime_;
  std::string instance_id_;
  std::map<std::uint8_t, RuntimeFeedback> observed_;
  std::map<std::uint8_t, MotorSession> sessions_;
  std::mutex mutex_;
  std::optional<std::uint64_t> control_owner_;
  ArmPosVelFilter arm_posvel_filter_;
};

}  // namespace wit::runtime

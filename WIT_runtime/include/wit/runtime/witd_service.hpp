#pragma once

#include "wit/runtime/runtime.hpp"
#include "wit/runtime/wit_profile.hpp"

#include <cstdint>
#include <atomic>
#include <fstream>
#include <functional>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

namespace wit::runtime {

struct RpcLifecycle {
  bool read_only{};
  std::string owner_token;
  // Owned by the server, outlives the service and all client handlers.
  std::atomic_bool* stop_requested{};
};

// Application protocol used by Web/ROS adapters.  This class is deliberately
// above RuntimeCore so no client can write a CAN frame or own the serial port.
class WitdService final {
 public:
  using ArmPosVelFilter = std::function<std::vector<double>(
      const std::vector<double>& nominal_positions,
      const std::vector<double>& velocity_limits,
      const std::vector<double>& actual_positions,
      const std::vector<double>& actual_velocities)>;
  using ArmMitFeedforward = std::function<std::vector<double>(
      const std::vector<double>& target_positions,
      const std::vector<double>& target_velocities)>;

  // Product-specific controller construction remains in witd_main. The RPC
  // service owns arbitration and invokes these hooks only after confirming
  // that the persistent runtime is fully disabled.
  struct DemoHooks {
    std::function<void(
        const std::string& mode,
        const std::vector<std::uint8_t>& selected_motor_ids)> start_gravity;
    std::function<void()> stop_gravity;
  };

  explicit WitdService(
      RuntimeCore& runtime,
      std::string instance_id = "default",
      ArmPosVelFilter arm_posvel_filter = {},
      DemoHooks demo_hooks = {},
      ArmMitFeedforward arm_mit_feedforward = {},
      RpcLifecycle lifecycle = {});
  ~WitdService();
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
  void ensureNoDemoTask(const char* operation) const;
  std::string taskJson() const;
  void stopDemoTask(const std::string& result);
  std::string gripperTaskJson() const;
  void startGripperGrasp(
      std::uint64_t client_id, const std::string& mode,
      double minimum_travel_rad);
  void stopGripperGrasp(const std::string& result);
  void runGripperGrasp(
      std::string mode, double minimum_travel_rad,
      double start_position_rad, double initial_torque_nm);
  std::string armPathTaskJson() const;
  void startArmPath(
      std::uint64_t client_id,
      std::vector<std::vector<double>> points,
      double keyframe_period_s,
      double velocity_limit_rad_s);
  void stopArmPath();
  void reapArmPath();
  void runArmPath(
      std::vector<std::vector<double>> points,
      double keyframe_period_s,
      double velocity_limit_rad_s);

  RuntimeCore& runtime_;
  std::string instance_id_;
  std::map<std::uint8_t, RuntimeFeedback> observed_;
  std::map<std::uint8_t, MotorSession> sessions_;
  std::mutex mutex_;
  std::optional<std::uint64_t> control_owner_;
  ArmPosVelFilter arm_posvel_filter_;
  DemoHooks demo_hooks_;
  ArmMitFeedforward arm_mit_feedforward_;
  RpcLifecycle lifecycle_;
  std::string task_kind_{"idle"};
  std::string task_mode_;
  std::string task_result_;
  std::string task_error_;
  std::vector<std::uint8_t> task_motor_ids_;
  bool task_csv_enabled_{false};
  std::string task_csv_path_;
  std::ofstream task_csv_;
  RuntimeCore::Clock::time_point task_started_{};

  mutable std::mutex gripper_mutex_;
  std::thread gripper_thread_;
  std::atomic_bool gripper_stop_{false};
  std::optional<std::uint64_t> gripper_owner_;
  std::string gripper_result_{"idle"};
  std::string gripper_error_;
  double gripper_target_position_rad_{};
  double gripper_measured_position_rad_{};
  double gripper_velocity_rad_s_{};
  double gripper_torque_nm_{};
  double gripper_closure_travel_rad_{};
  double gripper_required_travel_rad_{};
  double gripper_target_lag_rad_{};
  double gripper_required_lag_rad_{};
  double gripper_required_torque_nm_{};
  double gripper_contact_dwell_s_{};
  bool gripper_travel_ok_{false};
  bool gripper_velocity_ok_{false};
  bool gripper_torque_ok_{false};
  bool gripper_lag_ok_{false};
  bool gripper_dwell_ok_{false};

  // Cartesian arrow execution is uploaded once, then sampled beside the
  // hardware owner.  This avoids Python/RPC scheduling jitter and prevents
  // every browser keyframe from restarting the drive's POS_VEL planner.
  mutable std::mutex arm_path_mutex_;
  std::thread arm_path_thread_;
  std::atomic_bool arm_path_stop_{false};
  std::atomic_bool arm_path_running_{false};
  std::optional<std::uint64_t> arm_path_owner_;
  std::string arm_path_result_{"idle"};
  std::string arm_path_error_;
  std::vector<double> arm_path_final_command_;
  std::size_t arm_path_source_points_{};
  double arm_path_duration_s_{};
};

}  // namespace wit::runtime

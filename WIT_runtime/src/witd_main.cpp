#include "wit/core/backend/backend_factory.hpp"
#include "wit/core/transport/dm_usb2can_serial.hpp"
#include "wit/control/gravity/gravity_feedforward.hpp"
#include "wit/control/impedance/joint_impedance.hpp"
#include "wit/control/interfaces/gravity_model.hpp"
#include "wit/control/interfaces/kinematics_model.hpp"
#include "wit/control/kinematics/cartesian_endpoint_trim.hpp"
#include "wit/control/position/posvel_gravity_feedforward.hpp"
#include "wit/control/transition/cartesian_linear.hpp"
#include "wit/control/transition/jerk_limited.hpp"
#include "wit/control/transition/minimum_jerk.hpp"
#include "wit/runtime/controlled_exit.hpp"
#include "wit/runtime/runtime.hpp"
#include "wit/runtime/local_rpc.hpp"
#include "wit/runtime/witd_service.hpp"
#include "wit/runtime/wit_profile.hpp"

#ifdef WIT_WITH_PINOCCHIO
#include "wit/pinocchio/dynamics_model.hpp"
#include "wit/pinocchio/gravity_model.hpp"
#include "wit/pinocchio/kinematics_model.hpp"
#endif

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cctype>
#include <cmath>
#include <cerrno>
#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <conio.h>
#include <windows.h>
#else
#include <fcntl.h>
#include <sys/file.h>
#include <sys/select.h>
#include <unistd.h>
#endif

namespace {

std::atomic_bool interrupted{false};
std::atomic_uint termination_signals{0};

void onSignal(int) {
  termination_signals.fetch_add(1);
  interrupted.store(true);
}

enum class Mode {
  status,
  self_test,
  probe_disabled,
  hardware_info,
  motor_zero,
  gravity_test,
  fk_preview,
  kinematics_test,
  kinematics_console,
  serve,
  monitor_disabled,
  version
};

enum class KinematicsControlMode { position_velocity, mit };
enum class ExitPolicy { disable, return_home };
enum class GravityCompensationMode { free, damped, velocity_lock };
enum class KinematicsTargetKind {
  relative_pose,
  absolute_pose,
  joint_target,
  joint_delta
};

struct Options {
  Mode mode{Mode::status};
  std::string instance_id{"dm_arm"};
  std::string backend{"dm"};
  std::string transport_type{"dm_usb2can_serial"};
  std::string vendor_config;
  std::string device{"/dev/ttyACM0"};
  int baud{921600};
  bool use_simulator{false};
  std::string simulator_name{"mujoco"};
  std::string simulator_host{"127.0.0.1"};
  int simulator_port{9765};
  bool use_shadow_simulator{false};
  std::string shadow_simulator_name{"mujoco"};
  std::string shadow_simulator_host{"127.0.0.1"};
  int shadow_simulator_port{9765};
  std::string shadow_simulator_log{"logs/witd/simulator_shadow.csv"};
  double rate_hz{25.0};
  // Tracks whether --rate-hz was supplied. Offline self-test otherwise uses
  // the deployment control rate, while commissioning modes keep their own
  // configured default.
  bool rate_hz_explicit{false};
  double duration_s{10.0};
  int probe_timeout_ms{500};
  std::uint8_t zero_motor_id{0};
  bool zero_all_motors{false};
  bool zero_preview{false};
  std::vector<std::uint8_t> motors{4};
  std::string urdf_path{WIT_DEFAULT_URDF_PATH};
  // Optional rigid load selected by the launcher. It augments the URDF model
  // in memory and never writes parameters to a motor.
  std::optional<wit::control::PayloadInertia> payload;
  std::string log_dir{"logs/witd"};
  bool gravity_csv_log{false};
  // Gravity mode is selected at launch time. The damped default preserves
  // the controller profile selected by configs/active.yaml.
  GravityCompensationMode gravity_compensation_mode{
      GravityCompensationMode::damped};
  // Velocity lock follows manual motion, then captures the new pose after the
  // end effector has remained quiet. Parameters belong to the robot profile.
  std::optional<std::vector<double>> gravity_lock_kp;
  std::optional<std::vector<double>> gravity_lock_kd;
  std::optional<std::vector<double>> gravity_lock_braking_kd;
  std::optional<std::vector<double>> gravity_lock_ki;
  std::optional<std::vector<double>> gravity_lock_integral_limits_nm;
  std::optional<std::vector<double>> gravity_lock_bias_preload_scales;
  std::optional<std::vector<double>>
      gravity_lock_joint_relock_speed_limits_rad_s;
  wit::control::JointPdExecution gravity_lock_pd_execution{
      wit::control::JointPdExecution::drive_side};
  double gravity_lock_linear_release_m_s{0.04};
  double gravity_lock_angular_release_rad_s{0.08};
  double gravity_lock_linear_relock_m_s{0.02};
  double gravity_lock_angular_relock_rad_s{0.04};
  double gravity_lock_settle_s{0.15};
  double gravity_lock_braking_settle_s{0.08};
  double gravity_lock_braking_max_s{0.40};
  double gravity_lock_filter_tau_s{0.03};
  double gravity_lock_startup_s{0.60};
  double gravity_lock_max_follow_s{0.80};
  double gravity_lock_minimum_hold_s{0.15};
  std::optional<std::vector<double>>
      gravity_lock_external_torque_thresholds_nm;
  std::optional<std::vector<double>> gravity_lock_external_bias_limits_nm;
  double gravity_lock_external_release_ratio{0.60};
  double gravity_lock_external_on_s{0.04};
  double gravity_lock_external_off_s{0.08};
  double gravity_lock_external_residual_filter_tau_s{0.05};
  double gravity_lock_external_acceleration_filter_tau_s{0.04};
  double gravity_lock_external_bias_adaptation_tau_s{2.0};
  bool read_only_rpc{false};
  bool console_verbose{false};
  std::optional<std::vector<double>> console_two_point_target;
  ExitPolicy exit_policy{ExitPolicy::disable};
  bool confirm_supported{false};
  KinematicsControlMode kinematics_control_mode{
      KinematicsControlMode::position_velocity};
  double dx_m{0.005};
  double dy_m{0.0};
  double dz_m{0.0};
  bool relative_xyz_explicit{false};
  double move_duration_s{3.0};
  // MoveL limits apply to TCP motion. Joint limits are checked separately
  // after every Cartesian sample has been converted by continuous IK.
  double movel_linear_speed_m_s{0.05};
  double movel_angular_speed_rad_s{0.5};
  double settle_s{1.0};
  double console_settle_timeout_s{8.0};
  // Normal-exit safe-home speed. Python launchers override this from
  // WIT_commissioning/config/Wit_Rebot_commissioning.yaml.
  double safe_home_velocity_limit_rad_s{
      wit::runtime::kDefaultSafeHomeVelocityLimitRadS};
  bool safe_home_on_console_exit{false};
  double velocity_limit_rad_s{0.05};
  std::optional<std::vector<double>> joint_velocity_limits_rad_s;
  double max_joint_step_rad{0.08};
  double mit_kp{2.0};
  double mit_kd{1.0};
  bool mit_kp_scalar_explicit{false};
  bool mit_kd_scalar_explicit{false};
  std::optional<std::vector<double>> mit_kp_list;
  std::optional<std::vector<double>> mit_kd_list;
  std::optional<std::vector<double>> mit_tau_scales;
  std::optional<std::vector<double>> mit_tau_scales_start;
  // Small host-side torque offsets for repeatable static MIT error. These are
  // runtime values only and are never written to the motor flash.
  std::optional<std::vector<double>> mit_torque_biases_nm;
  std::optional<std::vector<double>> mit_negative_direction_biases_nm;
  std::optional<std::vector<double>> mit_positive_direction_biases_nm;
  double mit_direction_velocity_deadband_rad_s{
      wit::runtime::witMitTrajectoryProfile()
          .direction_velocity_deadband_rad_s};
  double mit_direction_bias_ramp_nm_per_s{
      wit::runtime::witMitTrajectoryProfile().bias_ramp_nm_per_s};
  // Optional iterative endpoint learning for repetitive MIT commissioning.
  // Each completed endpoint updates only the next cycle's command trim.
  bool mit_endpoint_trim{false};
  double mit_endpoint_trim_gain{0.8};
  double mit_endpoint_trim_limit_rad{0.02};
  // Experimental settle-phase integral trim. Zero keeps it disabled because
  // encoder quantisation and static friction can otherwise cause trim drift.
  double mit_endpoint_fine_trim_rate{0.0};
  double mit_endpoint_fine_trim_delay_s{0.5};
  std::optional<std::vector<double>> mit_start_trim;
  std::optional<std::vector<double>> mit_target_trim;
  // POS_VEL uses the motor's internal position loop, so a bounded endpoint
  // command trim can identify repeatable load/friction error without writing
  // controller gains to motor flash.
  bool posvel_endpoint_trim{false};
  double posvel_endpoint_trim_gain{0.8};
  double posvel_endpoint_trim_limit_rad{0.03};
  // Ignore errors smaller than the motor feedback grid. This prevents the
  // endpoint learner from alternating between two adjacent encoder values.
  double posvel_endpoint_trim_deadband_rad{0.0};
  std::vector<std::uint8_t> posvel_trim_motor_ids{1, 2, 3, 4, 5, 6};
  std::optional<std::vector<double>> posvel_start_trim;
  std::optional<std::vector<double>> posvel_target_trim;
  // 交互式POS_VEL到点后使用低频笛卡尔外环消除静态末端误差。
  bool posvel_cartesian_trim{false};
  double posvel_cartesian_trim_rate_hz{10.0};
  double posvel_cartesian_trim_gain{0.25};
  double posvel_cartesian_trim_step_rad{0.002};
  double posvel_cartesian_trim_limit_rad{0.02};
  double posvel_cartesian_trim_deadband_rad{0.0001};
  std::optional<std::vector<double>>
      posvel_cartesian_trim_deadbands_rad;
  double posvel_cartesian_trim_delay_s{0.5};
  // Only integrate residual error while the planned joint is slow. This
  // prevents ordinary trajectory lag from winding up the position offset.
  double posvel_cartesian_trim_velocity_gate_rad_s{0.05};
  // The host trim changes position smoothly, but the motor's internal
  // POS_VEL loop can otherwise release static friction and catch up at the
  // full transit speed. Cap only the stationary endpoint phase.
  double posvel_cartesian_trim_settle_velocity_limit_rad_s{0.10};
  double posvel_cartesian_trim_start_fraction{0.5};
  std::vector<std::uint8_t> posvel_cartesian_trim_motor_ids{
      1, 2, 3, 4, 5, 6};
  // POS_VEL点到点运动可选Ruckig S曲线；安全回零仍使用已验证的五次轨迹。
  bool posvel_jerk_limited_trajectory{false};
  double posvel_trajectory_minimum_duration_s{0.5};
  std::optional<std::vector<double>> posvel_max_velocity_rad_s;
  std::optional<std::vector<double>> posvel_max_acceleration_rad_s2;
  std::optional<std::vector<double>> posvel_max_jerk_rad_s3;
  int repeat_cycles{1};
  bool zero_cycle_start{false};
  // Explicit cycle endpoints let the commissioning test repeat between two
  // non-zero poses. An optional waypoint keeps every segment inside the
  // existing maximum-joint-step safety bound.
  std::optional<std::vector<double>> cycle_start_joints;
  std::optional<std::vector<double>> cycle_waypoint_joints;
  bool confirm_kinematics_test{false};
  bool confirm_kinematics_console{false};
  std::string rpc_host{"127.0.0.1"};
  int rpc_port{8765};
  std::optional<std::vector<double>> fk_joints;
  std::optional<std::vector<double>> joint_target;
  std::optional<std::vector<double>> joint_delta;
  std::optional<std::array<double, 3>> target_xyz;
  std::optional<std::array<double, 3>> target_rpy;

  Options() {
    const auto deployment = wit::runtime::witDeploymentProfile();
    transport_type = deployment.transport_type;
    vendor_config = deployment.vendor_config;
    if (transport_type == "high_torque_sdk_serial")
    {
      backend = "high_torque";
      instance_id = "wit_rebot_ht_arm";
    }
    device = deployment.device;
    baud = deployment.baud;
    rate_hz = deployment.commissioning_rate_hz;
    log_dir = deployment.log_root;
  }
};

void usage(std::ostream& output) {
  output
      << "usage:\n"
      << "  witd --status|--version\n"
      << "  witd --self-test [--rate-hz 500]\n"
      << "  witd --serve [--instance-id dm_arm] "
         "[--backend dm|high_torque]\n"
      << "       [--transport dm_usb2can_serial|high_torque_sdk_serial]\n"
      << "       [--device /dev/ttyACM0] "
         "[--rpc-host 127.0.0.1] [--rpc-port 8765]\n"
      << "       [--vendor-config configs/vendors/high_torque/"
         "Wit_Rebot_HT_follower_sdk.yaml]\n"
      << "       [--simulator mujoco|gazebo|isaac@127.0.0.1:9765]\n"
      << "       [--mujoco 127.0.0.1:9765]  # compatibility alias\n"
      << "       [--shadow-simulator mujoco@127.0.0.1:9765 "
         "--shadow-log logs/witd/simulator_shadow.csv]\n"
      << "  witd --probe-disabled [--device /dev/ttyACM0] [--baud 921600]\n"
      << "  witd --hardware-info (Wit_Rebot_HT; read-only)\n"
      << "  witd --set-motor-zero <1..7|all> [--zero-preview] (Wit_Rebot_HT)\n"
      << "  witd --monitor-disabled [--rpc-port 8765] (Wit_Rebot_HT/Linux)\n"
      << "  witd --gravity-test --confirm-supported --motors 4 "
         "[--rate-hz 25] [--duration-s 10] [--csv]\n"
      << "       [--gravity-mode free|damped|velocity_lock]\n"
      << "       [--gravity-lock-kp '8,12,12,10,8,8' "
         "--gravity-lock-kd '1.5,2.5,2.5,2,1.2,1.2']\n"
      << "       [--gravity-lock-braking-kd '2,4,3.5,2.5,1.5,1.5' "
         "--gravity-lock-braking-settle-s 0.08 "
         "--gravity-lock-braking-max-s 0.40]\n"
      << "       [--gravity-lock-joint-relock-speeds "
         "'0.03,0.03,0.03,0.03,0.03,0.03']\n"
      << "       [--gravity-lock-ki '1,4,3,3,1,1' "
         "--gravity-lock-integral-limits '0.3,0.5,0.5,0.4,0.3,0.3']\n"
      << "       [--gravity-lock-bias-preload-scales '0,0.5,0.5,0.5,0,0']\n"
      << "       [--gravity-lock-linear-release 0.04 "
         "--gravity-lock-angular-release 0.08]\n"
      << "       [--gravity-lock-linear-relock 0.02 "
         "--gravity-lock-angular-relock 0.04]\n"
      << "       [--gravity-lock-settle-s 0.15 "
         "--gravity-lock-filter-tau-s 0.03]\n"
      << "       [--gravity-lock-startup-s 0.60 "
         "--gravity-lock-max-follow-s 0.80 "
         "--gravity-lock-minimum-hold-s 0.15]\n"
      << "       [--gravity-lock-pd-execution host_side|drive_side]\n"
      << "       [--gravity-lock-external-torque-thresholds "
         "'0.6,0.8,0.8,0.4,0.25,0.2']\n"
      << "       [--gravity-lock-external-bias-limits "
         "'1.5,3,3,1.5,0.8,0.5']\n"
      << "       [--gravity-lock-external-release-ratio 0.6 "
         "--gravity-lock-external-on-s 0.04 "
         "--gravity-lock-external-off-s 0.08]\n"
      << "       [--gravity-lock-external-residual-filter-tau-s 0.05 "
         "--gravity-lock-external-acceleration-filter-tau-s 0.04]\n"
      << "       [--gravity-lock-external-bias-adaptation-tau-s 2.0]\n"
      << "       [--payload-frame tcp_link --payload-mass-kg 0.5]\n"
      << "       [--payload-com-m '0,0,0.08' "
         "--payload-inertia-kg-m2 'i00,...,i22']\n"
      << "       [--exit-policy disable|home "
         "--safe-home-velocity-limit 0.5]\n"
      << "       [--read-only-rpc --rpc-host 127.0.0.1 --rpc-port 8765] "
         "[--console-verbose]\n"
      << "  witd --fk-preview --joints '0,-0.5,-1,0,0,0'\n"
      << "  witd --kinematics-test [--control-mode posvel|mit] "
         "[--dx 0.005 --dy 0 --dz 0]\n"
      << "       [--target-xyz 'x,y,z' [--target-rpy 'r,p,y']]\n"
      << "       [--joint-target 'j1,...,j6' | "
         "--joint-delta 'dj1,...,dj6']\n"
      << "       [--move-duration-s 3 --settle-s 1] "
         "[--velocity-limit 0.05]\n"
      << "       [--max-joint-step 0.08 --mit-kp 2 --mit-kd 1] "
         "[--confirm-kinematics-test]\n"
      << "       [--zero-cycle-start --repeat-cycles 3]\n"
      << "       [--cycle-start-joints 'j1,...,j6']\n"
      << "       [--cycle-waypoint-joints 'j1,...,j6']\n"
      << "       [--mit-kp-list '40,40,80,18,18,18']\n"
      << "       [--mit-kd-list '3,3,5,2,2,2']\n"
      << "       [--mit-tau-scales '0.9,0.9,0.79,0.8,0.5,0.8']\n"
      << "       [--mit-tau-scales-start '0.9,0.3,0.2,0.3,0.5,0.8']\n"
      << "       [--mit-torque-biases '0,0,0,0,0,0']\n"
      << "       [--mit-negative-direction-biases '0,0,0,-0.07,0,0']\n"
      << "       [--mit-positive-direction-biases '0,0,0,0.05,0,0']\n"
      << "       [--mit-endpoint-trim --mit-endpoint-trim-gain 0.8]\n"
      << "       [--mit-endpoint-trim-limit 0.08]\n"
      << "       [--mit-endpoint-fine-trim-rate 0.0]\n"
      << "       [--mit-endpoint-fine-trim-delay-s 0.5]\n"
      << "       [--mit-start-trim 'j1,...,j6' --mit-target-trim 'j1,...,j6']\n"
      << "       [--posvel-endpoint-trim --posvel-endpoint-trim-gain 0.8]\n"
      << "       [--posvel-endpoint-trim-limit 0.03 "
         "--posvel-endpoint-trim-deadband 0.0008]\n"
      << "       [--posvel-trim-motors '2,3,4']\n"
      << "       [--posvel-start-trim 'j1,...,j6' --posvel-target-trim 'j1,...,j6']\n"
      << "  witd --kinematics-console [--control-mode posvel|mit] "
         "[--rate-hz 200]\n"
      << "       [--move-duration-s 4 --settle-s 1] "
         "[--velocity-limit 0.05 | "
         "--joint-velocity-limits '0.5,0.5,0.5,1,1,1']\n"
      << "       [--console-settle-timeout-s 8] "
      << "[--safe-home-on-exit --safe-home-velocity-limit 0.5]\n"
      << "       [--read-only-rpc --rpc-host 127.0.0.1 --rpc-port 8765] "
         "[--console-verbose]\n"
      << "       [--max-joint-step 0.08 --mit-kp 2 --mit-kd 1] "
         "[--confirm-kinematics-console]\n"
      << "       [--console-two-point-target 'j1,...,j6']\n"
      << "       [--movel-linear-speed 0.05 "
         "--movel-angular-speed 0.5]\n"
      << "       [--mit-kp-list '40,60,100,30,10,10']\n"
      << "       [--mit-kd-list '3,4,5,3,0.2,0.2']\n"
      << "       [--mit-tau-scales '0,1.083,1.027,0.75,0,0']\n"
      << "       [--mit-torque-biases '0,0,0,0,0,0']\n"
      << "       [--mit-negative-direction-biases '0,0,0,-0.07,0,0']\n"
      << "       [--mit-positive-direction-biases '0,0,0,0.05,0,0']\n"
      << "       [--posvel-cartesian-trim "
         "--posvel-cartesian-trim-rate-hz 10]\n"
      << "       [--posvel-cartesian-trim-gain 0.25 "
         "--posvel-cartesian-trim-step 0.002]\n"
      << "       [--posvel-cartesian-trim-limit 0.02 "
         "--posvel-cartesian-trim-deadband 0.0001]\n"
      << "       [--posvel-cartesian-trim-deadbands "
         "'0.0005,0.0007,0.0007,0.0007,0.0005,0.0005']\n"
      << "       [--posvel-cartesian-trim-delay-s 0.5]\n"
      << "       [--posvel-cartesian-trim-velocity-gate 0.05 "
         "--posvel-cartesian-trim-settle-velocity-limit 0.10]\n"
      << "       [--posvel-cartesian-trim-start-fraction 0.5]\n"
      << "       [--posvel-cartesian-trim-motors '2,3,4']\n"
      << "       [--posvel-jerk-limited-trajectory "
         "--posvel-minimum-duration-s 0.5]\n"
      << "       [--posvel-trajectory-velocity-limits "
         "'0.5,0.5,0.5,0.5,0.5,0.5']\n"
      << "       [--posvel-max-accelerations '0.5,0.5,0.5,0.5,0.5,0.5']\n"
      << "       [--posvel-max-jerks '2,2,2,2,2,2']\n"
      << "\n--probe-disabled never enables a motor. --gravity-test may enable the "
         "selected J1..J6 motors.\n"
      << "--kinematics-test without its confirmation flag is read-only: it "
         "probes disabled feedback and prints an FK/IK plan.\n";
}

std::string requireValue(int argc, char** argv, int& index) {
  if (++index >= argc) {
    throw std::invalid_argument(std::string("missing value after ") +
                                argv[index - 1]);
  }
  return argv[index];
}

std::vector<std::uint8_t> parseMotorList(const std::string& text) {
  std::vector<std::uint8_t> result;
  std::set<int> unique;
  std::stringstream input(text);
  std::string token;
  while (std::getline(input, token, ',')) {
    if (token.empty()) {
      throw std::invalid_argument("motor list contains an empty item");
    }
    const auto value = std::stoi(token);
    if (value < 1 || value > 6 || !unique.insert(value).second) {
      throw std::invalid_argument(
          "gravity-test motors must be unique values in J1..J6");
    }
    result.push_back(static_cast<std::uint8_t>(value));
  }
  if (result.empty()) {
    throw std::invalid_argument("gravity-test requires at least one motor");
  }
  return result;
}

std::vector<double> parseDoubleList(
    const std::string& text, std::size_t expected, const char* label) {
  std::vector<double> result;
  std::stringstream input(text);
  std::string token;
  while (std::getline(input, token, ',')) {
    if (token.empty()) {
      throw std::invalid_argument(std::string(label) +
                                  " contains an empty item");
    }
    const auto value = std::stod(token);
    if (!std::isfinite(value)) {
      throw std::invalid_argument(std::string(label) + " must be finite");
    }
    result.push_back(value);
  }
  if (result.size() != expected) {
    throw std::invalid_argument(
        std::string(label) + " requires " + std::to_string(expected) +
        " comma-separated values");
  }
  return result;
}

std::array<double, 3> parseTriple(
    const std::string& text, const char* label) {
  const auto values = parseDoubleList(text, 3, label);
  return {values[0], values[1], values[2]};
}

Options parseOptions(int argc, char** argv) {
  Options options;
  for (int index = 1; index < argc; ++index) {
    const std::string argument = argv[index];
    if (argument == "--status") {
      options.mode = Mode::status;
    } else if (argument == "--self-test") {
      options.mode = Mode::self_test;
    } else if (argument == "--probe-disabled") {
      options.mode = Mode::probe_disabled;
    } else if (argument == "--hardware-info") {
      options.mode = Mode::hardware_info;
    } else if (argument == "--set-motor-zero") {
      const auto joint = requireValue(argc, argv, index);
      if (joint == "all") {
        options.zero_all_motors = true;
      } else if (joint.size() == 1 && joint.front() >= '1' &&
                 joint.front() <= '7') {
        options.zero_motor_id =
            static_cast<std::uint8_t>(joint.front() - '0');
      } else {
        throw std::invalid_argument(
            "set-motor-zero requires J1..J7 or all");
      }
      options.mode = Mode::motor_zero;
    } else if (argument == "--zero-preview") {
      options.zero_preview = true;
    } else if (argument == "--monitor-disabled") {
      options.mode = Mode::monitor_disabled;
    } else if (argument == "--gravity-test") {
      options.mode = Mode::gravity_test;
    } else if (argument == "--fk-preview") {
      options.mode = Mode::fk_preview;
    } else if (argument == "--kinematics-test") {
      options.mode = Mode::kinematics_test;
    } else if (argument == "--kinematics-console") {
      options.mode = Mode::kinematics_console;
    } else if (argument == "--serve") {
      options.mode = Mode::serve;
    } else if (argument == "--version") {
      options.mode = Mode::version;
    } else if (argument == "--instance-id") {
      options.instance_id = requireValue(argc, argv, index);
    } else if (argument == "--backend") {
      options.backend = requireValue(argc, argv, index);
    } else if (argument == "--transport") {
      options.transport_type = requireValue(argc, argv, index);
    } else if (argument == "--vendor-config") {
      options.vendor_config = requireValue(argc, argv, index);
    } else if (argument == "--device") {
      options.device = requireValue(argc, argv, index);
    } else if (argument == "--baud") {
      options.baud = std::stoi(requireValue(argc, argv, index));
    } else if (argument == "--mujoco" || argument == "--simulator" ||
               argument == "--shadow-simulator") {
      const auto endpoint = requireValue(argc, argv, index);
      auto address = endpoint;
      std::string selected_name{"mujoco"};
      if (argument == "--simulator" || argument == "--shadow-simulator") {
        const auto name_separator = endpoint.find('@');
        if (name_separator == std::string::npos || name_separator == 0 ||
            name_separator + 1 >= endpoint.size()) {
          throw std::invalid_argument(
              "simulator endpoint must be NAME@HOST:PORT");
        }
        selected_name = endpoint.substr(0, name_separator);
        address = endpoint.substr(name_separator + 1);
      }
      const auto separator = address.rfind(':');
      if (separator == std::string::npos || separator == 0 ||
          separator + 1 >= address.size()) {
        throw std::invalid_argument("simulator endpoint must contain HOST:PORT");
      }
      const auto selected_host = address.substr(0, separator);
      const auto selected_port = std::stoi(address.substr(separator + 1));
      if (argument == "--shadow-simulator") {
        options.shadow_simulator_name = selected_name;
        options.shadow_simulator_host = selected_host;
        options.shadow_simulator_port = selected_port;
        options.use_shadow_simulator = true;
      } else {
        options.simulator_name = selected_name;
        options.simulator_host = selected_host;
        options.simulator_port = selected_port;
        options.use_simulator = true;
      }
    } else if (argument == "--shadow-log") {
      options.shadow_simulator_log = requireValue(argc, argv, index);
    } else if (argument == "--rpc-host") {
      options.rpc_host = requireValue(argc, argv, index);
    } else if (argument == "--rpc-port") {
      options.rpc_port = std::stoi(requireValue(argc, argv, index));
    } else if (argument == "--rate-hz") {
      options.rate_hz = std::stod(requireValue(argc, argv, index));
      options.rate_hz_explicit = true;
    } else if (argument == "--duration-s") {
      options.duration_s = std::stod(requireValue(argc, argv, index));
    } else if (argument == "--probe-timeout-ms") {
      options.probe_timeout_ms =
          std::stoi(requireValue(argc, argv, index));
    } else if (argument == "--motors") {
      options.motors = parseMotorList(requireValue(argc, argv, index));
    } else if (argument == "--urdf") {
      options.urdf_path = requireValue(argc, argv, index);
    } else if (argument == "--payload-frame") {
      if (!options.payload.has_value()) {
        options.payload.emplace();
      }
      options.payload->frame = requireValue(argc, argv, index);
    } else if (argument == "--payload-mass-kg") {
      if (!options.payload.has_value()) {
        options.payload.emplace();
      }
      options.payload->mass_kg =
          std::stod(requireValue(argc, argv, index));
    } else if (argument == "--payload-com-m") {
      if (!options.payload.has_value()) {
        options.payload.emplace();
      }
      const auto values = parseDoubleList(
          requireValue(argc, argv, index), 3, "payload-com-m");
      std::copy(values.begin(), values.end(),
                options.payload->center_of_mass_m.begin());
    } else if (argument == "--payload-inertia-kg-m2") {
      if (!options.payload.has_value()) {
        options.payload.emplace();
      }
      const auto values = parseDoubleList(
          requireValue(argc, argv, index), 9,
          "payload-inertia-kg-m2");
      std::copy(values.begin(), values.end(),
                options.payload->inertia_kg_m2.begin());
    } else if (argument == "--log-dir") {
      options.log_dir = requireValue(argc, argv, index);
    } else if (argument == "--csv") {
      options.gravity_csv_log = true;
    } else if (argument == "--gravity-mode") {
      const auto value = requireValue(argc, argv, index);
      if (value == "free") {
        options.gravity_compensation_mode = GravityCompensationMode::free;
      } else if (value == "damped") {
        options.gravity_compensation_mode = GravityCompensationMode::damped;
      } else if (value == "velocity_lock") {
        options.gravity_compensation_mode =
            GravityCompensationMode::velocity_lock;
      } else {
        throw std::invalid_argument(
            "gravity-mode must be 'free', 'damped' or 'velocity_lock'");
      }
    } else if (argument == "--gravity-lock-kp") {
      options.gravity_lock_kp = parseDoubleList(
          requireValue(argc, argv, index), 6, "gravity-lock-kp");
    } else if (argument == "--gravity-lock-kd") {
      options.gravity_lock_kd = parseDoubleList(
          requireValue(argc, argv, index), 6, "gravity-lock-kd");
    } else if (argument == "--gravity-lock-braking-kd") {
      options.gravity_lock_braking_kd = parseDoubleList(
          requireValue(argc, argv, index), 6,
          "gravity-lock-braking-kd");
    } else if (argument == "--gravity-lock-ki") {
      options.gravity_lock_ki = parseDoubleList(
          requireValue(argc, argv, index), 6, "gravity-lock-ki");
    } else if (argument == "--gravity-lock-integral-limits") {
      options.gravity_lock_integral_limits_nm = parseDoubleList(
          requireValue(argc, argv, index), 6,
          "gravity-lock-integral-limits");
    } else if (argument == "--gravity-lock-bias-preload-scales") {
      options.gravity_lock_bias_preload_scales = parseDoubleList(
          requireValue(argc, argv, index), 6,
          "gravity-lock-bias-preload-scales");
    } else if (argument == "--gravity-lock-joint-relock-speeds") {
      options.gravity_lock_joint_relock_speed_limits_rad_s = parseDoubleList(
          requireValue(argc, argv, index), 6,
          "gravity-lock-joint-relock-speeds");
    } else if (argument == "--gravity-lock-linear-release") {
      options.gravity_lock_linear_release_m_s =
          std::stod(requireValue(argc, argv, index));
    } else if (argument == "--gravity-lock-angular-release") {
      options.gravity_lock_angular_release_rad_s =
          std::stod(requireValue(argc, argv, index));
    } else if (argument == "--gravity-lock-linear-relock") {
      options.gravity_lock_linear_relock_m_s =
          std::stod(requireValue(argc, argv, index));
    } else if (argument == "--gravity-lock-angular-relock") {
      options.gravity_lock_angular_relock_rad_s =
          std::stod(requireValue(argc, argv, index));
    } else if (argument == "--gravity-lock-settle-s") {
      options.gravity_lock_settle_s =
          std::stod(requireValue(argc, argv, index));
    } else if (argument == "--gravity-lock-braking-settle-s") {
      options.gravity_lock_braking_settle_s =
          std::stod(requireValue(argc, argv, index));
    } else if (argument == "--gravity-lock-braking-max-s") {
      options.gravity_lock_braking_max_s =
          std::stod(requireValue(argc, argv, index));
    } else if (argument == "--gravity-lock-filter-tau-s") {
      options.gravity_lock_filter_tau_s =
          std::stod(requireValue(argc, argv, index));
    } else if (argument == "--gravity-lock-startup-s") {
      options.gravity_lock_startup_s =
          std::stod(requireValue(argc, argv, index));
    } else if (argument == "--gravity-lock-max-follow-s") {
      options.gravity_lock_max_follow_s =
          std::stod(requireValue(argc, argv, index));
    } else if (argument == "--gravity-lock-minimum-hold-s") {
      options.gravity_lock_minimum_hold_s =
          std::stod(requireValue(argc, argv, index));
    } else if (argument == "--gravity-lock-pd-execution") {
      const auto value = requireValue(argc, argv, index);
      if (value == "host_side") {
        options.gravity_lock_pd_execution =
            wit::control::JointPdExecution::host_side;
      } else if (value == "drive_side") {
        options.gravity_lock_pd_execution =
            wit::control::JointPdExecution::drive_side;
      } else {
        throw std::invalid_argument(
            "gravity-lock-pd-execution must be 'host_side' or "
            "'drive_side'");
      }
    } else if (argument ==
               "--gravity-lock-external-torque-thresholds") {
      options.gravity_lock_external_torque_thresholds_nm = parseDoubleList(
          requireValue(argc, argv, index), 6,
          "gravity-lock-external-torque-thresholds");
    } else if (argument == "--gravity-lock-external-bias-limits") {
      options.gravity_lock_external_bias_limits_nm = parseDoubleList(
          requireValue(argc, argv, index), 6,
          "gravity-lock-external-bias-limits");
    } else if (argument == "--gravity-lock-external-release-ratio") {
      options.gravity_lock_external_release_ratio =
          std::stod(requireValue(argc, argv, index));
    } else if (argument == "--gravity-lock-external-on-s") {
      options.gravity_lock_external_on_s =
          std::stod(requireValue(argc, argv, index));
    } else if (argument == "--gravity-lock-external-off-s") {
      options.gravity_lock_external_off_s =
          std::stod(requireValue(argc, argv, index));
    } else if (argument ==
               "--gravity-lock-external-residual-filter-tau-s") {
      options.gravity_lock_external_residual_filter_tau_s =
          std::stod(requireValue(argc, argv, index));
    } else if (argument ==
               "--gravity-lock-external-acceleration-filter-tau-s") {
      options.gravity_lock_external_acceleration_filter_tau_s =
          std::stod(requireValue(argc, argv, index));
    } else if (argument ==
               "--gravity-lock-external-bias-adaptation-tau-s") {
      options.gravity_lock_external_bias_adaptation_tau_s =
          std::stod(requireValue(argc, argv, index));
    } else if (argument == "--read-only-rpc") {
      options.read_only_rpc = true;
    } else if (argument == "--console-verbose") {
      options.console_verbose = true;
    } else if (argument == "--console-two-point-target") {
      options.console_two_point_target = parseDoubleList(
          requireValue(argc, argv, index), 6, "console-two-point-target");
    } else if (argument == "--exit-policy") {
      const auto value = requireValue(argc, argv, index);
      if (value == "disable") {
        options.exit_policy = ExitPolicy::disable;
      } else if (value == "home") {
        options.exit_policy = ExitPolicy::return_home;
      } else {
        throw std::invalid_argument("exit-policy must be 'disable' or 'home'");
      }
    } else if (argument == "--confirm-supported") {
      options.confirm_supported = true;
    } else if (argument == "--control-mode") {
      const auto value = requireValue(argc, argv, index);
      if (value == "posvel") {
        options.kinematics_control_mode =
            KinematicsControlMode::position_velocity;
      } else if (value == "mit") {
        options.kinematics_control_mode = KinematicsControlMode::mit;
      } else {
        throw std::invalid_argument(
            "control-mode must be 'posvel' or 'mit'");
      }
    } else if (argument == "--dx") {
      options.dx_m = std::stod(requireValue(argc, argv, index));
      options.relative_xyz_explicit = true;
    } else if (argument == "--dy") {
      options.dy_m = std::stod(requireValue(argc, argv, index));
      options.relative_xyz_explicit = true;
    } else if (argument == "--dz") {
      options.dz_m = std::stod(requireValue(argc, argv, index));
      options.relative_xyz_explicit = true;
    } else if (argument == "--move-duration-s") {
      options.move_duration_s =
          std::stod(requireValue(argc, argv, index));
    } else if (argument == "--movel-linear-speed") {
      options.movel_linear_speed_m_s =
          std::stod(requireValue(argc, argv, index));
    } else if (argument == "--movel-angular-speed") {
      options.movel_angular_speed_rad_s =
          std::stod(requireValue(argc, argv, index));
    } else if (argument == "--settle-s") {
      options.settle_s = std::stod(requireValue(argc, argv, index));
    } else if (argument == "--console-settle-timeout-s") {
      options.console_settle_timeout_s =
          std::stod(requireValue(argc, argv, index));
    } else if (argument == "--safe-home-on-exit") {
      options.safe_home_on_console_exit = true;
    } else if (argument == "--no-safe-home-on-exit") {
      options.safe_home_on_console_exit = false;
    } else if (argument == "--safe-home-velocity-limit") {
      options.safe_home_velocity_limit_rad_s =
          std::stod(requireValue(argc, argv, index));
    } else if (argument == "--velocity-limit") {
      options.velocity_limit_rad_s =
          std::stod(requireValue(argc, argv, index));
    } else if (argument == "--joint-velocity-limits") {
      options.joint_velocity_limits_rad_s = parseDoubleList(
          requireValue(argc, argv, index), 6, "joint-velocity-limits");
    } else if (argument == "--max-joint-step") {
      options.max_joint_step_rad =
          std::stod(requireValue(argc, argv, index));
    } else if (argument == "--mit-kp") {
      options.mit_kp = std::stod(requireValue(argc, argv, index));
      options.mit_kp_list.reset();
      options.mit_kp_scalar_explicit = true;
    } else if (argument == "--mit-kd") {
      options.mit_kd = std::stod(requireValue(argc, argv, index));
      options.mit_kd_list.reset();
      options.mit_kd_scalar_explicit = true;
    } else if (argument == "--mit-kp-list") {
      options.mit_kp_list = parseDoubleList(
          requireValue(argc, argv, index), 6, "mit-kp-list");
    } else if (argument == "--mit-kd-list") {
      options.mit_kd_list = parseDoubleList(
          requireValue(argc, argv, index), 6, "mit-kd-list");
    } else if (argument == "--mit-tau-scales") {
      options.mit_tau_scales = parseDoubleList(
          requireValue(argc, argv, index), 6, "mit-tau-scales");
    } else if (argument == "--mit-tau-scales-start") {
      options.mit_tau_scales_start = parseDoubleList(
          requireValue(argc, argv, index), 6, "mit-tau-scales-start");
    } else if (argument == "--mit-torque-biases") {
      options.mit_torque_biases_nm = parseDoubleList(
          requireValue(argc, argv, index), 6, "mit-torque-biases");
    } else if (argument == "--mit-negative-direction-biases") {
      options.mit_negative_direction_biases_nm = parseDoubleList(
          requireValue(argc, argv, index), 6,
          "mit-negative-direction-biases");
    } else if (argument == "--mit-positive-direction-biases") {
      options.mit_positive_direction_biases_nm = parseDoubleList(
          requireValue(argc, argv, index), 6,
          "mit-positive-direction-biases");
    } else if (argument == "--mit-direction-velocity-deadband") {
      options.mit_direction_velocity_deadband_rad_s =
          std::stod(requireValue(argc, argv, index));
    } else if (argument == "--mit-direction-bias-ramp") {
      options.mit_direction_bias_ramp_nm_per_s =
          std::stod(requireValue(argc, argv, index));
    } else if (argument == "--mit-endpoint-trim") {
      options.mit_endpoint_trim = true;
    } else if (argument == "--mit-endpoint-trim-gain") {
      options.mit_endpoint_trim_gain =
          std::stod(requireValue(argc, argv, index));
    } else if (argument == "--mit-endpoint-trim-limit") {
      options.mit_endpoint_trim_limit_rad =
          std::stod(requireValue(argc, argv, index));
    } else if (argument == "--mit-endpoint-fine-trim-rate") {
      options.mit_endpoint_fine_trim_rate =
          std::stod(requireValue(argc, argv, index));
    } else if (argument == "--mit-endpoint-fine-trim-delay-s") {
      options.mit_endpoint_fine_trim_delay_s =
          std::stod(requireValue(argc, argv, index));
    } else if (argument == "--mit-start-trim") {
      options.mit_start_trim = parseDoubleList(
          requireValue(argc, argv, index), 6, "mit-start-trim");
    } else if (argument == "--mit-target-trim") {
      options.mit_target_trim = parseDoubleList(
          requireValue(argc, argv, index), 6, "mit-target-trim");
    } else if (argument == "--posvel-endpoint-trim") {
      options.posvel_endpoint_trim = true;
    } else if (argument == "--posvel-endpoint-trim-gain") {
      options.posvel_endpoint_trim_gain =
          std::stod(requireValue(argc, argv, index));
    } else if (argument == "--posvel-endpoint-trim-limit") {
      options.posvel_endpoint_trim_limit_rad =
          std::stod(requireValue(argc, argv, index));
    } else if (argument == "--posvel-endpoint-trim-deadband") {
      options.posvel_endpoint_trim_deadband_rad =
          std::stod(requireValue(argc, argv, index));
    } else if (argument == "--posvel-trim-motors") {
      options.posvel_trim_motor_ids =
          parseMotorList(requireValue(argc, argv, index));
    } else if (argument == "--posvel-start-trim") {
      options.posvel_start_trim = parseDoubleList(
          requireValue(argc, argv, index), 6, "posvel-start-trim");
    } else if (argument == "--posvel-target-trim") {
      options.posvel_target_trim = parseDoubleList(
          requireValue(argc, argv, index), 6, "posvel-target-trim");
    } else if (argument == "--posvel-cartesian-trim") {
      options.posvel_cartesian_trim = true;
    } else if (argument == "--posvel-cartesian-trim-rate-hz") {
      options.posvel_cartesian_trim_rate_hz =
          std::stod(requireValue(argc, argv, index));
    } else if (argument == "--posvel-cartesian-trim-gain") {
      options.posvel_cartesian_trim_gain =
          std::stod(requireValue(argc, argv, index));
    } else if (argument == "--posvel-cartesian-trim-step") {
      options.posvel_cartesian_trim_step_rad =
          std::stod(requireValue(argc, argv, index));
    } else if (argument == "--posvel-cartesian-trim-limit") {
      options.posvel_cartesian_trim_limit_rad =
          std::stod(requireValue(argc, argv, index));
    } else if (argument == "--posvel-cartesian-trim-deadband") {
      options.posvel_cartesian_trim_deadband_rad =
          std::stod(requireValue(argc, argv, index));
    } else if (argument == "--posvel-cartesian-trim-deadbands") {
      options.posvel_cartesian_trim_deadbands_rad = parseDoubleList(
          requireValue(argc, argv, index), 6,
          "posvel-cartesian-trim-deadbands");
    } else if (argument == "--posvel-cartesian-trim-delay-s") {
      options.posvel_cartesian_trim_delay_s =
          std::stod(requireValue(argc, argv, index));
    } else if (argument == "--posvel-cartesian-trim-velocity-gate") {
      options.posvel_cartesian_trim_velocity_gate_rad_s =
          std::stod(requireValue(argc, argv, index));
    } else if (argument ==
                   "--posvel-cartesian-trim-settle-velocity-limit") {
      options.posvel_cartesian_trim_settle_velocity_limit_rad_s =
          std::stod(requireValue(argc, argv, index));
    } else if (argument == "--posvel-cartesian-trim-start-fraction") {
      options.posvel_cartesian_trim_start_fraction =
          std::stod(requireValue(argc, argv, index));
    } else if (argument == "--posvel-cartesian-trim-motors") {
      options.posvel_cartesian_trim_motor_ids =
          parseMotorList(requireValue(argc, argv, index));
    } else if (argument == "--posvel-jerk-limited-trajectory") {
      options.posvel_jerk_limited_trajectory = true;
    } else if (argument == "--posvel-minimum-duration-s") {
      options.posvel_trajectory_minimum_duration_s =
          std::stod(requireValue(argc, argv, index));
    } else if (argument == "--posvel-trajectory-velocity-limits") {
      options.posvel_max_velocity_rad_s = parseDoubleList(
          requireValue(argc, argv, index), 6,
          "posvel-trajectory-velocity-limits");
    } else if (argument == "--posvel-max-accelerations") {
      options.posvel_max_acceleration_rad_s2 = parseDoubleList(
          requireValue(argc, argv, index), 6, "posvel-max-accelerations");
    } else if (argument == "--posvel-max-jerks") {
      options.posvel_max_jerk_rad_s3 = parseDoubleList(
          requireValue(argc, argv, index), 6, "posvel-max-jerks");
    } else if (argument == "--repeat-cycles") {
      options.repeat_cycles =
          std::stoi(requireValue(argc, argv, index));
    } else if (argument == "--zero-cycle-start") {
      options.zero_cycle_start = true;
    } else if (argument == "--cycle-start-joints") {
      options.cycle_start_joints = parseDoubleList(
          requireValue(argc, argv, index), 6, "cycle-start-joints");
    } else if (argument == "--cycle-waypoint-joints") {
      options.cycle_waypoint_joints = parseDoubleList(
          requireValue(argc, argv, index), 6, "cycle-waypoint-joints");
    } else if (argument == "--confirm-kinematics-test") {
      options.confirm_kinematics_test = true;
    } else if (argument == "--confirm-kinematics-console") {
      options.confirm_kinematics_console = true;
    } else if (argument == "--joints") {
      options.fk_joints = parseDoubleList(
          requireValue(argc, argv, index), 6, "joints");
    } else if (argument == "--joint-target") {
      options.joint_target = parseDoubleList(
          requireValue(argc, argv, index), 6, "joint-target");
    } else if (argument == "--joint-delta") {
      options.joint_delta = parseDoubleList(
          requireValue(argc, argv, index), 6, "joint-delta");
    } else if (argument == "--target-xyz") {
      options.target_xyz = parseTriple(
          requireValue(argc, argv, index), "target-xyz");
    } else if (argument == "--target-rpy") {
      options.target_rpy = parseTriple(
          requireValue(argc, argv, index), "target-rpy");
    } else if (argument == "--help" || argument == "-h") {
      usage(std::cout);
      std::exit(0);
    } else {
      throw std::invalid_argument("unknown option: " + argument);
    }
  }
  // 实机频率扫描阶段允许最高1000 Hz；具体目标由deployment配置决定。
  // 是否稳定仍以反馈时效、deadline统计和CSV为准。
  const double maximum_rate_hz = 1000.0;
  if (options.rate_hz < 1.0 || options.rate_hz > maximum_rate_hz) {
    throw std::invalid_argument("rate-hz must be in [1, 1000]");
  }
  if (options.instance_id.empty())
  {
    throw std::invalid_argument("instance-id must not be empty");
  }
  if (options.use_simulator &&
      options.simulator_name != "mujoco" &&
      options.simulator_name != "gazebo" &&
      options.simulator_name != "isaac")
  {
    throw std::invalid_argument(
        "simulator must be mujoco, gazebo or isaac");
  }
  if (options.use_simulator &&
      options.simulator_host != "127.0.0.1" &&
      options.simulator_host != "localhost")
  {
    throw std::invalid_argument("simulator motor bridge must use localhost");
  }
  if (options.use_simulator &&
      (options.simulator_port < 1 || options.simulator_port > 65535))
  {
    throw std::invalid_argument("simulator port must be in range 1..65535");
  }
  if (options.use_simulator && options.use_shadow_simulator) {
    throw std::invalid_argument(
        "--simulator and --shadow-simulator are mutually exclusive");
  }
  if (options.use_shadow_simulator &&
      options.shadow_simulator_name != "mujoco" &&
      options.shadow_simulator_name != "gazebo" &&
      options.shadow_simulator_name != "isaac") {
    throw std::invalid_argument(
        "shadow simulator must be mujoco, gazebo or isaac");
  }
  if (options.use_shadow_simulator &&
      options.shadow_simulator_host != "127.0.0.1" &&
      options.shadow_simulator_host != "localhost") {
    throw std::invalid_argument(
        "shadow simulator motor bridge must use localhost");
  }
  if (options.use_shadow_simulator &&
      (options.shadow_simulator_port < 1 ||
       options.shadow_simulator_port > 65535)) {
    throw std::invalid_argument(
        "shadow simulator port must be in range 1..65535");
  }
  if (options.use_shadow_simulator && options.shadow_simulator_log.empty()) {
    throw std::invalid_argument("shadow simulator log path must not be empty");
  }
  if (options.backend != "dm" && options.backend != "high_torque")
  {
    throw std::invalid_argument("backend must be 'dm' or 'high_torque'");
  }
  const bool dm_selection = options.backend == "dm" &&
      options.transport_type == "dm_usb2can_serial";
  const bool high_torque_selection = options.backend == "high_torque" &&
      options.transport_type == "high_torque_sdk_serial";
  if (!dm_selection && !high_torque_selection)
  {
    throw std::invalid_argument(
        "backend/transport must be dm/dm_usb2can_serial or "
        "high_torque/high_torque_sdk_serial");
  }
  const auto compiled_deployment = wit::runtime::witDeploymentProfile();
  const auto compiled_backend =
      compiled_deployment.transport_type == "high_torque_sdk_serial"
          ? std::string("high_torque")
          : std::string("dm");
  if (options.backend != compiled_backend ||
      options.transport_type != compiled_deployment.transport_type)
  {
    throw std::invalid_argument(
        "backend/transport cannot override the compiled robot profile; "
        "select the matching WIT_*_PROFILE files in a separate CMake "
        "build directory");
  }
  if (high_torque_selection && !options.use_simulator && options.vendor_config.empty())
  {
    throw std::invalid_argument(
        "high_torque backend requires --vendor-config");
  }
  if (options.zero_preview && options.mode != Mode::motor_zero) {
    throw std::invalid_argument("--zero-preview requires --set-motor-zero");
  }
  if (options.mode == Mode::motor_zero && !high_torque_selection) {
    throw std::invalid_argument("set-motor-zero requires a Wit_Rebot_HT build");
  }
  if (options.mode == Mode::motor_zero && options.use_simulator) {
    throw std::invalid_argument("set-motor-zero is unavailable in simulation");
  }
  if (options.duration_s < 0.0 || options.duration_s > 3600.0) {
    throw std::invalid_argument("duration-s must be in [0, 3600]");
  }
  if (options.payload.has_value() &&
      (options.payload->frame.empty() ||
       !std::isfinite(options.payload->mass_kg) ||
       options.payload->mass_kg < 0.0))
  {
    throw std::invalid_argument(
        "payload requires a frame and a non-negative finite mass");
  }
  if (options.probe_timeout_ms < 50 || options.probe_timeout_ms > 5000) {
    throw std::invalid_argument("probe-timeout-ms must be in [50, 5000]");
  }
  if (!std::isfinite(options.safe_home_velocity_limit_rad_s) ||
      options.safe_home_velocity_limit_rad_s < wit::runtime::kMinimumSafeHomeVelocityLimitRadS ||
      options.safe_home_velocity_limit_rad_s > wit::runtime::kMaximumSafeHomeVelocityLimitRadS)
  {
    throw std::invalid_argument(
        "safe-home-velocity-limit must be in [0.05, 1.0] rad/s");
  }
  if (options.fk_joints.has_value() && options.mode != Mode::fk_preview) {
    throw std::invalid_argument("--joints is only valid with --fk-preview");
  }
  const bool has_motion_target =
      options.joint_target.has_value() || options.joint_delta.has_value() ||
      options.target_xyz.has_value() || options.target_rpy.has_value() ||
      options.relative_xyz_explicit;
  if (has_motion_target && options.mode != Mode::kinematics_test) {
    throw std::invalid_argument(
        "motion target options require --kinematics-test");
  }
  if (options.mode == Mode::fk_preview && !options.fk_joints.has_value()) {
    throw std::invalid_argument("fk-preview requires --joints J1,...,J6");
  }
  if (options.mode == Mode::kinematics_test ||
      options.mode == Mode::kinematics_console) {
    const auto target_modes =
        static_cast<int>(options.joint_target.has_value()) +
        static_cast<int>(options.joint_delta.has_value()) +
        static_cast<int>(options.target_xyz.has_value() ||
                         options.target_rpy.has_value()) +
        static_cast<int>(options.relative_xyz_explicit);
    if (target_modes > 1) {
      throw std::invalid_argument(
          "relative XYZ, absolute pose, joint-target and joint-delta are "
          "mutually exclusive");
    }
    const bool relative_target =
        target_modes == 0 || options.relative_xyz_explicit;
    if (options.mode == Mode::kinematics_test && relative_target) {
      const auto delta_norm = std::sqrt(
          options.dx_m * options.dx_m + options.dy_m * options.dy_m +
          options.dz_m * options.dz_m);
      if (!std::isfinite(delta_norm) || delta_norm <= 0.0 ||
          delta_norm > 0.020) {
        throw std::invalid_argument(
            "kinematics XYZ offset norm must be in (0, 0.020] metres");
      }
    }
    if (!std::isfinite(options.move_duration_s) ||
        options.move_duration_s < 1.0 || options.move_duration_s > 30.0 ||
        !std::isfinite(options.settle_s) || options.settle_s < 0.2 ||
        options.settle_s > 10.0) {
      throw std::invalid_argument(
          "move-duration-s must be in [1, 30] and settle-s in [0.2, 10]");
    }
    if (!std::isfinite(options.movel_linear_speed_m_s) ||
        options.movel_linear_speed_m_s <= 0.0 ||
        options.movel_linear_speed_m_s > 0.5 ||
        !std::isfinite(options.movel_angular_speed_rad_s) ||
        options.movel_angular_speed_rad_s <= 0.0 ||
        options.movel_angular_speed_rad_s > 3.0)
    {
      throw std::invalid_argument(
          "MoveL linear/angular speed must be in (0, 0.5] m/s and "
          "(0, 3] rad/s");
    }
    if (!std::isfinite(options.console_settle_timeout_s) ||
        options.console_settle_timeout_s < options.settle_s ||
        options.console_settle_timeout_s > 30.0) {
      throw std::invalid_argument(
          "console-settle-timeout-s must be >= settle-s and <= 30");
    }
    if (!std::isfinite(options.velocity_limit_rad_s) ||
        options.velocity_limit_rad_s <= 0.0 ||
        options.velocity_limit_rad_s > 0.20 ||
        !std::isfinite(options.max_joint_step_rad) ||
        options.max_joint_step_rad <= 0.0 ||
        options.max_joint_step_rad > 1.0) {
      throw std::invalid_argument(
          "velocity-limit and max-joint-step exceed commissioning bounds");
    }
    if (options.joint_velocity_limits_rad_s.has_value()) {
      for (const auto limit : *options.joint_velocity_limits_rad_s) {
        if (!std::isfinite(limit) || limit <= 0.0 || limit > 5.0) {
          throw std::invalid_argument(
              "joint-velocity-limits values must be in (0, 5] rad/s");
        }
      }
    }
    if (!std::isfinite(options.mit_kp) || options.mit_kp < 0.0 ||
        options.mit_kp > 20.0 || !std::isfinite(options.mit_kd) ||
        options.mit_kd < 0.0 || options.mit_kd > 5.0) {
      throw std::invalid_argument(
          "MIT commissioning gains require Kp in [0,20], Kd in [0,5]");
    }
    if (options.repeat_cycles < 1 || options.repeat_cycles > 10) {
      throw std::invalid_argument("repeat-cycles must be in [1,10]");
    }
    if (options.mit_kp_list.has_value()) {
      for (const auto value : *options.mit_kp_list) {
        if (!std::isfinite(value) || value < 0.0 || value > 500.0) {
          throw std::invalid_argument(
              "mit-kp-list values must be in [0,500]");
        }
      }
    }
    if (options.mit_kd_list.has_value()) {
      for (const auto value : *options.mit_kd_list) {
        if (!std::isfinite(value) || value < 0.0 || value > 5.0) {
          throw std::invalid_argument(
              "mit-kd-list values must be in [0,5]");
        }
      }
    }
    if (options.mit_tau_scales.has_value()) {
      for (const auto value : *options.mit_tau_scales) {
        if (!std::isfinite(value) || value < -2.0 || value > 2.0) {
          throw std::invalid_argument(
              "mit-tau-scales values must be in [-2,2]");
        }
      }
    }
    if (options.mit_tau_scales_start.has_value()) {
      for (const auto value : *options.mit_tau_scales_start) {
        if (!std::isfinite(value) || value < -2.0 || value > 2.0) {
          throw std::invalid_argument(
              "mit-tau-scales-start values must be in [-2,2]");
        }
      }
    }
    if (options.mit_torque_biases_nm.has_value()) {
      for (const auto value : *options.mit_torque_biases_nm) {
        if (!std::isfinite(value) || value < -1.0 || value > 1.0) {
          throw std::invalid_argument(
              "mit-torque-biases values must be in [-1,1] N*m");
        }
      }
    }
    for (const auto* biases : {
             options.mit_negative_direction_biases_nm
                 ? &*options.mit_negative_direction_biases_nm
                 : nullptr,
             options.mit_positive_direction_biases_nm
                 ? &*options.mit_positive_direction_biases_nm
                 : nullptr}) {
      if (biases == nullptr) continue;
      for (const auto value : *biases) {
        if (!std::isfinite(value) || value < -1.0 || value > 1.0) {
          throw std::invalid_argument(
              "MIT directional biases must be in [-1,1] N*m");
        }
      }
    }
    if (!std::isfinite(options.mit_direction_velocity_deadband_rad_s) ||
        options.mit_direction_velocity_deadband_rad_s < 0.0 ||
        options.mit_direction_velocity_deadband_rad_s > 0.10 ||
        !std::isfinite(options.mit_direction_bias_ramp_nm_per_s) ||
        options.mit_direction_bias_ramp_nm_per_s <= 0.0 ||
        options.mit_direction_bias_ramp_nm_per_s > 10.0) {
      throw std::invalid_argument(
          "MIT direction deadband must be in [0,0.1] rad/s and bias ramp "
          "in (0,10] N*m/s");
    }
  }
  if ((options.zero_cycle_start || options.repeat_cycles != 1) &&
      options.mode != Mode::kinematics_test) {
    throw std::invalid_argument(
        "repeat options require --kinematics-test");
  }
  if ((options.cycle_start_joints.has_value() ||
       options.cycle_waypoint_joints.has_value()) &&
      options.mode != Mode::kinematics_test)
  {
    throw std::invalid_argument(
        "explicit cycle joints require --kinematics-test");
  }
  if (options.zero_cycle_start && options.cycle_start_joints.has_value())
  {
    throw std::invalid_argument(
        "--zero-cycle-start and --cycle-start-joints are mutually exclusive");
  }
  if (options.cycle_waypoint_joints.has_value() &&
      !options.cycle_start_joints.has_value())
  {
    throw std::invalid_argument(
        "--cycle-waypoint-joints requires --cycle-start-joints");
  }
  if ((options.mit_kp_list.has_value() ||
       options.mit_kd_list.has_value() ||
       options.mit_tau_scales.has_value() ||
       options.mit_torque_biases_nm.has_value() ||
       options.mit_negative_direction_biases_nm.has_value() ||
       options.mit_positive_direction_biases_nm.has_value()) &&
      options.mode != Mode::kinematics_test &&
      options.mode != Mode::kinematics_console) {
    throw std::invalid_argument(
        "per-axis MIT options require kinematics-test or kinematics-console");
  }
  if (options.mit_tau_scales_start.has_value() &&
      options.mode != Mode::kinematics_test) {
    throw std::invalid_argument(
        "repeat and per-axis MIT options require --kinematics-test");
  }
  if (options.mit_endpoint_trim && options.mode != Mode::kinematics_test) {
    throw std::invalid_argument(
        "mit-endpoint-trim requires --kinematics-test");
  }
  if ((options.mit_start_trim.has_value() ||
       options.mit_target_trim.has_value()) &&
      (!options.mit_endpoint_trim ||
       (!options.cycle_start_joints.has_value() && !options.zero_cycle_start)))
  {
    throw std::invalid_argument(
        "MIT initial endpoint trims require endpoint trim and cycle start");
  }
  if (options.posvel_endpoint_trim &&
      (options.mode != Mode::kinematics_test ||
       options.kinematics_control_mode != KinematicsControlMode::position_velocity))
  {
    throw std::invalid_argument(
        "posvel-endpoint-trim requires a POS_VEL kinematics test");
  }
  if (options.posvel_cartesian_trim &&
      (options.mode != Mode::kinematics_console ||
       options.kinematics_control_mode !=
           KinematicsControlMode::position_velocity))
  {
    throw std::invalid_argument(
        "posvel-cartesian-trim requires a POS_VEL kinematics console");
  }
  if (options.posvel_jerk_limited_trajectory &&
      (options.mode != Mode::kinematics_console ||
       options.kinematics_control_mode !=
           KinematicsControlMode::position_velocity))
  {
    throw std::invalid_argument(
        "posvel-jerk-limited-trajectory requires a POS_VEL kinematics console");
  }
  if (!std::isfinite(options.posvel_trajectory_minimum_duration_s) ||
      options.posvel_trajectory_minimum_duration_s < 0.2 ||
      options.posvel_trajectory_minimum_duration_s > 10.0)
  {
    throw std::invalid_argument(
        "posvel-minimum-duration-s must be in [0.2, 10]");
  }
  if (options.posvel_jerk_limited_trajectory &&
      (!options.posvel_max_velocity_rad_s.has_value() ||
       !options.posvel_max_acceleration_rad_s2.has_value() ||
       !options.posvel_max_jerk_rad_s3.has_value()))
  {
    throw std::invalid_argument(
        "jerk-limited POS_VEL requires six velocity, acceleration and jerk limits");
  }
  if (options.posvel_max_velocity_rad_s.has_value())
  {
    for (std::size_t index = 0;
         index < options.posvel_max_velocity_rad_s->size(); ++index)
    {
      const auto value = options.posvel_max_velocity_rad_s->at(index);
      const auto motor_limit = options.joint_velocity_limits_rad_s.has_value()
          ? options.joint_velocity_limits_rad_s->at(index)
          : options.velocity_limit_rad_s;
      if (!std::isfinite(value) || value <= 0.0 || value > 5.0 ||
          value > motor_limit)
      {
        throw std::invalid_argument(
            "POS_VEL trajectory velocity must be positive and no greater "
            "than the corresponding motor velocity limit");
      }
    }
  }
  if (options.posvel_max_acceleration_rad_s2.has_value())
  {
    for (const auto value : *options.posvel_max_acceleration_rad_s2)
    {
      if (!std::isfinite(value) || value <= 0.0 || value > 10.0)
      {
        throw std::invalid_argument(
            "posvel-max-accelerations values must be in (0, 10]");
      }
    }
  }
  if (options.posvel_max_jerk_rad_s3.has_value())
  {
    for (const auto value : *options.posvel_max_jerk_rad_s3)
    {
      if (!std::isfinite(value) || value <= 0.0 || value > 100.0)
      {
        throw std::invalid_argument(
            "posvel-max-jerks values must be in (0, 100]");
      }
    }
  }
  if (!std::isfinite(options.posvel_cartesian_trim_rate_hz) ||
      options.posvel_cartesian_trim_rate_hz < 1.0 ||
      options.posvel_cartesian_trim_rate_hz > options.rate_hz ||
      !std::isfinite(options.posvel_cartesian_trim_gain) ||
      options.posvel_cartesian_trim_gain <= 0.0 ||
      options.posvel_cartesian_trim_gain > 1.0 ||
      !std::isfinite(options.posvel_cartesian_trim_step_rad) ||
      options.posvel_cartesian_trim_step_rad <= 0.0 ||
      !std::isfinite(options.posvel_cartesian_trim_limit_rad) ||
      options.posvel_cartesian_trim_limit_rad <= 0.0 ||
      options.posvel_cartesian_trim_limit_rad > 0.10 ||
      options.posvel_cartesian_trim_step_rad >
          options.posvel_cartesian_trim_limit_rad ||
      !std::isfinite(options.posvel_cartesian_trim_deadband_rad) ||
      options.posvel_cartesian_trim_deadband_rad < 0.0 ||
      options.posvel_cartesian_trim_deadband_rad > 0.002 ||
      !std::isfinite(options.posvel_cartesian_trim_delay_s) ||
      options.posvel_cartesian_trim_delay_s < 0.0 ||
      options.posvel_cartesian_trim_delay_s >=
          options.console_settle_timeout_s ||
      !std::isfinite(options.posvel_cartesian_trim_velocity_gate_rad_s) ||
      options.posvel_cartesian_trim_velocity_gate_rad_s < 0.0 ||
      options.posvel_cartesian_trim_velocity_gate_rad_s > 1.0 ||
      !std::isfinite(
          options.posvel_cartesian_trim_settle_velocity_limit_rad_s) ||
      options.posvel_cartesian_trim_settle_velocity_limit_rad_s < 0.01 ||
      options.posvel_cartesian_trim_settle_velocity_limit_rad_s > 1.0 ||
      !std::isfinite(options.posvel_cartesian_trim_start_fraction) ||
      options.posvel_cartesian_trim_start_fraction < 0.0 ||
      options.posvel_cartesian_trim_start_fraction > 1.0)
  {
    throw std::invalid_argument(
        "POS_VEL continuous tracking compensation requires rate in [1, "
        "control-rate] Hz, gain in (0,1], "
        "step <= limit <= 0.10 rad, deadband <= 0.002 rad, delay "
        "in [0, settle timeout), velocity gate in [0,1] rad/s, and start "
        "fraction in [0,1]");
  }
  if (options.posvel_cartesian_trim_motor_ids.empty() ||
      std::any_of(
          options.posvel_cartesian_trim_motor_ids.begin(),
          options.posvel_cartesian_trim_motor_ids.end(),
          [](std::uint8_t motor_id) { return motor_id < 1 || motor_id > 6; }))
  {
    throw std::invalid_argument(
        "POS_VEL Cartesian trim motors must be a non-empty subset of J1-J6");
  }
  if (options.posvel_cartesian_trim_deadbands_rad.has_value())
  {
    for (const auto deadband :
         *options.posvel_cartesian_trim_deadbands_rad)
    {
      if (!std::isfinite(deadband) || deadband < 0.0 || deadband > 0.002)
      {
        throw std::invalid_argument(
            "POS_VEL per-axis deadbands must be in [0,0.002] rad");
      }
    }
  }
  if ((options.posvel_start_trim.has_value() ||
       options.posvel_target_trim.has_value()) &&
      (!options.posvel_endpoint_trim ||
       (!options.cycle_start_joints.has_value() && !options.zero_cycle_start)))
  {
    throw std::invalid_argument(
        "POS_VEL initial endpoint trims require endpoint trim and cycle start");
  }
  if (!std::isfinite(options.posvel_endpoint_trim_gain) ||
      options.posvel_endpoint_trim_gain <= 0.0 ||
      options.posvel_endpoint_trim_gain > 1.0 ||
      !std::isfinite(options.posvel_endpoint_trim_limit_rad) ||
      options.posvel_endpoint_trim_limit_rad <= 0.0 ||
      options.posvel_endpoint_trim_limit_rad > 0.10 ||
      !std::isfinite(options.posvel_endpoint_trim_deadband_rad) ||
      options.posvel_endpoint_trim_deadband_rad < 0.0 ||
      options.posvel_endpoint_trim_deadband_rad > 0.01)
  {
    throw std::invalid_argument(
        "POS_VEL endpoint trim gain must be in (0,1], limit in (0,0.10] "
        "rad, and deadband in [0,0.01] rad");
  }
  if (!std::isfinite(options.mit_endpoint_trim_gain) ||
      options.mit_endpoint_trim_gain <= 0.0 ||
      options.mit_endpoint_trim_gain > 1.0 ||
      !std::isfinite(options.mit_endpoint_trim_limit_rad) ||
      options.mit_endpoint_trim_limit_rad <= 0.0 ||
      options.mit_endpoint_trim_limit_rad > 0.10)
  {
    throw std::invalid_argument(
        "MIT endpoint trim gain must be in (0,1] and limit in (0,0.10] rad");
  }
  if (options.mit_endpoint_trim &&
      (!std::isfinite(options.mit_endpoint_fine_trim_rate) ||
       options.mit_endpoint_fine_trim_rate < 0.0 ||
       options.mit_endpoint_fine_trim_rate > 2.0 ||
       !std::isfinite(options.mit_endpoint_fine_trim_delay_s) ||
       options.mit_endpoint_fine_trim_delay_s < 0.0 ||
       options.mit_endpoint_fine_trim_delay_s >= options.settle_s))
  {
    throw std::invalid_argument(
        "MIT endpoint fine trim rate must be in [0,2] and delay inside settle time");
  }
  for (const auto* initial_trim : {
           options.mit_start_trim ? &*options.mit_start_trim : nullptr,
           options.mit_target_trim ? &*options.mit_target_trim : nullptr})
  {
    if (initial_trim == nullptr) continue;
    for (const auto value : *initial_trim)
    {
      if (std::abs(value) > options.mit_endpoint_trim_limit_rad)
      {
        throw std::invalid_argument(
            "MIT initial endpoint trim exceeds configured trim limit");
      }
    }
  }
  for (const auto* initial_trim : {
           options.posvel_start_trim ? &*options.posvel_start_trim : nullptr,
           options.posvel_target_trim ? &*options.posvel_target_trim : nullptr})
  {
    if (initial_trim == nullptr) continue;
    for (const auto value : *initial_trim)
    {
      if (std::abs(value) > options.posvel_endpoint_trim_limit_rad)
      {
        throw std::invalid_argument(
            "POS_VEL initial endpoint trim exceeds configured trim limit");
      }
    }
  }
  const auto lock_parameter_count =
      static_cast<int>(options.gravity_lock_kp.has_value()) +
      static_cast<int>(options.gravity_lock_kd.has_value()) +
      static_cast<int>(options.gravity_lock_ki.has_value()) +
      static_cast<int>(options.gravity_lock_integral_limits_nm.has_value());
  if (lock_parameter_count != 0 && lock_parameter_count != 4) {
    throw std::invalid_argument(
        "gravity lock Kp, Kd, Ki and integral limits must be supplied together");
  }
  if (options.gravity_lock_kp.has_value()) {
    for (const auto* gains : {
             &*options.gravity_lock_kp, &*options.gravity_lock_kd,
             &*options.gravity_lock_ki,
             &*options.gravity_lock_integral_limits_nm}) {
      if (std::any_of(
              gains->begin(), gains->end(),
              [](double value) {
                return !std::isfinite(value) || value < 0.0;
              })) {
        throw std::invalid_argument(
            "gravity lock gains and limits must be finite and non-negative");
      }
    }
  }
  if (options.gravity_lock_braking_kd.has_value() &&
      std::any_of(
          options.gravity_lock_braking_kd->begin(),
          options.gravity_lock_braking_kd->end(),
          [](double value) {
            return !std::isfinite(value) || value < 0.0;
          })) {
    throw std::invalid_argument(
        "gravity lock braking Kd must be finite and non-negative");
  }
  if (options.gravity_lock_bias_preload_scales.has_value() &&
      std::any_of(
          options.gravity_lock_bias_preload_scales->begin(),
          options.gravity_lock_bias_preload_scales->end(),
          [](double value) {
            return !std::isfinite(value) || value < 0.0 || value > 2.0;
          })) {
    throw std::invalid_argument(
        "gravity lock bias preload scales must be within [0, 2]");
  }
  if (options.gravity_lock_external_torque_thresholds_nm.has_value() !=
      options.gravity_lock_external_bias_limits_nm.has_value()) {
    throw std::invalid_argument(
        "gravity lock external thresholds and bias limits must be supplied "
        "together");
  }
  if (options.gravity_lock_external_torque_thresholds_nm.has_value()) {
    for (const auto value :
         *options.gravity_lock_external_torque_thresholds_nm) {
      if (!std::isfinite(value) || value <= 0.0) {
        throw std::invalid_argument(
            "gravity lock external torque thresholds must be positive");
      }
    }
    for (const auto value : *options.gravity_lock_external_bias_limits_nm) {
      if (!std::isfinite(value) || value < 0.0) {
        throw std::invalid_argument(
            "gravity lock external bias limits must be non-negative");
      }
    }
  }
  if (options.gravity_lock_joint_relock_speed_limits_rad_s.has_value()) {
    for (const auto value :
         *options.gravity_lock_joint_relock_speed_limits_rad_s) {
      if (!std::isfinite(value) || value <= 0.0) {
        throw std::invalid_argument(
            "gravity lock joint relock speeds must be positive");
      }
    }
  }
  if (!std::isfinite(options.gravity_lock_linear_release_m_s) ||
      !std::isfinite(options.gravity_lock_angular_release_rad_s) ||
      !std::isfinite(options.gravity_lock_linear_relock_m_s) ||
      !std::isfinite(options.gravity_lock_angular_relock_rad_s) ||
      !std::isfinite(options.gravity_lock_settle_s) ||
      !std::isfinite(options.gravity_lock_braking_settle_s) ||
      !std::isfinite(options.gravity_lock_braking_max_s) ||
      !std::isfinite(options.gravity_lock_filter_tau_s) ||
      !std::isfinite(options.gravity_lock_startup_s) ||
      !std::isfinite(options.gravity_lock_max_follow_s) ||
      !std::isfinite(options.gravity_lock_minimum_hold_s) ||
      !std::isfinite(options.gravity_lock_external_release_ratio) ||
      !std::isfinite(options.gravity_lock_external_on_s) ||
      !std::isfinite(options.gravity_lock_external_off_s) ||
      !std::isfinite(
          options.gravity_lock_external_residual_filter_tau_s) ||
      !std::isfinite(
          options.gravity_lock_external_acceleration_filter_tau_s) ||
      !std::isfinite(
          options.gravity_lock_external_bias_adaptation_tau_s) ||
      options.gravity_lock_linear_release_m_s <=
          options.gravity_lock_linear_relock_m_s ||
      options.gravity_lock_angular_release_rad_s <=
          options.gravity_lock_angular_relock_rad_s ||
      options.gravity_lock_linear_relock_m_s < 0.0 ||
      options.gravity_lock_angular_relock_rad_s < 0.0 ||
      options.gravity_lock_settle_s < 0.0 ||
      options.gravity_lock_braking_settle_s < 0.0 ||
      options.gravity_lock_braking_max_s <= 0.0 ||
      options.gravity_lock_filter_tau_s <= 0.0 ||
      options.gravity_lock_startup_s < 0.0 ||
      options.gravity_lock_max_follow_s <= 0.0 ||
      options.gravity_lock_minimum_hold_s < 0.0 ||
      options.gravity_lock_external_release_ratio < 0.0 ||
      options.gravity_lock_external_release_ratio >= 1.0 ||
      options.gravity_lock_external_on_s < 0.0 ||
      options.gravity_lock_external_off_s < 0.0 ||
      options.gravity_lock_external_residual_filter_tau_s <= 0.0 ||
      options.gravity_lock_external_acceleration_filter_tau_s <= 0.0 ||
      options.gravity_lock_external_bias_adaptation_tau_s <= 0.0) {
    throw std::invalid_argument(
        "gravity lock requires release > relock and valid positive timing");
  }
  if (options.mode == Mode::kinematics_console && has_motion_target) {
    throw std::invalid_argument(
        "kinematics-console receives targets from stdin, not command options");
  }
  if (options.console_two_point_target &&
      (options.mode != Mode::kinematics_console ||
       options.kinematics_control_mode !=
           KinematicsControlMode::position_velocity)) {
    throw std::invalid_argument(
        "console-two-point-target requires the POS_VEL kinematics console");
  }
  return options;
}

wit::runtime::RuntimeConfig hardwareRuntimeConfig(
    double rate_hz, bool use_simulator = false) {
  const auto deployment = wit::runtime::witDeploymentProfile();
  auto feedback_timeout_ms = static_cast<int>(std::max(
      static_cast<double>(deployment.feedback_timeout_ms),
      std::ceil(3000.0 / rate_hz)));
  // A windowed MuJoCo process handles bridge requests on its simulation/render
  // thread.  One GUI frame can occasionally exceed the 30 ms physical-CAN
  // deadline without the 200 Hz witd control loop itself being late.  Keep the
  // real-hardware limit untouched and allow bounded render jitter in simulation.
  if (use_simulator) feedback_timeout_ms = std::max(feedback_timeout_ms, 100);
  wit::runtime::RuntimeConfig config;
  config.hardware_enabled = true;
  config.watchdog_timeout = std::chrono::milliseconds(150);
  config.control_rate_hz = rate_hz;
  config.feedback_timeout =
      std::chrono::milliseconds(feedback_timeout_ms);
  config.feedback_startup_grace = std::chrono::milliseconds(500);
  config.max_receive_frames_per_cycle = 64;
  return config;
}

std::unique_ptr<wit::core::IMotorBackend> openHardware(
    const Options& options) {
  const auto simulator_mappings = [] {
    std::vector<wit::core::MujocoMotorMapping> mappings;
    const auto& profiles = wit::runtime::witAllJointProfiles();
    mappings.reserve(profiles.size());
    for (std::size_t index = 0; index < profiles.size(); ++index)
    {
      const auto& profile = profiles[index];
      mappings.push_back(wit::core::MujocoMotorMapping{
          profile.motor_id,
          profile.direction,
          profile.zero_offset_rad});
    }
    return mappings;
  };
  const auto product_id = options.backend == "high_torque"
      ? std::string("wit_rebot_ht_v1")
      : std::string("dm_rebot_v1");
  if (options.use_simulator)
  {
    return wit::core::makeSimulatorMotorBackend(
        options.simulator_name,
        options.simulator_host,
        static_cast<std::uint16_t>(options.simulator_port),
        product_id, simulator_mappings());
  }
  std::unique_ptr<wit::core::IMotorBackend> primary;
  if (options.backend == "high_torque")
  {
    primary = wit::core::makeHighTorqueMotorBackend(options.vendor_config);
  }
  else
  {
    auto transport = std::make_unique<wit::core::DmUsb2CanSerialTransport>(
        options.device, options.baud);
    primary = wit::core::makeMotorBackend(
        options.backend, std::move(transport));
  }
  if (options.use_shadow_simulator)
  {
    auto shadow = wit::core::makeSimulatorMotorBackend(
        options.shadow_simulator_name,
        options.shadow_simulator_host,
        static_cast<std::uint16_t>(options.shadow_simulator_port),
        product_id, simulator_mappings());
    return wit::core::makeShadowMotorBackend(
        std::move(primary), std::move(shadow), options.shadow_simulator_log);
  }
  return primary;
}

void configureProfiles(wit::runtime::RuntimeCore& runtime, bool include_j7);

#ifdef WIT_WITH_PINOCCHIO
std::unique_ptr<wit::pinocchio::PinocchioGravityModel> makeGravityModel(
    const Options& options);
void startPersistentGravity(
    wit::runtime::RuntimeCore& runtime,
    const Options& options,
    const std::string& mode,
    const std::vector<std::uint8_t>& selected_motor_ids);

// Stateful streamed POS_VEL filter shared by every external adapter.  It uses
// the generated Panthera profile and the same WIT_control building blocks as
// the commissioning console, so ROS2 does not carry a second set of gains.
class StreamedPosVelController final {
 public:
  explicit StreamedPosVelController(const Options& options)
      : profile_(wit::runtime::witPosVelCompensationProfile()),
        gravity_model_(makeGravityModel(options)),
        gravity_feedforward_(
            {profile_.gravity_compliance_rad_per_nm,
             profile_.gravity_maximum_offset_rad}),
        tracking_(trackingConfig(profile_)),
        started_(Clock::now()),
        next_tracking_update_(started_) {
    const auto joints = wit::runtime::witArmJointProfiles();
    for (const auto& joint : joints) {
      lower_limits_.push_back(joint.safety_limits.position_min);
      upper_limits_.push_back(joint.safety_limits.position_max);
    }
    tracking_.reset(6);
  }

  std::vector<double> update(
      const std::vector<double>& nominal,
      const std::vector<double>& velocity_limits,
      const std::vector<double>& actual,
      const std::vector<double>& actual_velocity) {
    if (nominal.size() != 6 || velocity_limits.size() != 6 ||
        actual.size() != 6 || actual_velocity.size() != 6) {
      throw std::invalid_argument("streamed POS_VEL axis layout is invalid");
    }
    const auto now = Clock::now();
    const auto dt = last_update_.has_value()
        ? std::chrono::duration<double>(now - *last_update_).count()
        : 0.0;

    std::vector<double> model_position(
        gravity_model_->degreesOfFreedom(), 0.0);
    std::copy(nominal.begin(), nominal.end(), model_position.begin());
    const auto full_gravity = gravity_model_->gravity(model_position);
    std::vector<double> arm_gravity(full_gravity.begin(), full_gravity.begin() + 6);
    auto gravity_offset = gravity_feedforward_.compute(arm_gravity);
    const auto startup_ramp = std::clamp(
        std::chrono::duration<double>(now - started_).count(), 0.0, 1.0);
    for (std::size_t index = 0; index < gravity_offset.size(); ++index) {
      const auto start = profile_.fade_start_abs_position_rad[index];
      const auto full = profile_.fade_full_abs_position_rad[index];
      double blend = 1.0;
      if (full > start) {
        const auto u = std::clamp(
            (std::abs(nominal[index]) - start) / (full - start), 0.0, 1.0);
        const auto u2 = u * u;
        const auto u3 = u2 * u;
        blend = 10.0 * u3 - 15.0 * u3 * u + 6.0 * u3 * u2;
      }
      gravity_offset[index] *= blend * startup_ramp;
    }

    std::vector<double> base_command(6, 0.0);
    for (std::size_t index = 0; index < 6; ++index) {
      base_command[index] = nominal[index] + gravity_offset[index];
    }

    double maximum_target_speed = 0.0;
    bool handoff = false;
    std::array<double, 6> target_velocity{};
    if (last_nominal_.size() == 6 && dt > 0.0) {
      for (std::size_t index = 0; index < 6; ++index) {
        const auto delta = nominal[index] - last_nominal_[index];
        target_velocity[index] = delta / dt;
        maximum_target_speed = std::max(
            maximum_target_speed, std::abs(target_velocity[index]));
        // JointTrajectoryController initializes a new goal from encoder
        // feedback. Under load that can differ from the previous wire hold.
        // Preserve the composite wire command across that discontinuity.
        const auto expected_step = std::max(
            0.005, 2.0 * velocity_limits[index] * dt);
        handoff = handoff || std::abs(delta) > expected_step;
      }
    }
    // 采用规划速度而非编码器速度，避免将反馈的格点和跳变放大到命令里。
    if (handoff || dt > 0.05) {
      filtered_target_velocity_.fill(0.0);
    } else if (dt > 0.0) {
      const double weight = dt / (profile_.streamed_velocity_filter_time_constant_s + dt);
      for (std::size_t index = 0; index < 6; ++index) {
        const double limit = velocity_limits[index];
        const double target = std::clamp(target_velocity[index], -limit, limit);
        auto& filtered = filtered_target_velocity_[index];
        filtered += weight * (target - filtered);
        const double lead = filtered >= 0.0
            ? profile_.streamed_positive_lead_s[index]
            : profile_.streamed_negative_lead_s[index];
        const double max_offset = profile_.streamed_velocity_maximum_offset_rad[index];
        base_command[index] += std::clamp(lead * filtered, -max_offset, max_offset);
      }
    }
    if (handoff && last_command_.size() == 6) {
      std::vector<double> carry(6, 0.0);
      for (std::size_t index = 0; index < 6; ++index) {
        carry[index] = last_command_[index] - base_command[index];
      }
      tracking_.reset(6);
      tracking_.applySelectedDelta(
          nominal, carry, lower_limits_, upper_limits_);
    }

    const auto maximum_feedback_speed = *std::max_element(
        actual_velocity.begin(), actual_velocity.end(),
        [](double left, double right) {
          return std::abs(left) < std::abs(right);
        });
    if (profile_.continuous_tracking_enabled &&
        maximum_target_speed <=
            profile_.continuous_tracking_velocity_gate_rad_s &&
        std::abs(maximum_feedback_speed) <=
            profile_.continuous_tracking_velocity_gate_rad_s &&
        now >= next_tracking_update_) {
      tracking_.updateJointTracking(
          nominal, actual, lower_limits_, upper_limits_);
      const auto period = std::chrono::duration<double>(
          1.0 / profile_.continuous_tracking_rate_hz);
      const auto ticks = std::chrono::duration_cast<Clock::duration>(period);
      // Keep the update phase across normal RPC jitter. After a longer gap,
      // rebase the schedule so skipped steps cannot accumulate.
      next_tracking_update_ += ticks;
      if (next_tracking_update_ + ticks <= now) {
        next_tracking_update_ = now + ticks;
      }
    }

    // A hard stop can leave a persistent encoder residual even with a correct
    // position command. Keep only trim that can affect the composed command.
    tracking_.limitTrimToCommandBounds(base_command, lower_limits_, upper_limits_);
    auto command = base_command;
    const auto& trim = tracking_.trim();
    for (std::size_t index = 0; index < command.size(); ++index) {
      command[index] = std::clamp(
          command[index] + trim[index],
          lower_limits_[index], upper_limits_[index]);
    }
    last_nominal_ = nominal;
    last_command_ = command;
    last_update_ = now;
    return command;
  }

 private:
  using Clock = std::chrono::steady_clock;

  static wit::control::CartesianEndpointTrimConfig trackingConfig(
      const wit::runtime::PosVelCompensationProfile& profile) {
    std::vector<bool> enabled(6, false);
    for (const auto motor_id : profile.continuous_tracking_motor_ids) {
      enabled.at(static_cast<std::size_t>(motor_id - 1)) = true;
    }
    return {profile.continuous_tracking_gain,
            profile.continuous_tracking_streamed_maximum_step_rad,
            profile.continuous_tracking_maximum_total_rad,
            0.0,
            enabled,
            profile.continuous_tracking_deadbands_rad};
  }

  const wit::runtime::PosVelCompensationProfile& profile_;
  std::unique_ptr<wit::pinocchio::PinocchioGravityModel> gravity_model_;
  wit::control::PosVelGravityFeedforward gravity_feedforward_;
  wit::control::CartesianEndpointTrim tracking_;
  std::vector<double> lower_limits_;
  std::vector<double> upper_limits_;
  std::array<double, 6> filtered_target_velocity_{};
  std::vector<double> last_nominal_;
  std::vector<double> last_command_;
  Clock::time_point started_;
  Clock::time_point next_tracking_update_;
  std::optional<Clock::time_point> last_update_;
};

// Model feed-forward for external MIT streams. Desired velocity remains part
// of the drive-side PD command; gravity is calculated here so every adapter
// uses the active URDF, payload and generated controller profile.
class StreamedMitController final {
 public:
  explicit StreamedMitController(const Options& options)
      : gravity_model_(makeGravityModel(options)),
        profile_(wit::runtime::witMitTrajectoryProfile()) {
    if (profile_.tau_scale.size() != 6) {
      throw std::logic_error("MIT gravity scale profile must contain six axes");
    }
  }

  std::vector<double> feedforward(
      const std::vector<double>& target_position,
      const std::vector<double>& target_velocity) {
    if (target_position.size() != 6 || target_velocity.size() != 6) {
      throw std::invalid_argument("streamed MIT axis layout is invalid");
    }
    std::vector<double> model_position(
        gravity_model_->degreesOfFreedom(), 0.0);
    std::copy(target_position.begin(), target_position.end(),
              model_position.begin());
    auto torque = gravity_model_->gravity(model_position);
    if (torque.size() < 6) {
      throw std::logic_error("MIT gravity model returned fewer than six axes");
    }
    const auto joints = wit::runtime::witArmJointProfiles();
    torque.resize(6);
    for (std::size_t index = 0; index < torque.size(); ++index) {
      const auto limit = joints[index].wire_limits.torque_max;
      torque[index] = std::clamp(
          torque[index] * profile_.tau_scale[index], -limit, limit);
    }
    return torque;
  }

 private:
  std::unique_ptr<wit::pinocchio::PinocchioGravityModel> gravity_model_;
  const wit::runtime::MitTrajectoryProfile& profile_;
};
#endif

bool sameFilesystemPath(
    const std::string& first, const std::string& second) {
  std::error_code first_error;
  std::error_code second_error;
  const auto first_path = std::filesystem::weakly_canonical(
      std::filesystem::path(first), first_error);
  const auto second_path = std::filesystem::weakly_canonical(
      std::filesystem::path(second), second_error);
  if (!first_error && !second_error) return first_path == second_path;
  return std::filesystem::absolute(first).lexically_normal() ==
      std::filesystem::absolute(second).lexically_normal();
}

#ifdef _WIN32
class WindowsHardwareSessionLock final {
 public:
  WindowsHardwareSessionLock() {
    handle_ = ::CreateMutexW(nullptr, FALSE, L"Local\\WitRebotHtHardwareOwner");
    if (handle_ == nullptr) {
      throw std::runtime_error("cannot create Windows hardware-owner mutex");
    }
  }

  ~WindowsHardwareSessionLock() {
    if (locked_) ::ReleaseMutex(handle_);
    if (handle_ != nullptr) ::CloseHandle(handle_);
  }
  WindowsHardwareSessionLock(const WindowsHardwareSessionLock&) = delete;
  WindowsHardwareSessionLock& operator=(const WindowsHardwareSessionLock&) = delete;

  bool tryLock() {
    const auto result = ::WaitForSingleObject(handle_, 0);
    if (result == WAIT_OBJECT_0 || result == WAIT_ABANDONED) {
      locked_ = true;
      return true;
    }
    if (result == WAIT_TIMEOUT) return false;
    throw std::runtime_error("cannot acquire Windows hardware-owner mutex");
  }

 private:
  HANDLE handle_{nullptr};
  bool locked_{false};
};
#else
class HardwareSessionLock final {
 public:
  explicit HardwareSessionLock(const char* kind) {
    const auto path = std::filesystem::path("/tmp") /
        ("witd-" + std::to_string(::getuid()) + "-" + kind + ".lock");
    fd_ = ::open(path.c_str(), O_CREAT | O_RDWR | O_CLOEXEC | O_NOFOLLOW, 0600);
    if (fd_ < 0) throw std::runtime_error("cannot open witd session lock");
  }

  ~HardwareSessionLock() { ::close(fd_); }
  HardwareSessionLock(const HardwareSessionLock&) = delete;
  HardwareSessionLock& operator=(const HardwareSessionLock&) = delete;

  bool tryLock(int operation) {
    if (::flock(fd_, operation | LOCK_NB) == 0) return true;
    if (errno == EWOULDBLOCK || errno == EINTR) return false;
    throw std::runtime_error("cannot acquire witd session lock");
  }

  void unlock() noexcept { (void)::flock(fd_, LOCK_UN); }

 private:
  int fd_{-1};
};

// The HT SDK scans the entire ACM prefix on startup and initializes the
// board. Check visible owners before the SDK opens any of these ports.
void checkHighTorqueSerialAvailability(const std::string& device_prefix) {
  const auto is_board_port = [&device_prefix](const std::string& name) {
    return name == device_prefix ||
        (name.rfind(device_prefix, 0) == 0 &&
         std::all_of(name.begin() + device_prefix.size(), name.end(),
                     [](unsigned char ch) { return std::isdigit(ch); }));
  };
  const auto flags = std::filesystem::directory_options::skip_permission_denied;
  bool found_port = false;
  for (const auto& node : std::filesystem::directory_iterator("/dev", flags)) {
    if (is_board_port(node.path().string())) {
      found_port = true;
      break;
    }
  }
  if (!found_port) throw std::runtime_error("未找到 HT 通信板");
  for (const auto& process : std::filesystem::directory_iterator("/proc", flags)) {
    const auto pid = process.path().filename().string();
    if (pid.empty() || !std::isdigit(static_cast<unsigned char>(pid.front()))) {
      continue;
    }
    std::error_code error;
    auto fd = std::filesystem::directory_iterator(
        process.path() / "fd", flags, error);
    const auto end = std::filesystem::directory_iterator{};
    for (; !error && fd != end; fd.increment(error)) {
      std::error_code read_error;
      const auto target = std::filesystem::read_symlink(fd->path(), read_error);
      if (!read_error && is_board_port(target.string())) {
        throw std::runtime_error(
            "HT 串口 " + target.string() + " 正被其他程序占用（PID " +
            pid + "）。请先结束占用串口的控制会话");
      }
    }
  }
}
#endif

int runRpcServer(const Options& options,
                 const std::function<bool()>& should_yield = {}) {
  if (options.rpc_port < 1 || options.rpc_port > 65535) {
    throw std::invalid_argument("rpc-port must be in range 1..65535");
  }
  const auto deployment = wit::runtime::witDeploymentProfile();
  const bool observer = options.mode == Mode::monitor_disabled;
  const auto* token = observer ? nullptr : std::getenv("WITD_WEB_OWNER_TOKEN");
  wit::runtime::RpcLifecycle lifecycle{
      observer, token ? token : "", &interrupted};
  if (!lifecycle.owner_token.empty() &&
      (lifecycle.owner_token.size() != 64 ||
       !std::all_of(lifecycle.owner_token.begin(), lifecycle.owner_token.end(),
                    [](unsigned char ch) { return std::isxdigit(ch); }))) {
    throw std::invalid_argument("WITD_WEB_OWNER_TOKEN must be 64 hex digits");
  }
  auto config = hardwareRuntimeConfig(
      deployment.control_rate_hz, options.use_simulator);
  if (options.backend == "high_torque") {
    config.idle_feedback_interval = std::chrono::milliseconds(100);
  }
  wit::runtime::RuntimeCore runtime(
      config, openHardware(options));
  configureProfiles(runtime, true);
  runtime.start();
#ifdef WIT_WITH_PINOCCHIO
  std::optional<StreamedPosVelController> posvel_controller;
  std::optional<StreamedMitController> mit_controller;
  if (!observer) {
    posvel_controller.emplace(options);
    mit_controller.emplace(options);
  }
  wit::runtime::WitdService::DemoHooks demo_hooks;
  if (!observer) {
    demo_hooks.start_gravity = [&runtime, &options](
        const std::string& mode,
        const std::vector<std::uint8_t>& selected_motor_ids) {
      startPersistentGravity(runtime, options, mode, selected_motor_ids);
    };
    demo_hooks.stop_gravity = [&runtime] { runtime.stopGravityControl(); };
  }
  wit::runtime::WitdService service(
      runtime, options.instance_id,
      [&posvel_controller](
          const std::vector<double>& nominal,
          const std::vector<double>& velocity_limits,
          const std::vector<double>& actual,
          const std::vector<double>& actual_velocity) {
        return posvel_controller->update(
            nominal, velocity_limits, actual, actual_velocity);
      }, std::move(demo_hooks),
      [&mit_controller](
          const std::vector<double>& target_position,
          const std::vector<double>& target_velocity) {
        return mit_controller->feedforward(target_position, target_velocity);
      }, std::move(lifecycle));
#else
  wit::runtime::WitdService service(
      runtime, options.instance_id, {}, {}, {}, std::move(lifecycle));
#endif
  wit::runtime::LocalRpcServer server(
      options.rpc_host, static_cast<std::uint16_t>(options.rpc_port));
  std::cout << "witd[" << options.instance_id << "] backend="
            << (options.use_simulator ? options.simulator_name : options.backend)
            << " transport="
            << (options.use_simulator ? "wit_simulator_motor_bridge" : options.transport_type)
            << " owns "
            << (options.use_simulator
                    ? options.simulator_host + ':' + std::to_string(options.simulator_port)
                    : options.device)
            << " at "
            << deployment.control_rate_hz << " Hz; RPC listening on "
            << options.rpc_host << ':' << options.rpc_port << "\n";
  // Let the RPC workers finish disconnect handling before hardware teardown.
  // An explicit EXIT home must be requested by the owner before terminating
  // the service. A signal is not a request for autonomous motion.
  std::signal(SIGINT, onSignal);
  std::signal(SIGTERM, onSignal);
  server.serve(
      [&service](std::uint64_t client_id, const std::string& request) {
        return service.handle(client_id, request);
      },
      [&service](std::uint64_t client_id) {
        service.clientDisconnected(client_id);
      }, interrupted, should_yield);
  runtime.shutdown();
  return 0;
}

void configureProfiles(wit::runtime::RuntimeCore& runtime, bool include_j7) {
  const auto& profiles = wit::runtime::witAllJointProfiles();
  const auto& posvel = wit::runtime::witPosVelCompensationProfile();
  const auto count = include_j7 ? profiles.size() : profiles.size() - 1;
  for (std::size_t index = 0; index < count; ++index) {
    runtime.configureJoint(profiles[index].motor_id,
                           profiles[index].feedback_id,
                           profiles[index].wire_limits,
                           profiles[index].safety_limits,
                           {profiles[index].direction,
                            profiles[index].zero_offset_rad});
    if (index < posvel.position_bias_rad.size()) {
      runtime.configurePositionVelocityCompensation(
          profiles[index].motor_id,
          {posvel.position_bias_rad[index],
           posvel.fade_start_abs_position_rad[index],
           posvel.fade_full_abs_position_rad[index]});
    }
  }
}

void printFeedback(
    const std::map<std::uint8_t, wit::runtime::RuntimeFeedback>& feedback) {
  std::cout << std::fixed << std::setprecision(4);
  for (const auto& [motor_id, sample] : feedback) {
    std::cout << "J" << static_cast<int>(motor_id)
              << " status=" << static_cast<int>(sample.motion.status_code)
              << " q=" << sample.motion.position
              << " rad v=" << sample.motion.velocity
              << " rad/s tau=" << sample.motion.torque
              << " Nm mos=" << sample.motion.mos_temperature_c
              << " C motor=" << sample.motion.motor_temperature_c << " C\n";
  }
}

int runOffline(const Options& options) {
  const auto deployment = wit::runtime::witDeploymentProfile();
  // Self-test may override the scheduler frequency without opening the
  // serial device or enabling any motor. Status mode always reports the
  // configured production rate.
  const double offline_rate_hz =
      options.mode == Mode::self_test && options.rate_hz_explicit
          ? options.rate_hz
          : deployment.control_rate_hz;
  wit::runtime::RuntimeCore runtime(
      {false, std::chrono::milliseconds(150), offline_rate_hz});
  runtime.start();
  if (options.mode == Mode::self_test) {
    std::this_thread::sleep_for(std::chrono::seconds(1));
  }
  const auto metrics = runtime.loopMetrics();
  std::cout << std::fixed << std::setprecision(3);
  std::cout << "{\"service\":\"witd\",\"state\":\""
            << wit::runtime::toString(runtime.state())
            << "\",\"hardware_enabled\":false,"
               "\"mode\":\"offline_self_test\","
            << "\"target_rate_hz\":" << metrics.target_rate_hz << ','
            << "\"measured_rate_hz\":" << metrics.measured_rate_hz << ','
            << "\"cycles\":" << metrics.cycles << ','
            << "\"deadline_misses\":" << metrics.deadline_misses << ','
            << "\"max_period_us\":" << metrics.max_period_us << ','
            << "\"max_start_lateness_us\":"
            << metrics.max_start_lateness_us << ','
            << "\"max_execution_us\":" << metrics.max_execution_us
            << "}\n";
  runtime.shutdown();
  return 0;
}

int runDisabledProbe(const Options& options) {
  wit::runtime::RuntimeCore runtime(
      hardwareRuntimeConfig(options.rate_hz, options.use_simulator),
      openHardware(options));
  configureProfiles(runtime, true);
  runtime.start();
  const std::vector<std::uint8_t> motor_ids{1, 2, 3, 4, 5, 6, 7};
  const auto feedback = runtime.probeDisabledFeedback(
      motor_ids, std::chrono::milliseconds(options.probe_timeout_ms));
  std::cout << "WIT disabled-state probe passed; no motor was enabled.\n";
  printFeedback(feedback);
  runtime.shutdown();
  return 0;
}

int runMotorZero(const Options& options)
{
  const auto& all_profiles = wit::runtime::witAllJointProfiles();
  std::vector<const wit::runtime::WitJointProfile*> selected_profiles;
  if (options.zero_all_motors) {
    for (const auto& profile : all_profiles) {
      if (profile.motor_id >= 1 && profile.motor_id <= 7) {
        selected_profiles.push_back(&profile);
      }
    }
    std::sort(selected_profiles.begin(), selected_profiles.end(),
        [](const auto* first, const auto* second) {
          return first->motor_id < second->motor_id;
        });
    if (selected_profiles.size() != 7) {
      throw std::logic_error(
          "当前配置没有完整的 J1～J7，不能执行七轴批量设零");
    }
    for (std::size_t index = 0; index < selected_profiles.size(); ++index) {
      if (selected_profiles[index]->motor_id != index + 1) {
        throw std::logic_error(
            "当前配置的 J1～J7 编号不连续，不能执行七轴批量设零");
      }
    }
  } else {
    const auto joint = std::find_if(all_profiles.begin(), all_profiles.end(),
        [&options](const auto& profile) {
          return profile.motor_id == options.zero_motor_id;
        });
    if (joint == all_profiles.end()) {
      throw std::invalid_argument(
          "J" + std::to_string(options.zero_motor_id) +
          " 不在当前机械臂配置中");
    }
    selected_profiles.push_back(&*joint);
  }

  if (!options.zero_preview && !options.zero_all_motors &&
      selected_profiles.front()->zero_offset_rad != 0.0) {
    throw std::logic_error(
        "J" + std::to_string(selected_profiles.front()->motor_id) +
        " 使用软件零偏 " +
        std::to_string(selected_profiles.front()->zero_offset_rad) +
        " rad，须先核对零位标定");
  }

  std::vector<std::uint8_t> motor_ids;
  for (const auto& profile : all_profiles) {
    motor_ids.push_back(profile.motor_id);
  }
  // 写入永久零点前检查整机失能和所有轴静止。批量模式还在用户确认后
  // 复查每个电机，防止扶持机械臂时任一轴发生漂移。
  constexpr double kStationarySpeedRadS = 0.05;
  constexpr double kMaximumDriftRad = 0.01;
  constexpr double kZeroToleranceRad = 0.005;
  const auto timeout = std::chrono::milliseconds(options.probe_timeout_ms);
  wit::runtime::RuntimeCore runtime(
      hardwareRuntimeConfig(options.rate_hz, options.use_simulator),
      openHardware(options));
  // Establishing a drive zero must not depend on the existing software
  // calibration already mapping every joint into its model limits.  A stale
  // offset on an unselected joint would otherwise prevent us from verifying
  // that the whole arm is disabled.  For this maintenance-only session,
  // preserve the normal speed and temperature limits but interpret feedback
  // directly in the motor's full wire position range.
  for (const auto& profile : wit::runtime::witAllJointProfiles()) {
    auto probe_safety = profile.safety_limits;
    probe_safety.position_min = -profile.wire_limits.position_max;
    probe_safety.position_max = profile.wire_limits.position_max;
    probe_safety.position_tolerance_rad = 0.0;
    runtime.configureJoint(profile.motor_id,
                           profile.feedback_id,
                           profile.wire_limits,
                           probe_safety,
                           {1, 0.0});
  }
  runtime.start();
  const auto stationary_samples = [&runtime, timeout](
      const std::vector<std::uint8_t>& ids) {
    const auto samples = runtime.probeDisabledFeedback(ids, timeout);
    for (const auto motor_id : ids) {
      const auto& sample = samples.at(motor_id);
      const auto label = "J" + std::to_string(motor_id);
      if (!std::isfinite(sample.motor_position_rad) ||
          !std::isfinite(sample.safety_speed_rad_s)) {
        throw std::runtime_error(label + " 反馈角度或速度无效");
      }
      if (sample.safety_speed_rad_s > kStationarySpeedRadS) {
        throw std::runtime_error(label + " 仍在运动，请固定机械臂再试");
      }
    }
    return samples;
  };

  const auto before = stationary_samples(motor_ids);
  std::cout << std::fixed << std::setprecision(6);
  bool has_software_offset = false;
  for (const auto* joint : selected_profiles) {
    const auto& sample = before.at(joint->motor_id);
    std::cout << "J" << static_cast<int>(joint->motor_id) << " 电机角 "
              << sample.motor_position_rad << " rad，关节角 "
              << sample.motion.position << " rad，软件零偏 "
              << joint->zero_offset_rad << " rad\n";
    has_software_offset = has_software_offset || joint->zero_offset_rad != 0.0;
  }
  if (options.zero_all_motors && has_software_offset) {
    std::cout
        << "警告：批量操作只写入电机硬件零位，不会修改 YAML 软件零偏；"
           "完成后须重新核对软件标定。\n";
  }
  if (options.zero_preview) {
    runtime.shutdown();
    return 0;
  }

  const auto confirmation =
      "ZERO J" + std::to_string(selected_profiles.front()->motor_id);
  if (options.zero_all_motors) {
    std::cout
        << "将通过高擎官方整机接口把 J1～J7 当前姿态写为硬件零位并保存。"
           "按 Enter 确认，输入 q 取消 > "
        << std::flush;
  } else {
    std::cout << "请保持机械臂固定在参考姿态。确认设零请输入 "
              << confirmation << "，直接回车取消 > " << std::flush;
  }
  std::string answer;
  const bool confirmed_by_user = std::getline(std::cin, answer) &&
      (options.zero_all_motors ? answer.empty() : answer == confirmation);
  if (!confirmed_by_user) {
    std::cout << "已取消设零。\n";
    runtime.shutdown();
    return 0;
  }
  const auto confirmed = stationary_samples(motor_ids);
  for (const auto motor_id : motor_ids) {
    if (std::abs(confirmed.at(motor_id).motor_position_rad -
                 before.at(motor_id).motor_position_rad) >
        kMaximumDriftRad) {
      throw std::runtime_error(
          "J" + std::to_string(motor_id) +
          " 在确认期间发生位移，请重新对齐参考姿态");
    }
  }

  if (options.zero_all_motors) {
    std::cout << "正在通过高擎官方整机接口设置 J1～J7 零位并保存参数……\n"
              << std::flush;
    try {
      runtime.setAllMotorZeros(motor_ids);
      const auto after = stationary_samples(motor_ids);
      std::vector<std::uint8_t> failed;
      for (const auto motor_id : motor_ids) {
        const auto position = after.at(motor_id).motor_position_rad;
        std::cout << "J" << static_cast<int>(motor_id)
                  << " 回读角度 " << position << " rad\n";
        if (std::abs(position) > kZeroToleranceRad) {
          failed.push_back(motor_id);
        }
      }
      if (!failed.empty()) {
        std::ostringstream message;
        message << "以下电机回读超出 " << kZeroToleranceRad << " rad：";
        for (std::size_t index = 0; index < failed.size(); ++index) {
          if (index != 0) message << "、";
          message << "J" << static_cast<int>(failed[index]);
        }
        throw std::runtime_error(message.str());
      }
      std::cout << "J1～J7 批量设零完成，七轴回读均在 "
                << kZeroToleranceRad << " rad 以内。\n";
    } catch (const std::exception& error) {
      std::cerr
          << "七轴设零结果未能全部确认。请保持机械臂失能，不要运动，"
             "先使用 --joint all --preview 重新回读。"
          << error.what() << '\n';
      runtime.shutdown();
      return 1;
    }
    runtime.shutdown();
    return 0;
  }

  for (const auto* joint : selected_profiles) {
    const auto motor_id = joint->motor_id;
    const auto label = "J" + std::to_string(motor_id);
    std::cout << "正在设置 " << label << " 的电机零位……\n" << std::flush;
    try {
      runtime.setMotorZero(motor_id);
      const auto after =
          stationary_samples({motor_id}).at(motor_id).motor_position_rad;
      if (std::abs(after) > kZeroToleranceRad) {
        throw std::runtime_error(
            "回读角度为 " + std::to_string(after) + " rad");
      }
      std::cout << label << " 设零完成，回读角度 " << after << " rad\n";
    } catch (const std::exception& error) {
      std::cerr << label << " 设零结果未能确认，请保持失能并回读角度。"
                << error.what() << '\n';
      runtime.shutdown();
      return 1;
    }
  }
  runtime.shutdown();
  return 0;
}

std::vector<std::uint8_t> filteredEnableOrder(
    const std::vector<std::uint8_t>& selected) {
  std::vector<std::uint8_t> result;
  for (const auto motor_id : wit::runtime::witArmEnableOrder()) {
    if (std::find(selected.begin(), selected.end(), motor_id) !=
        selected.end()) {
      result.push_back(motor_id);
    }
  }
  // Auxiliary devices such as Panthera J7 are not part of the six-axis arm
  // enable order. Append them only when the caller explicitly selected them.
  for (const auto motor_id : selected) {
    if (std::find(result.begin(), result.end(), motor_id) == result.end()) {
      result.push_back(motor_id);
    }
  }
  return result;
}

std::vector<std::uint8_t> gravityAuxiliaryMotorIds(const Options& options) {
  std::vector<std::uint8_t> result;
  if (options.backend != "high_torque") {
    return result;
  }
  const auto arm_ids = wit::runtime::witArmMotorIds();
  for (const auto& profile : wit::runtime::witAllJointProfiles()) {
    if (std::find(arm_ids.begin(), arm_ids.end(), profile.motor_id) ==
        arm_ids.end()) {
      result.push_back(profile.motor_id);
    }
  }
  return result;
}

std::filesystem::path openGravityLog(
    const Options& options, std::ofstream& output) {
  std::filesystem::create_directories(options.log_dir);
  const auto stamp = std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::system_clock::now().time_since_epoch()).count();
  const auto path = std::filesystem::path(options.log_dir) /
                    ("witd_gravity_" + std::to_string(stamp) + ".csv");
  output.open(path);
  if (!output) {
    throw std::runtime_error("cannot create gravity-test CSV log");
  }
  output << "elapsed_s,state";
  // J7 is not gravity controlled, but its feedback shares the same HT packet.
  // Recording it makes a vendor transport fault diagnosable from one CSV.
  for (int motor = 1; motor <= 7; ++motor) {
    output << ",j" << motor << "_status,j" << motor << "_q_rad,j"
           << motor << "_v_rad_s,j" << motor << "_tau_nm,j" << motor
           << "_mos_c,j" << motor << "_motor_c,j" << motor
           << "_derived_v_rad_s,j" << motor << "_safety_v_rad_s,j"
           << motor << "_feedback_age_ms,j" << motor << "_runtime_dt_ms,j"
           << motor << "_sdk_dt_ms,j" << motor
           << "_reported_overspeed_count,j" << motor
           << "_derived_overspeed_count";
  }
  output << ",gravity_lock_phase,end_linear_speed_m_s,"
            "end_angular_speed_rad_s,external_contact_active,"
            "external_contact_score";
  for (int motor = 1; motor <= 6; ++motor) {
    output << ",j" << motor << "_lock_target_rad,j" << motor
           << "_lock_integral_nm,j" << motor
           << "_external_residual_nm,j" << motor
           << "_external_bias_nm";
  }
  output << ",fault_reason\n";
  return path;
}

void appendCsvString(std::ofstream& output, const std::string& value) {
  output << '"';
  for (const auto ch : value) {
    if (ch == '"') output << '"';
    output << ch;
  }
  output << '"';
}

void appendGravityLog(
    std::ofstream& output, double elapsed,
    wit::runtime::RuntimeState state,
    const std::map<std::uint8_t, wit::runtime::RuntimeFeedback>& feedback,
    const std::string& fault_reason = {},
    const std::optional<wit::control::GravityClosedLoopOutput>&
        gravity_output = {}) {
  output << std::setprecision(9) << elapsed << ','
         << wit::runtime::toString(state);
  const auto now = std::chrono::steady_clock::now();
  for (std::uint8_t motor = 1; motor <= 7; ++motor) {
    const auto found = feedback.find(motor);
    if (found == feedback.end()) {
      for (int field = 0; field < 13; ++field) output << ',';
      continue;
    }
    const auto& sample = found->second;
    const auto& value = sample.motion;
    const auto feedback_age_ms = std::chrono::duration<double, std::milli>(
        now - sample.received_at).count();
    output << ',' << static_cast<int>(value.status_code) << ','
           << value.position << ',' << value.velocity << ',' << value.torque
           << ',' << value.mos_temperature_c << ','
           << value.motor_temperature_c << ','
           << sample.derived_velocity_rad_s << ','
           << sample.safety_speed_rad_s << ',' << feedback_age_ms << ','
           << sample.received_interval_s * 1000.0 << ','
           << sample.source_interval_s * 1000.0 << ','
           << sample.reported_overspeed_samples << ','
           << sample.derived_overspeed_samples;
  }
  if (gravity_output.has_value()) {
    const auto& diagnostic = *gravity_output;
    output << ',';
    if (!diagnostic.velocity_lock_enabled) {
      output << "off";
    } else if (diagnostic.velocity_lock_startup) {
      output << "startup";
    } else if (diagnostic.velocity_lock_following) {
      output << "follow";
    } else if (diagnostic.velocity_lock_braking) {
      output << "braking";
    } else {
      output << "locked";
    }
    output << ',' << diagnostic.end_linear_speed_m_s << ','
           << diagnostic.end_angular_speed_rad_s << ','
           << static_cast<int>(diagnostic.external_contact_active) << ','
           << diagnostic.external_contact_score;
    for (std::size_t index = 0; index < 6; ++index) {
      output << ',';
      if (index < diagnostic.target_position.size()) {
        output << diagnostic.target_position[index];
      }
      output << ',';
      if (index < diagnostic.velocity_lock_integral_nm.size()) {
        output << diagnostic.velocity_lock_integral_nm[index];
      }
      output << ',';
      if (index < diagnostic.external_torque_residual_nm.size()) {
        output << diagnostic.external_torque_residual_nm[index];
      }
      output << ',';
      if (index < diagnostic.external_torque_bias_nm.size()) {
        output << diagnostic.external_torque_bias_nm[index];
      }
    }
  } else {
    // phase + two speeds + contact flag/score + six diagnostic quartets
    for (int field = 0; field < 29; ++field) output << ',';
  }
  output << ',';
  appendCsvString(output, fault_reason);
  output << '\n';
}

bool gravityQuitRequested() {
#ifdef _WIN32
  if (!_kbhit()) {
    return false;
  }
  const auto key = _getch();
  return key == 'q' || key == 'Q' || key == 27;
#else
  static bool input_closed = false;
  if (input_closed) {
    return false;
  }
  fd_set read_set;
  FD_ZERO(&read_set);
  FD_SET(STDIN_FILENO, &read_set);
  timeval timeout{};
  const auto ready = select(STDIN_FILENO + 1, &read_set, nullptr, nullptr,
                            &timeout);
  if (ready <= 0 || !FD_ISSET(STDIN_FILENO, &read_set)) {
    return false;
  }
  std::string command;
  if (!std::getline(std::cin, command)) {
    input_closed = true;
    return false;
  }
  command.erase(
      std::remove_if(command.begin(), command.end(),
                     [](unsigned char value) { return std::isspace(value); }),
      command.end());
  std::transform(command.begin(), command.end(), command.begin(),
                 [](unsigned char value) {
                   return static_cast<char>(std::tolower(value));
                 });
  return command == "q" || command == "quit" || command == "exit";
#endif
}

enum class ConsoleLineStatus
{
  pending,
  line,
  closed,
};

// Poll canonical terminal input without trapping the control thread inside
// std::getline(). This lets the first Ctrl+C leave the prompt immediately and
// enter the controlled safe-home transition while heartbeat remains active.
ConsoleLineStatus pollConsoleLine(std::string& line)
{
#ifdef _WIN32
  if (!_kbhit())
  {
    return ConsoleLineStatus::pending;
  }
#else
  fd_set read_set;
  FD_ZERO(&read_set);
  FD_SET(STDIN_FILENO, &read_set);
  timeval timeout{};
  const auto ready = select(STDIN_FILENO + 1, &read_set, nullptr, nullptr, &timeout);
  if (ready <= 0 || !FD_ISSET(STDIN_FILENO, &read_set))
  {
    return ConsoleLineStatus::pending;
  }
#endif

  if (!std::getline(std::cin, line))
  {
    return ConsoleLineStatus::closed;
  }
  return ConsoleLineStatus::line;
}

bool waitConsoleLine(std::string& line)
{
  while (!interrupted.load())
  {
    const auto status = pollConsoleLine(line);
    if (status == ConsoleLineStatus::line)
    {
      return true;
    }
    if (status == ConsoleLineStatus::closed)
    {
      return false;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  return false;
}

bool runGravitySafeHome(
    wit::runtime::RuntimeCore& runtime,
    const Options& options,
    const std::vector<std::uint8_t>& auxiliary_motor_ids,
    std::ofstream* gravity_log,
    std::chrono::steady_clock::time_point gravity_started) {
  wit::runtime::ReturnHomeOptions exit_options;
  exit_options.motor_ids = options.motors;
  exit_options.home_positions.assign(options.motors.size(), 0.0);
  exit_options.velocity_limits_rad_s.assign(
      options.motors.size(), options.safe_home_velocity_limit_rad_s);
  // Panthera sends one common control mode per CAN-port packet. During the
  // arm's POS_VEL return-home transition, hold J7 at its measured position in
  // the same mode so the packet never mixes MIT and POS_VEL commands.
  const auto feedback = runtime.feedbackSnapshot();
  for (const auto motor_id : auxiliary_motor_ids) {
    const auto found = feedback.find(motor_id);
    if (found == feedback.end()) {
      throw std::runtime_error(
          "gravity auxiliary feedback is unavailable during safe-home");
    }
    exit_options.motor_ids.push_back(motor_id);
    exit_options.home_positions.push_back(found->second.motion.position);
    exit_options.velocity_limits_rad_s.push_back(
        options.safe_home_velocity_limit_rad_s);
  }
  exit_options.update_rate_hz = options.rate_hz;
  exit_options.disable_after = true;
  wit::runtime::ControlledExitExecutor executor(runtime);
  std::cout << "正在保护回零，完成后失能。\n" << std::flush;
  const auto result = executor.returnHome(
      exit_options,
      [] { return termination_signals.load() >= 2; },
      [&] {
        if (gravity_log != nullptr) {
          const auto now = std::chrono::steady_clock::now();
          appendGravityLog(
              *gravity_log,
              std::chrono::duration<double>(now - gravity_started).count(),
              runtime.state(), runtime.feedbackSnapshot());
        }
      });
  if (result.aborted) {
    std::cerr << "Second termination request: safe-home aborted; disabling "
                 "immediately.\n";
    return false;
  }
  std::cout << "Safe-home completed: max|q|=" << std::fixed
            << std::setprecision(4) << result.maximum_error_rad
            << " rad; selected motors disabled.\n";
  return result.accepted;
}

#ifdef WIT_WITH_PINOCCHIO
std::unique_ptr<wit::pinocchio::PinocchioGravityModel> makeGravityModel(
    const Options& options)
{
  if (options.payload.has_value())
  {
    return std::make_unique<wit::pinocchio::PinocchioGravityModel>(
        options.urdf_path, *options.payload);
  }
  return std::make_unique<wit::pinocchio::PinocchioGravityModel>(
      options.urdf_path);
}

std::unique_ptr<wit::pinocchio::PinocchioDynamicsModel> makeDynamicsModel(
    const Options& options)
{
  if (options.payload.has_value())
  {
    return std::make_unique<wit::pinocchio::PinocchioDynamicsModel>(
        options.urdf_path, 6, *options.payload);
  }
  return std::make_unique<wit::pinocchio::PinocchioDynamicsModel>(
      options.urdf_path, 6);
}

void startPersistentGravity(
    wit::runtime::RuntimeCore& runtime,
    const Options& options,
    const std::string& mode,
    const std::vector<std::uint8_t>& selected_motor_ids) {
  auto config = wit::runtime::witGravityControllerConfig();
  const auto selected = [&selected_motor_ids](std::size_t index) {
    const auto motor_id = static_cast<std::uint8_t>(index + 1);
    return std::find(
        selected_motor_ids.begin(), selected_motor_ids.end(), motor_id) !=
        selected_motor_ids.end();
  };
  for (std::size_t index = 0; index < 6; ++index) {
    if (!selected(index)) {
      config.target_scales[index] = 0.0;
      config.kp[index] = 0.0;
      config.kd[index] = 0.0;
    }
  }

  std::unique_ptr<wit::control::IKinematicsModel> kinematics;
  std::unique_ptr<wit::control::IDynamicsModel> dynamics;
  if (mode == "free") {
    std::fill(config.kp.begin(), config.kp.end(), 0.0);
    std::fill(config.kd.begin(), config.kd.end(), 0.0);
    config.target_j4_bias_nm = 0.0;
    config.j4_auto_lock = false;
  } else if (mode == "velocity_lock") {
    // Conservative Panthera velocity-lock defaults. Gravity scales, torque
    // limits and payload remain sourced from the active generated profile.
    config.kp = {8.0, 18.0, 12.0, 10.0, 8.0, 8.0};
    config.kd = {1.5, 3.0, 2.5, 2.0, 1.2, 1.2};
    config.velocity_lock_braking_kd = {2.0, 4.0, 3.5, 2.5, 1.5, 1.5};
    config.velocity_lock_ki = {1.0, 6.0, 3.0, 3.0, 1.0, 1.0};
    config.velocity_lock_integral_limits_nm =
        {0.3, 1.0, 0.5, 0.4, 0.3, 0.3};
    config.velocity_lock_bias_preload_scales =
        {0.0, 0.5, 0.5, 0.5, 0.0, 0.0};
    config.velocity_lock_joint_relock_speed_limits_rad_s =
        {0.03, 0.03, 0.03, 0.03, 0.03, 0.03};
    config.velocity_lock_enabled = true;
    config.external_contact_detection_enabled = true;
    config.external_contact_thresholds_nm =
        {0.60, 0.80, 0.80, 0.40, 0.25, 0.20};
    config.external_contact_bias_limits_nm =
        {1.50, 3.00, 3.00, 1.50, 0.80, 0.50};
    config.external_contact_release_ratio = 0.60;
    config.external_contact_on_duration_s = 0.04;
    config.external_contact_off_duration_s = 0.08;
    config.external_contact_residual_filter_time_constant_s = 0.05;
    config.external_contact_acceleration_filter_time_constant_s = 0.04;
    config.external_contact_bias_adaptation_time_constant_s = 2.0;
    config.target_j4_bias_nm = 0.0;
    config.j4_auto_lock = false;
    for (std::size_t index = 0; index < 6; ++index) {
      if (!selected(index)) {
        config.kp[index] = 0.0;
        config.kd[index] = 0.0;
        config.velocity_lock_braking_kd[index] = 0.0;
        config.velocity_lock_ki[index] = 0.0;
        config.velocity_lock_integral_limits_nm[index] = 0.0;
      }
    }
    kinematics =
        std::make_unique<wit::pinocchio::PinocchioKinematicsModel>(
            options.urdf_path, "tcp_link", 6);
    dynamics = makeDynamicsModel(options);
  }

  auto controller =
      std::make_unique<wit::control::GravityClosedLoopController>(
          std::move(config), makeGravityModel(options), std::move(kinematics),
          std::move(dynamics));
  const auto arm_ids = wit::runtime::witArmMotorIds();
  runtime.attachGravityController(std::move(controller), arm_ids);
  const auto auxiliary = gravityAuxiliaryMotorIds(options);
  runtime.prepareGravityControl(
      std::chrono::milliseconds(options.probe_timeout_ms), auxiliary);
  auto enable_order = wit::runtime::witArmEnableOrder();
  enable_order.insert(enable_order.end(), auxiliary.begin(), auxiliary.end());
  runtime.activate(enable_order);
}
#endif

int runGravityTest(const Options& options) {
  if (!options.confirm_supported) {
    throw std::invalid_argument(
        "gravity-test requires --confirm-supported after supporting the arm, "
        "clearing the workspace, and preparing emergency power-off");
  }
#ifndef WIT_WITH_PINOCCHIO
  (void)options;
  throw std::runtime_error(
      "witd was built without Pinocchio; rebuild with WIT_WITH_PINOCCHIO=ON");
#else
  // Reject incomplete commissioning commands before opening the vendor SDK
  // or probing any physical device.
  if (options.gravity_compensation_mode ==
          GravityCompensationMode::velocity_lock &&
      (!options.gravity_lock_kp.has_value() ||
       !options.gravity_lock_kd.has_value() ||
       !options.gravity_lock_ki.has_value() ||
       !options.gravity_lock_integral_limits_nm.has_value())) {
    throw std::invalid_argument(
        "gravity velocity-lock mode requires Kp, Kd, Ki and integral limits");
  }
  wit::runtime::RuntimeCore runtime(
      hardwareRuntimeConfig(options.rate_hz, options.use_simulator),
      openHardware(options));
  // Panthera J7 shares the same SDK/CAN packet as J1--J6. Configure it even
  // though Pinocchio gravity remains a six-axis model.
  configureProfiles(runtime, options.backend == "high_torque");
  auto gravity_config = wit::runtime::witGravityControllerConfig();
  if (options.gravity_compensation_mode == GravityCompensationMode::free) {
    // Pure gravity compensation must not create a virtual spring or damper.
    // Gravity scale, torque limits and payload still come from the active
    // product profile.
    std::fill(gravity_config.kp.begin(), gravity_config.kp.end(), 0.0);
    std::fill(gravity_config.kd.begin(), gravity_config.kd.end(), 0.0);
    gravity_config.target_j4_bias_nm = 0.0;
    gravity_config.j4_auto_lock = false;
  } else if (options.gravity_compensation_mode ==
             GravityCompensationMode::velocity_lock) {
    gravity_config.kp = *options.gravity_lock_kp;
    gravity_config.kd = *options.gravity_lock_kd;
    if (options.gravity_lock_braking_kd.has_value()) {
      gravity_config.velocity_lock_braking_kd =
          *options.gravity_lock_braking_kd;
    }
    gravity_config.velocity_lock_ki = *options.gravity_lock_ki;
    gravity_config.velocity_lock_integral_limits_nm =
        *options.gravity_lock_integral_limits_nm;
    if (options.gravity_lock_bias_preload_scales.has_value()) {
      gravity_config.velocity_lock_bias_preload_scales =
          *options.gravity_lock_bias_preload_scales;
    }
    if (options.gravity_lock_joint_relock_speed_limits_rad_s.has_value()) {
      gravity_config.velocity_lock_joint_relock_speed_limits_rad_s =
          *options.gravity_lock_joint_relock_speed_limits_rad_s;
    }
    gravity_config.velocity_lock_enabled = true;
    gravity_config.pd_execution = options.gravity_lock_pd_execution;
    gravity_config.velocity_lock_linear_release_m_s =
        options.gravity_lock_linear_release_m_s;
    gravity_config.velocity_lock_angular_release_rad_s =
        options.gravity_lock_angular_release_rad_s;
    gravity_config.velocity_lock_linear_relock_m_s =
        options.gravity_lock_linear_relock_m_s;
    gravity_config.velocity_lock_angular_relock_rad_s =
        options.gravity_lock_angular_relock_rad_s;
    gravity_config.velocity_lock_settle_duration_s =
        options.gravity_lock_settle_s;
    gravity_config.velocity_lock_braking_settle_duration_s =
        options.gravity_lock_braking_settle_s;
    gravity_config.velocity_lock_braking_max_duration_s =
        options.gravity_lock_braking_max_s;
    gravity_config.velocity_lock_filter_time_constant_s =
        options.gravity_lock_filter_tau_s;
    gravity_config.velocity_lock_startup_duration_s =
        options.gravity_lock_startup_s;
    gravity_config.velocity_lock_max_follow_duration_s =
        options.gravity_lock_max_follow_s;
    gravity_config.velocity_lock_minimum_hold_duration_s =
        options.gravity_lock_minimum_hold_s;
    if (options.gravity_lock_external_torque_thresholds_nm.has_value()) {
      gravity_config.external_contact_detection_enabled = true;
      gravity_config.external_contact_thresholds_nm =
          *options.gravity_lock_external_torque_thresholds_nm;
      gravity_config.external_contact_bias_limits_nm =
          *options.gravity_lock_external_bias_limits_nm;
      gravity_config.external_contact_release_ratio =
          options.gravity_lock_external_release_ratio;
      gravity_config.external_contact_on_duration_s =
          options.gravity_lock_external_on_s;
      gravity_config.external_contact_off_duration_s =
          options.gravity_lock_external_off_s;
      gravity_config.external_contact_residual_filter_time_constant_s =
          options.gravity_lock_external_residual_filter_tau_s;
      gravity_config.external_contact_acceleration_filter_time_constant_s =
          options.gravity_lock_external_acceleration_filter_tau_s;
      gravity_config.external_contact_bias_adaptation_time_constant_s =
          options.gravity_lock_external_bias_adaptation_tau_s;
    }
    // The product-specific J4 lock is a separate state machine. Stacking it
    // with full-arm end-effector velocity lock would create two references.
    gravity_config.target_j4_bias_nm = 0.0;
    gravity_config.j4_auto_lock = false;
  }
  const auto gravity_mode_name = [&options]() {
    switch (options.gravity_compensation_mode) {
      case GravityCompensationMode::free:
        return "free (G(q))";
      case GravityCompensationMode::damped:
        return "damped (G(q)-Kd*dq)";
      case GravityCompensationMode::velocity_lock:
        return "end-effector velocity lock";
    }
    return "unknown";
  };
  std::cout << "Gravity mode: " << gravity_mode_name() << '\n';
  std::unique_ptr<wit::control::IKinematicsModel> lock_kinematics;
  std::unique_ptr<wit::control::IDynamicsModel> lock_dynamics;
  if (options.gravity_compensation_mode ==
      GravityCompensationMode::velocity_lock) {
    lock_kinematics =
        std::make_unique<wit::pinocchio::PinocchioKinematicsModel>(
            options.urdf_path, "tcp_link", 6);
    if (options.gravity_lock_external_torque_thresholds_nm.has_value()) {
      lock_dynamics = makeDynamicsModel(options);
    }
  }
  auto controller =
      std::make_unique<wit::control::GravityClosedLoopController>(
          std::move(gravity_config), makeGravityModel(options),
          std::move(lock_kinematics), std::move(lock_dynamics));
  runtime.attachGravityController(std::move(controller),
                                  wit::runtime::witArmMotorIds());
  runtime.start();
  const auto auxiliary_motor_ids = gravityAuxiliaryMotorIds(options);
  const auto prepared = runtime.prepareGravityControl(
      std::chrono::milliseconds(options.probe_timeout_ms),
      auxiliary_motor_ids);
  if (options.console_verbose) {
    std::cout << "Pre-enable disabled feedback verified:\n";
    printFeedback(prepared);
  }

  std::ofstream log;
  std::optional<std::filesystem::path> log_path;
  if (options.gravity_csv_log) {
    log_path = openGravityLog(options, log);
  }
  std::unique_ptr<wit::runtime::WitdService> read_only_service;
  std::unique_ptr<wit::runtime::LocalRpcServer> read_only_server;
  if (options.read_only_rpc) {
    if (options.rpc_port < 1 || options.rpc_port > 65535) {
      throw std::invalid_argument("rpc-port must be in range 1..65535");
    }
    read_only_service = std::make_unique<wit::runtime::WitdService>(
        runtime, options.instance_id);
    read_only_server = std::make_unique<wit::runtime::LocalRpcServer>(
        options.rpc_host, static_cast<std::uint16_t>(options.rpc_port));
  }
  if (log_path) {
    std::cout << "CSV 记录文件：" << *log_path << '\n';
  }
  auto enabled_motor_ids = options.motors;
  enabled_motor_ids.insert(
      enabled_motor_ids.end(), auxiliary_motor_ids.begin(),
      auxiliary_motor_ids.end());
  runtime.activate(filteredEnableOrder(enabled_motor_ids));

  interrupted.store(false);
  termination_signals.store(0);
  std::signal(SIGINT, onSignal);
  std::signal(SIGTERM, onSignal);
#ifndef _WIN32
  std::signal(SIGHUP, onSignal);
#endif
  std::exception_ptr read_only_rpc_error;
  std::atomic_bool stop_read_only_rpc{false};
  std::thread read_only_rpc_thread;
  if (read_only_server) {
    read_only_rpc_thread = std::thread([&] {
      try {
        read_only_server->serve(
            [&](std::uint64_t client_id, const std::string& request) {
              if (request != "HELLO" && request != "SNAPSHOT" &&
                  request != "TELEMETRY") {
                return std::string(
                    "{\"ok\":false,\"error\":"
                    "\"gravity RPC permits only HELLO, SNAPSHOT and TELEMETRY\"}");
              }
              return read_only_service->handle(client_id, request);
            },
            [&](std::uint64_t client_id) {
              read_only_service->clientDisconnected(client_id);
            },
            stop_read_only_rpc);
      } catch (...) {
        read_only_rpc_error = std::current_exception();
        interrupted.store(true);
      }
    });
    if (options.console_verbose) {
      std::cout << "Gravity read-only RPC listening on "
                << options.rpc_host << ':' << options.rpc_port << '\n';
    }
  }
  const auto started = std::chrono::steady_clock::now();
  std::cout << "重力补偿运行中。输入 q 回车或按 Ctrl+C 退出。\n" << std::flush;
  auto next_log_flush = started + std::chrono::seconds(1);
  std::exception_ptr control_error;
  std::map<std::uint8_t, wit::runtime::RuntimeFeedback> last_feedback;
  try {
    while (!interrupted.load()) {
      if (gravityQuitRequested()) {
        std::cout << "Gravity stop requested by q.\n";
        break;
      }
      const auto now = std::chrono::steady_clock::now();
      const auto elapsed =
          std::chrono::duration<double>(now - started).count();
      if (options.duration_s > 0.0 && elapsed >= options.duration_s) {
        break;
      }
      runtime.heartbeat(now);
      const auto state = runtime.state();
      const auto current_feedback = runtime.feedbackSnapshot();
      if (state != wit::runtime::RuntimeState::fault &&
          !current_feedback.empty()) {
        last_feedback = current_feedback;
      }
      if (log_path) {
        const auto& diagnostic_feedback =
            state == wit::runtime::RuntimeState::fault &&
                    current_feedback.empty()
                ? last_feedback
                : current_feedback;
        appendGravityLog(
            log, elapsed, state, diagnostic_feedback,
            state == wit::runtime::RuntimeState::fault
                ? runtime.fault()
                : std::string{},
            runtime.gravityControlSnapshot());
        if (now >= next_log_flush) {
          log.flush();
          next_log_flush = now + std::chrono::seconds(1);
        }
      }
      if (state == wit::runtime::RuntimeState::fault) {
        throw std::runtime_error("gravity-test fault: " + runtime.fault());
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
  } catch (...) {
    // Do not let a joinable RPC thread reach its destructor while unwinding.
    // std::thread would call std::terminate() and hide the original runtime
    // safety fault, which is the information needed to diagnose the arm.
    control_error = std::current_exception();
  }
  interrupted.store(true);
  if (!control_error &&
      options.exit_policy == ExitPolicy::return_home &&
      runtime.state() == wit::runtime::RuntimeState::active &&
      termination_signals.load() < 2) {
    try {
      const auto accepted = runGravitySafeHome(
          runtime, options, auxiliary_motor_ids,
          log_path ? &log : nullptr, started);
      if (!accepted) {
        std::cerr << "Safe-home did not meet acceptance or was aborted; "
                     "disabling now.\n";
      }
    } catch (const std::exception& error) {
      std::cerr << "Safe-home failed: " << error.what()
                << "; disabling now.\n";
    }
  }
  runtime.shutdown();
  stop_read_only_rpc.store(true);
  if (read_only_rpc_thread.joinable()) read_only_rpc_thread.join();
  if (log_path) {
    log.flush();
  }
  const auto metrics = runtime.loopMetrics();
  std::cout << "Gravity test ended with all selected motors disabled. "
            << "measured_rate_hz=" << std::fixed << std::setprecision(3)
            << metrics.measured_rate_hz
            << " deadline_misses=" << metrics.deadline_misses << '\n';
  if (log_path) {
    std::cout << "CSV saved: " << *log_path << '\n';
  }
  if (read_only_rpc_error) {
    std::rethrow_exception(read_only_rpc_error);
  }
  if (control_error) {
    std::rethrow_exception(control_error);
  }
  return 0;
#endif
}

#ifdef WIT_WITH_PINOCCHIO

struct KinematicsPlan {
  KinematicsTargetKind target_kind{KinematicsTargetKind::relative_pose};
  std::vector<double> start;
  std::vector<double> target;
  wit::control::CartesianPose start_pose;
  wit::control::CartesianPose requested_pose;
  wit::control::CartesianPose target_pose;
  double max_joint_step_rad{};
  double peak_command_speed_rad_s{};
  double cartesian_error_m{};
  double orientation_error_rad{};
  std::size_t ik_iterations{};
};

KinematicsTargetKind targetKind(const Options& options) {
  if (options.joint_target.has_value()) {
    return KinematicsTargetKind::joint_target;
  }
  if (options.joint_delta.has_value()) {
    return KinematicsTargetKind::joint_delta;
  }
  if (options.target_xyz.has_value() || options.target_rpy.has_value()) {
    return KinematicsTargetKind::absolute_pose;
  }
  return KinematicsTargetKind::relative_pose;
}

const char* targetKindName(KinematicsTargetKind kind) {
  switch (kind) {
    case KinematicsTargetKind::relative_pose: return "relative IK";
    case KinematicsTargetKind::absolute_pose: return "absolute IK";
    case KinematicsTargetKind::joint_target: return "absolute joint target";
    case KinematicsTargetKind::joint_delta: return "relative joint delta";
  }
  return "unknown";
}

double posePositionError(
    const wit::control::CartesianPose& actual,
    const wit::control::CartesianPose& expected) {
  double squared = 0.0;
  for (std::size_t index = 0; index < 3; ++index) {
    const auto difference = actual.translation[index] -
                            expected.translation[index];
    squared += difference * difference;
  }
  return std::sqrt(squared);
}

double poseOrientationError(
    const wit::control::CartesianPose& actual,
    const wit::control::CartesianPose& expected) {
  double frobenius_inner_product = 0.0;
  for (std::size_t index = 0; index < 9; ++index) {
    frobenius_inner_product += actual.rotation[index] *
                               expected.rotation[index];
  }
  const auto cosine = std::clamp(
      (frobenius_inner_product - 1.0) * 0.5, -1.0, 1.0);
  return std::acos(cosine);
}

std::array<double, 9> rpyRotation(const std::array<double, 3>& rpy) {
  const auto cr = std::cos(rpy[0]);
  const auto sr = std::sin(rpy[0]);
  const auto cp = std::cos(rpy[1]);
  const auto sp = std::sin(rpy[1]);
  const auto cy = std::cos(rpy[2]);
  const auto sy = std::sin(rpy[2]);
  // R = Rz(yaw) * Ry(pitch) * Rx(roll), row major.
  return {
      cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr,
      sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr,
      -sp, cp * sr, cp * cr};
}

std::array<double, 3> rotationRpy(const std::array<double, 9>& rotation) {
  const auto pitch = std::asin(std::clamp(-rotation[6], -1.0, 1.0));
  const auto cp = std::cos(pitch);
  if (std::abs(cp) > 1.0e-8) {
    return {std::atan2(rotation[7], rotation[8]), pitch,
            std::atan2(rotation[3], rotation[0])};
  }
  return {0.0, pitch, std::atan2(-rotation[1], rotation[4])};
}

std::vector<double> armPositions(
    const std::map<std::uint8_t, wit::runtime::RuntimeFeedback>& feedback) {
  std::vector<double> result;
  result.reserve(6);
  for (std::uint8_t motor_id = 1; motor_id <= 6; ++motor_id) {
    const auto found = feedback.find(motor_id);
    if (found == feedback.end()) {
      throw std::runtime_error(
          "J" + std::to_string(motor_id) + " has no motion feedback");
    }
    result.push_back(found->second.motion.position);
  }
  return result;
}

std::vector<double> armVelocities(
    const std::map<std::uint8_t, wit::runtime::RuntimeFeedback>& feedback) {
  std::vector<double> result;
  result.reserve(6);
  for (std::uint8_t motor_id = 1; motor_id <= 6; ++motor_id) {
    const auto found = feedback.find(motor_id);
    if (found == feedback.end()) {
      throw std::runtime_error(
          "J" + std::to_string(motor_id) + " has no motion feedback");
    }
    result.push_back(found->second.motion.velocity);
  }
  return result;
}

double jointVelocityLimit(const Options& options, std::size_t index) {
  if (options.joint_velocity_limits_rad_s.has_value()) {
    return options.joint_velocity_limits_rad_s->at(index);
  }
  return options.velocity_limit_rad_s;
}

std::vector<double> jointVelocityLimits(const Options& options)
{
  std::vector<double> limits(6);
  for (std::size_t index = 0; index < limits.size(); ++index)
  {
    limits[index] = jointVelocityLimit(options, index);
  }
  return limits;
}

double mitKp(const Options& options, std::size_t index) {
  if (options.mit_kp_list.has_value()) {
    return options.mit_kp_list->at(index);
  }
  return options.mit_kp_scalar_explicit
      ? options.mit_kp
      : wit::runtime::witMitTrajectoryProfile().kp.at(index);
}

double mitKd(const Options& options, std::size_t index) {
  if (options.mit_kd_list.has_value()) {
    return options.mit_kd_list->at(index);
  }
  return options.mit_kd_scalar_explicit
      ? options.mit_kd
      : wit::runtime::witMitTrajectoryProfile().kd.at(index);
}

std::unique_ptr<wit::control::JointImpedanceController>
makeMitImpedanceController(
    const Options& options, const std::vector<double>& torque_limits_nm) {
  wit::control::JointImpedanceConfig config;
  config.pd_execution =
      wit::runtime::witMitTrajectoryProfile().pd_execution;
  config.torque_limits_nm = torque_limits_nm;
  config.kp.resize(6);
  config.kd.resize(6);
  for (std::size_t index = 0; index < 6; ++index) {
    config.kp[index] = mitKp(options, index);
    config.kd[index] = mitKd(options, index);
  }
  return std::make_unique<wit::control::JointImpedanceController>(
      std::move(config));
}

const std::vector<double>& mitTauScales(const Options& options) {
  return options.mit_tau_scales.has_value()
      ? *options.mit_tau_scales
      : wit::runtime::witMitTrajectoryProfile().tau_scale;
}

const std::vector<double>& mitNegativeDirectionBiases(
    const Options& options) {
  return options.mit_negative_direction_biases_nm.has_value()
      ? *options.mit_negative_direction_biases_nm
      : wit::runtime::witMitTrajectoryProfile()
            .negative_direction_bias_nm;
}

const std::vector<double>& mitPositiveDirectionBiases(
    const Options& options) {
  return options.mit_positive_direction_biases_nm.has_value()
      ? *options.mit_positive_direction_biases_nm
      : wit::runtime::witMitTrajectoryProfile()
            .positive_direction_bias_nm;
}

void addMitTorqueBiases(
    const Options& options, double ramp,
    const std::vector<double>& torque_limits,
    std::vector<double>& torque_ff) {
  if (!options.mit_torque_biases_nm.has_value()) return;
  for (std::size_t index = 0; index < torque_ff.size(); ++index) {
    torque_ff[index] = std::clamp(
        torque_ff[index] + options.mit_torque_biases_nm->at(index) * ramp,
        -torque_limits.at(index), torque_limits.at(index));
  }
}

void updateMitDirectionalTorqueBiases(
    const Options& options, const std::vector<double>& target_velocity,
    double dt_s, const std::vector<double>& torque_limits,
    std::vector<int>& last_direction,
    std::vector<double>& applied_bias_nm,
    std::vector<double>& torque_ff) {
  const auto& negative = mitNegativeDirectionBiases(options);
  const auto& positive = mitPositiveDirectionBiases(options);
  const auto deadband = options.mit_direction_velocity_deadband_rad_s;
  const auto maximum_change =
      options.mit_direction_bias_ramp_nm_per_s * dt_s;
  for (std::size_t index = 0; index < torque_ff.size(); ++index) {
    if (target_velocity[index] < -deadband) {
      last_direction[index] = -1;
    } else if (target_velocity[index] > deadband) {
      last_direction[index] = 1;
    }
    const auto desired = last_direction[index] < 0
        ? negative[index]
        : (last_direction[index] > 0 ? positive[index] : 0.0);
    const auto delta = std::clamp(
        desired - applied_bias_nm[index], -maximum_change, maximum_change);
    applied_bias_nm[index] += delta;
    torque_ff[index] = std::clamp(
        torque_ff[index] + applied_bias_nm[index],
        -torque_limits[index], torque_limits[index]);
  }
}

void updateMitHoldIntegral(
    const std::vector<double>& target,
    const std::vector<double>& actual,
    const std::vector<double>& target_velocity,
    const std::vector<double>& actual_velocity, double dt_s,
    const std::vector<double>& torque_limits,
    std::vector<double>& hold_integral_nm,
    std::vector<double>& torque_ff) {
  const auto& profile = wit::runtime::witMitTrajectoryProfile();
  const auto decay_step = profile.hold_integral_decay_nm_per_s * dt_s;
  for (std::size_t index = 0; index < torque_ff.size(); ++index) {
    const auto error = target[index] - actual[index];
    if (std::abs(target_velocity[index]) >
        profile.hold_integral_velocity_threshold_rad_s) {
      // A new trajectory must not inherit the previous endpoint's integral.
      const auto delta = std::clamp(
          -hold_integral_nm[index], -decay_step, decay_step);
      hold_integral_nm[index] += delta;
    } else if (std::abs(actual_velocity[index]) >
               profile.hold_integral_velocity_threshold_rad_s) {
      // Freeze the useful static-friction estimate during breakaway instead
      // of erasing it on every quantized velocity spike.  If the mechanism
      // has crossed the target, clear an integral that now points in the
      // wrong direction immediately so it cannot keep accelerating away.
      if (hold_integral_nm[index] * error < 0.0) {
        hold_integral_nm[index] = 0.0;
      }
    } else {
      if (hold_integral_nm[index] * error < 0.0) {
        hold_integral_nm[index] = 0.0;
      }
      if (std::abs(error) > profile.hold_integral_error_deadband_rad) {
        hold_integral_nm[index] = std::clamp(
            hold_integral_nm[index] +
                profile.hold_integral_ki_nm_per_rad_s[index] * error * dt_s,
            -profile.hold_integral_limit_nm[index],
            profile.hold_integral_limit_nm[index]);
      }
    }
    torque_ff[index] = std::clamp(
        torque_ff[index] + hold_integral_nm[index],
        -torque_limits[index], torque_limits[index]);
  }
}

void applyMitPositiveBreakaway(
    const std::vector<double>& target,
    const std::vector<double>& actual,
    const std::vector<double>& target_velocity,
    double dt_s,
    std::vector<double>& elapsed_s,
    std::vector<double>& applied_boost_nm,
    const std::vector<double>& continuous_torque_limits,
    std::vector<double>& torque_ff) {
  const auto& profile = wit::runtime::witMitTrajectoryProfile();
  for (std::size_t index = 0; index < torque_ff.size(); ++index) {
    const auto peak = profile.positive_breakaway_peak_nm[index];
    if (peak <= 0.0) continue;
    const auto error = target[index] - actual[index];
    const bool eligible =
        peak > 0.0 &&
        target_velocity[index] >
            profile.positive_breakaway_velocity_threshold_rad_s &&
        error > profile.positive_breakaway_error_threshold_rad &&
        elapsed_s[index] < profile.positive_breakaway_max_duration_s;
    if (eligible) {
      elapsed_s[index] = std::min(
          profile.positive_breakaway_max_duration_s,
          elapsed_s[index] + dt_s);
    }
    const auto maximum_boost = std::max(
        0.0, peak - continuous_torque_limits[index]);
    const auto desired_boost = eligible ? maximum_boost : 0.0;
    const auto maximum_change =
        maximum_boost * dt_s / profile.positive_breakaway_ramp_s;
    applied_boost_nm[index] += std::clamp(
        desired_boost - applied_boost_nm[index],
        -maximum_change, maximum_change);
    torque_ff[index] = std::min(
        peak, torque_ff[index] + applied_boost_nm[index]);
  }
}

KinematicsPlan makeKinematicsPlan(
    const Options& options,
    wit::pinocchio::PinocchioKinematicsModel& kinematics,
    const std::vector<double>& start) {
  KinematicsPlan plan;
  plan.target_kind = targetKind(options);
  plan.start = start;
  plan.start_pose = kinematics.forward(start);
  plan.requested_pose = plan.start_pose;
  wit::control::KinematicsIkResult ik;
  if (plan.target_kind == KinematicsTargetKind::relative_pose) {
    plan.requested_pose.translation[0] += options.dx_m;
    plan.requested_pose.translation[1] += options.dy_m;
    plan.requested_pose.translation[2] += options.dz_m;
    ik = kinematics.solveTranslationOffset(
        start, {options.dx_m, options.dy_m, options.dz_m});
    plan.target = ik.position;
    plan.ik_iterations = ik.iterations;
  } else if (plan.target_kind == KinematicsTargetKind::absolute_pose) {
    if (options.target_xyz.has_value()) {
      plan.requested_pose.translation = *options.target_xyz;
    }
    if (options.target_rpy.has_value()) {
      plan.requested_pose.rotation = rpyRotation(*options.target_rpy);
    }
    const auto translation_step =
        posePositionError(plan.requested_pose, plan.start_pose);
    const auto rotation_step =
        poseOrientationError(plan.requested_pose, plan.start_pose);
    if (translation_step <= 1.0e-12 && rotation_step <= 1.0e-12) {
      throw std::runtime_error(
          "absolute IK target is already the current pose");
    }
    ik = kinematics.solvePose(start, plan.requested_pose);
    plan.target = ik.position;
    plan.ik_iterations = ik.iterations;
  } else if (plan.target_kind == KinematicsTargetKind::joint_target) {
    plan.target = *options.joint_target;
  } else {
    plan.target.resize(start.size());
    for (std::size_t index = 0; index < start.size(); ++index) {
      plan.target[index] = start[index] + options.joint_delta->at(index);
    }
  }
  if ((plan.target_kind == KinematicsTargetKind::relative_pose ||
       plan.target_kind == KinematicsTargetKind::absolute_pose) &&
      !ik.success) {
    std::ostringstream message;
    message << "IK did not converge after " << ik.iterations
            << " iterations; SE(3) error=" << ik.error_norm;
    throw std::runtime_error(message.str());
  }
  plan.target_pose = kinematics.forward(plan.target);
  if (plan.target_kind == KinematicsTargetKind::joint_target ||
      plan.target_kind == KinematicsTargetKind::joint_delta) {
    plan.requested_pose = plan.target_pose;
  }
  const auto& profiles = wit::runtime::witAllJointProfiles();
  for (std::size_t index = 0; index < plan.target.size(); ++index) {
    const auto& limits = profiles.at(index).safety_limits;
    if (plan.start[index] < limits.position_min ||
        plan.start[index] > limits.position_max)
    {
      throw std::runtime_error(
          "cycle start J" + std::to_string(index + 1) +
          " is outside the configured joint limit");
    }
    if (options.cycle_waypoint_joints.has_value() &&
        (options.cycle_waypoint_joints->at(index) < limits.position_min ||
         options.cycle_waypoint_joints->at(index) > limits.position_max))
    {
      throw std::runtime_error(
          "cycle waypoint J" + std::to_string(index + 1) +
          " is outside the configured joint limit");
    }
    const auto step = options.cycle_waypoint_joints.has_value()
        ? std::max(
              std::abs(options.cycle_waypoint_joints->at(index) -
                       plan.start[index]),
              std::abs(plan.target[index] -
                       options.cycle_waypoint_joints->at(index)))
        : std::abs(plan.target[index] - plan.start[index]);
    plan.max_joint_step_rad = std::max(plan.max_joint_step_rad, step);
    if (plan.target[index] < limits.position_min ||
        plan.target[index] > limits.position_max) {
      throw std::runtime_error(
          "target J" + std::to_string(index + 1) +
          " is outside the configured joint limit");
    }
  }
  if (options.mode != Mode::kinematics_console &&
      plan.max_joint_step_rad > options.max_joint_step_rad) {
    std::ostringstream message;
    message << "target requires a " << plan.max_joint_step_rad
            << " rad joint step, exceeding --max-joint-step "
            << options.max_joint_step_rad;
    throw std::runtime_error(message.str());
  }
  plan.peak_command_speed_rad_s = 0.0;
  for (std::size_t index = 0; index < plan.target.size(); ++index) {
    const auto segment_step = options.cycle_waypoint_joints.has_value()
        ? std::max(
              std::abs(options.cycle_waypoint_joints->at(index) -
                       plan.start[index]),
              std::abs(plan.target[index] -
                       options.cycle_waypoint_joints->at(index)))
        : std::abs(plan.target[index] - plan.start[index]);
    const auto peak_speed =
        1.875 * segment_step / options.move_duration_s;
    plan.peak_command_speed_rad_s = std::max(
        plan.peak_command_speed_rad_s, peak_speed);
    if (options.kinematics_control_mode ==
            KinematicsControlMode::position_velocity &&
        options.mode != Mode::kinematics_console &&
        peak_speed > jointVelocityLimit(options, index) + 1.0e-12) {
      std::ostringstream message;
      message << "J" << index + 1 << " quintic peak speed " << peak_speed
              << " rad/s exceeds its POS_VEL limit "
              << jointVelocityLimit(options, index)
              << "; increase --move-duration-s";
      throw std::runtime_error(message.str());
    }
  }
  plan.cartesian_error_m = posePositionError(
      plan.target_pose, plan.requested_pose);
  plan.orientation_error_rad = poseOrientationError(
      plan.target_pose, plan.requested_pose);
  if (plan.cartesian_error_m > 0.0005 ||
      plan.orientation_error_rad > 0.001) {
    throw std::runtime_error("IK FK verification error exceeds 0.5 mm");
  }
  return plan;
}

const char* kinematicsModeName(KinematicsControlMode mode) {
  return mode == KinematicsControlMode::position_velocity ? "POS_VEL" : "MIT";
}

void printKinematicsPlan(const Options& options, const KinematicsPlan& plan) {
  const auto start_rpy = rotationRpy(plan.start_pose.rotation);
  const auto target_rpy = rotationRpy(plan.target_pose.rotation);
  std::cout << std::fixed << std::setprecision(6)
            << (options.mode == Mode::kinematics_console
                    ? "FK/IK plan (current hold remains enabled; target is not sent yet):\n"
                    : "FK/IK plan (motors remain disabled):\n")
            << "  mode: " << kinematicsModeName(options.kinematics_control_mode)
            << "\n  target type: " << targetKindName(plan.target_kind)
            << "\n  current XYZ [m]: [" << plan.start_pose.translation[0]
            << ", " << plan.start_pose.translation[1] << ", "
            << plan.start_pose.translation[2] << "]\n"
            << "  target  XYZ [m]: [" << plan.target_pose.translation[0]
            << ", " << plan.target_pose.translation[1] << ", "
            << plan.target_pose.translation[2] << "]\n"
            << "  current RPY [rad]: [" << start_rpy[0] << ", "
            << start_rpy[1] << ", " << start_rpy[2] << "]\n"
            << "  target  RPY [rad]: [" << target_rpy[0] << ", "
            << target_rpy[1] << ", " << target_rpy[2] << "]\n"
            << "  FK verification error: "
            << plan.cartesian_error_m * 1000.0 << " mm\n"
            << "  orientation verification error: "
            << plan.orientation_error_rad << " rad\n"
            << "  IK iterations: " << plan.ik_iterations << '\n';
  for (std::size_t index = 0; index < plan.start.size(); ++index) {
    std::cout << "  J" << index + 1 << ": " << plan.start[index]
              << " -> " << plan.target[index]
              << " rad (delta " << plan.target[index] - plan.start[index]
              << ")\n";
  }
  std::cout << "  maximum joint step: " << plan.max_joint_step_rad << " rad\n";
  if (options.posvel_jerk_limited_trajectory &&
      options.kinematics_control_mode ==
          KinematicsControlMode::position_velocity)
  {
    std::cout << "  trajectory: Ruckig jerk-limited S-curve\n";
  }
  else
  {
    std::cout << "  peak quintic joint speed: "
              << plan.peak_command_speed_rad_s << " rad/s\n";
  }
}

std::filesystem::path openKinematicsLog(
    const Options& options, std::ofstream& output) {
  std::filesystem::create_directories(options.log_dir);
  const auto stamp = std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::system_clock::now().time_since_epoch()).count();
  const auto mode = options.kinematics_control_mode ==
                            KinematicsControlMode::position_velocity
                        ? "posvel"
                        : "mit";
  const auto path = std::filesystem::path(options.log_dir) /
                    ("witd_kinematics_" + std::string(mode) + "_" +
                     std::to_string(stamp) + ".csv");
  output.open(path);
  if (!output) {
    throw std::runtime_error("cannot create kinematics-test CSV log");
  }
  output << "elapsed_s,phase";
  for (int motor = 1; motor <= 6; ++motor) {
    output << ",j" << motor << "_target_rad,j" << motor
           << "_command_rad,j" << motor
           << "_actual_rad,j" << motor << "_v_rad_s,j" << motor
           << "_tau_nm,j" << motor << "_model_gravity_nm,j" << motor
           << "_pre_integral_ff_nm,j" << motor << "_hold_integral_nm,j"
           << motor << "_final_ff_nm,j" << motor << "_ff_saturated,j"
           << motor << "_mos_c,j" << motor << "_motor_c";
  }
  output << ",x_m,y_m,z_m,j7_target_rad,j7_command_rad,j7_actual_rad,"
         << "j7_v_rad_s,j7_tau_nm,j7_control_mode,gripper_contact_state\n";
  return path;
}

struct GripperLogSample {
  double target;
  double command;
  const char* mode;
  const char* contact_state;
};

void appendKinematicsLog(
    std::ofstream& output, double elapsed, const std::string& phase,
    const std::vector<double>& target,
    const std::vector<double>& command,
    const std::map<std::uint8_t, wit::runtime::RuntimeFeedback>& feedback,
    const wit::control::CartesianPose& actual_pose,
    const std::vector<double>& model_gravity,
    const std::vector<double>& pre_integral_ff,
    const std::vector<double>& hold_integral,
    const std::vector<double>& final_ff,
    const std::vector<double>& torque_limits,
    const GripperLogSample* gripper = nullptr) {
  output << std::setprecision(9) << elapsed << ',' << phase;
  for (std::uint8_t motor = 1; motor <= 6; ++motor) {
    const auto found = feedback.find(motor);
    if (found == feedback.end()) {
      output << ',' << target[motor - 1] << ',' << command[motor - 1]
             << ",,,,,,,,,,";
      continue;
    }
    const auto index = static_cast<std::size_t>(motor - 1);
    const auto saturated = std::abs(final_ff[index]) >=
        torque_limits[index] - 1.0e-6;
    output << ',' << target[motor - 1] << ',' << command[motor - 1] << ','
           << found->second.motion.position << ','
           << found->second.motion.velocity << ','
           << found->second.motion.torque << ','
           << model_gravity[index] << ',' << pre_integral_ff[index] << ','
           << hold_integral[index] << ',' << final_ff[index] << ','
           << (saturated ? 1 : 0) << ','
           << found->second.motion.mos_temperature_c << ','
           << found->second.motion.motor_temperature_c;
  }
  output << ',' << actual_pose.translation[0] << ','
         << actual_pose.translation[1] << ','
         << actual_pose.translation[2];
  if (!gripper) {
    output << ",,,,,,,\n";
    return;
  }
  output << ',' << gripper->target << ',' << gripper->command;
  const auto j7 = feedback.find(7);
  if (j7 == feedback.end()) {
    output << ",,,";
  } else {
    const auto& motion = j7->second.motion;
    output << ',' << motion.position << ',' << motion.velocity
           << ',' << motion.torque;
  }
  output << ',' << gripper->mode << ',' << gripper->contact_state << '\n';
}

double directionSafeBias(double requested, double model_torque) {
  if (requested == 0.0 || model_torque == 0.0 ||
      std::signbit(requested) != std::signbit(model_torque)) {
    return 0.0;
  }
  return requested * std::min(1.0, std::abs(model_torque) / 2.0);
}

double maximumPositionError(
    const std::vector<double>& expected,
    const std::vector<double>& actual) {
  double result = 0.0;
  for (std::size_t index = 0; index < expected.size(); ++index) {
    result = std::max(result, std::abs(expected[index] - actual[index]));
  }
  return result;
}

struct EndpointAccuracy {
  double joint_error_rad{};
  double position_error_m{};
  double orientation_error_rad{};
};

// Commissioning acceptance for encoder-derived FK. Physical TCP accuracy
// still requires an external measurement system.
constexpr double kEndpointPositionToleranceM = 0.0002;

EndpointAccuracy measureEndpoint(
    wit::pinocchio::PinocchioKinematicsModel& kinematics,
    const std::vector<double>& expected_joints,
    const wit::control::CartesianPose& expected_pose,
    const std::map<std::uint8_t, wit::runtime::RuntimeFeedback>& feedback) {
  const auto actual_joints = armPositions(feedback);
  const auto actual_pose = kinematics.forward(actual_joints);
  return EndpointAccuracy{
      maximumPositionError(expected_joints, actual_joints),
      posePositionError(actual_pose, expected_pose),
      poseOrientationError(actual_pose, expected_pose)};
}

bool endpointPassed(const EndpointAccuracy& accuracy) {
  constexpr double joint_tolerance_rad = 0.01;
  constexpr double orientation_tolerance_rad = 0.01;
  return accuracy.joint_error_rad <= joint_tolerance_rad &&
         accuracy.position_error_m <= kEndpointPositionToleranceM &&
         accuracy.orientation_error_rad <= orientation_tolerance_rad;
}

void printEndpointAccuracy(
    const char* label, const EndpointAccuracy& accuracy) {
  std::cout << std::fixed << std::setprecision(6)
            << label << ": max|qerr|=" << accuracy.joint_error_rad
            << " rad, position_error="
            << accuracy.position_error_m * 1000.0
            << " mm, orientation_error="
            << accuracy.orientation_error_rad << " rad, result="
            << (endpointPassed(accuracy) ? "PASS" : "FAIL") << '\n';
}

void printJointRepeatability(
    const char* label, const std::vector<double>& expected,
    const std::vector<std::vector<double>>& samples) {
  if (samples.empty()) return;
  std::cout << label << " joint repeatability (" << samples.size()
            << " samples):\n";
  for (std::size_t joint = 0; joint < expected.size(); ++joint) {
    double minimum = samples.front().at(joint);
    double maximum = minimum;
    double maximum_error = std::abs(minimum - expected[joint]);
    for (const auto& sample : samples) {
      minimum = std::min(minimum, sample.at(joint));
      maximum = std::max(maximum, sample.at(joint));
      maximum_error = std::max(
          maximum_error, std::abs(sample.at(joint) - expected[joint]));
    }
    std::cout << "  J" << joint + 1
              << ": span=" << std::fixed << std::setprecision(6)
              << maximum - minimum << " rad, max|error|="
              << maximum_error << " rad, range=[" << minimum << ", "
              << maximum << "]\n";
  }
}

int runFkPreview(const Options& options) {
  wit::pinocchio::PinocchioKinematicsModel kinematics(
      options.urdf_path, "tcp_link", 6);
  const auto& joints = *options.fk_joints;
  const auto profiles = wit::runtime::witArmJointProfiles();
  for (std::size_t index = 0; index < joints.size(); ++index) {
    const auto& limit = profiles[index].safety_limits;
    if (joints[index] < limit.position_min ||
        joints[index] > limit.position_max) {
      throw std::invalid_argument(
          "FK J" + std::to_string(index + 1) +
          " is outside its configured joint limit");
    }
  }
  const auto pose = kinematics.forward(joints);
  const auto rpy = rotationRpy(pose.rotation);
  constexpr double radians_to_degrees = 57.2957795130823208768;
  std::cout << std::fixed << std::setprecision(9)
            << "FK preview only; no serial/CAN device was opened.\n"
            << "XYZ [m]: [" << pose.translation[0] << ", "
            << pose.translation[1] << ", " << pose.translation[2]
            << "]\nRPY [rad]: [" << rpy[0] << ", " << rpy[1] << ", "
            << rpy[2] << "]\nRPY [deg]: ["
            << rpy[0] * radians_to_degrees << ", "
            << rpy[1] * radians_to_degrees << ", "
            << rpy[2] * radians_to_degrees << "]\nRotation matrix:\n";
  for (std::size_t row = 0; row < 3; ++row) {
    std::cout << "  [";
    for (std::size_t column = 0; column < 3; ++column) {
      if (column != 0) std::cout << ", ";
      std::cout << pose.rotation[row * 3 + column];
    }
    std::cout << "]\n";
  }
  return 0;
}

int runKinematicsTest(const Options& options) {
  wit::runtime::RuntimeCore runtime(
      hardwareRuntimeConfig(options.rate_hz, options.use_simulator),
      openHardware(options));
  configureProfiles(runtime, false);
  runtime.start();
  try {
    const auto prepared = runtime.probeDisabledFeedback(
        wit::runtime::witArmMotorIds(),
        std::chrono::milliseconds(options.probe_timeout_ms));
    const auto measured_start = armPositions(prepared);
    const bool prepare_cycle_start = options.zero_cycle_start ||
        options.cycle_start_joints.has_value();
    const auto cycle_start = options.cycle_start_joints.has_value()
        ? *options.cycle_start_joints
        : (options.zero_cycle_start
              ? std::vector<double>(6, 0.0)
              : measured_start);
    wit::pinocchio::PinocchioKinematicsModel kinematics(
        options.urdf_path, "tcp_link", 6);
    const auto plan = makeKinematicsPlan(options, kinematics, cycle_start);
    const bool endpoint_trim_enabled =
        (options.kinematics_control_mode == KinematicsControlMode::mit &&
         options.mit_endpoint_trim) ||
        (options.kinematics_control_mode ==
             KinematicsControlMode::position_velocity &&
         options.posvel_endpoint_trim);
    const auto endpoint_trim_gain =
        options.kinematics_control_mode == KinematicsControlMode::mit
            ? options.mit_endpoint_trim_gain
            : options.posvel_endpoint_trim_gain;
    const auto endpoint_trim_limit_rad =
        options.kinematics_control_mode == KinematicsControlMode::mit
            ? options.mit_endpoint_trim_limit_rad
            : options.posvel_endpoint_trim_limit_rad;
    const auto posvel_trim_axis = [&](std::size_t index)
    {
      const auto motor_id = static_cast<std::uint8_t>(index + 1);
      return std::find(options.posvel_trim_motor_ids.begin(),
                       options.posvel_trim_motor_ids.end(),
                       motor_id) != options.posvel_trim_motor_ids.end();
    };
    printKinematicsPlan(options, plan);
    if (options.kinematics_control_mode == KinematicsControlMode::mit) {
      std::cout << "  per-axis MIT Kp: [";
      for (std::size_t index = 0; index < 6; ++index) {
        if (index != 0) std::cout << ", ";
        std::cout << mitKp(options, index);
      }
      std::cout << "]\n  per-axis MIT Kd: [";
      for (std::size_t index = 0; index < 6; ++index) {
        if (index != 0) std::cout << ", ";
        std::cout << mitKd(options, index);
      }
      std::cout << "]\n  repeat cycles: " << options.repeat_cycles
                << (options.zero_cycle_start
                        ? ", fixed cycle start: joint zero\n"
                        : (options.cycle_start_joints.has_value()
                              ? ", fixed non-zero cycle start\n"
                              : "\n"));
      if (options.cycle_waypoint_joints.has_value())
      {
        std::cout << "  cycle waypoint [rad]: [";
        for (std::size_t index = 0; index < 6; ++index)
        {
          if (index != 0) std::cout << ", ";
          std::cout << options.cycle_waypoint_joints->at(index);
        }
        std::cout << "]\n";
      }
      if (options.mit_endpoint_trim)
      {
        std::cout << "  endpoint iterative learning: gain="
                  << options.mit_endpoint_trim_gain
                  << " per cycle, limit="
                  << options.mit_endpoint_trim_limit_rad << " rad\n";
        if (options.mit_endpoint_fine_trim_rate > 0.0)
        {
          std::cout << "  experimental settle fine trim: rate="
                    << options.mit_endpoint_fine_trim_rate
                    << " 1/s after "
                    << options.mit_endpoint_fine_trim_delay_s << " s\n";
        }
        else
        {
          std::cout << "  experimental settle fine trim: disabled\n";
        }
        if (options.mit_start_trim.has_value() ||
            options.mit_target_trim.has_value())
        {
          std::cout << "  initial endpoint trims loaded from commissioning "
                       "profile\n";
        }
      }
      if (options.mit_tau_scales_start.has_value() &&
          options.mit_tau_scales.has_value()) {
        std::cout << "  MIT tau scales zero -> target: [";
        for (std::size_t index = 0; index < 6; ++index) {
          if (index != 0) std::cout << ", ";
          std::cout << options.mit_tau_scales_start->at(index)
                    << "->" << options.mit_tau_scales->at(index);
        }
        std::cout << "]\n";
      }
      if (options.mit_torque_biases_nm.has_value()) {
        std::cout << "  MIT static torque biases [N*m]: [";
        for (std::size_t index = 0; index < 6; ++index) {
          if (index != 0) std::cout << ", ";
          std::cout << options.mit_torque_biases_nm->at(index);
        }
        std::cout << "]\n";
      }
      std::cout << "  MIT directional torque biases negative/positive [N*m]: [";
      const auto& negative_biases = mitNegativeDirectionBiases(options);
      const auto& positive_biases = mitPositiveDirectionBiases(options);
      for (std::size_t index = 0; index < 6; ++index) {
        if (index != 0) std::cout << ", ";
        std::cout << negative_biases[index] << "/"
                  << positive_biases[index];
      }
      std::cout << "]\n";
    }
    else if (options.posvel_endpoint_trim)
    {
      std::cout << "  POS_VEL endpoint iterative learning: gain="
                << options.posvel_endpoint_trim_gain
                << " per cycle, limit="
                << options.posvel_endpoint_trim_limit_rad
                << " rad, deadband="
                << options.posvel_endpoint_trim_deadband_rad << " rad\n";
      std::cout << "  POS_VEL trim motors: [";
      for (std::size_t index = 0;
           index < options.posvel_trim_motor_ids.size(); ++index)
      {
        if (index != 0) std::cout << ", ";
        std::cout << "J" << static_cast<int>(
            options.posvel_trim_motor_ids[index]);
      }
      std::cout << "]\n";
      if (options.posvel_start_trim.has_value() ||
          options.posvel_target_trim.has_value())
      {
        std::cout << "  initial POS_VEL endpoint trims loaded from "
                     "commissioning profile\n";
      }
    }

    if (!options.confirm_kinematics_test) {
      runtime.shutdown();
      std::cout << "Preview complete: all J1-J6 remained disabled.\n"
                << "Inspect the plan, support the arm, clear the workspace, "
                   "then rerun with --confirm-kinematics-test.\n";
      return 0;
    }

    const auto profiles = wit::runtime::witArmJointProfiles();
    std::unique_ptr<wit::pinocchio::PinocchioGravityModel> gravity_model;
    std::unique_ptr<wit::control::GravityFeedforwardController> feedforward;
    std::unique_ptr<wit::control::JointImpedanceController>
        impedance_controller;
    const auto gravity_config = wit::runtime::witGravityControllerConfig();
    if (options.kinematics_control_mode == KinematicsControlMode::mit) {
      gravity_model = makeGravityModel(options);
      feedforward =
          std::make_unique<wit::control::GravityFeedforwardController>(
              gravity_config.torque_limits, gravity_config.j4_index);
      impedance_controller = makeMitImpedanceController(
          options, gravity_config.torque_limits);
    }
    std::optional<wit::control::JointImpedanceOutput> initial_impedance;
    if (impedance_controller) {
      const std::vector<double> zeros(6, 0.0);
      initial_impedance = impedance_controller->compute({
          measured_start, armVelocities(prepared), measured_start, zeros,
          zeros, zeros});
    }

    for (std::size_t index = 0; index < 6; ++index) {
      const auto motor_id = static_cast<std::uint8_t>(index + 1);
      if (options.kinematics_control_mode ==
          KinematicsControlMode::position_velocity) {
        runtime.sendPositionVelocity(
            motor_id, measured_start[index],
            jointVelocityLimit(options, index));
      } else {
        wit::core::JointCommand command;
        command.motor_id = motor_id;
        command.mode = wit::core::ControlMode::mit;
        command.position = initial_impedance->target_position[index];
        command.velocity = initial_impedance->target_velocity[index];
        command.kp = initial_impedance->kp[index];
        command.kd = initial_impedance->kd[index];
        command.torque_ff = initial_impedance->torque_ff_nm[index];
        runtime.sendMit(motor_id, command, profiles[index].wire_limits);
      }
    }

    std::ofstream log;
    const auto log_path = openKinematicsLog(options, log);
    std::cout << "Executing " << kinematicsModeName(
        options.kinematics_control_mode) << " outbound-and-return test at "
              << options.rate_hz << " Hz. CSV: " << log_path << '\n';
    std::cout << "No collision checker is active. With --exit-policy home, "
                 "the first Ctrl+C returns J1-J6 to zero; a second Ctrl+C "
                 "disables immediately.\n";

    runtime.activate(filteredEnableOrder(wit::runtime::witArmMotorIds()));
    interrupted.store(false);
    termination_signals.store(0);
    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);
    const auto execution_started = std::chrono::steady_clock::now();
    const auto period = std::chrono::duration<double>(1.0 / options.rate_hz);
    auto next_report = execution_started;
    std::vector<int> last_mit_direction(6, 0);
    std::vector<double> applied_mit_direction_bias_nm(6, 0.0);
    std::vector<double> mit_hold_integral_nm(6, 0.0);
    // Endpoint trim is learned across cycles. Motion phases interpolate the
    // two endpoint trims so neither control mode receives a command step.
    std::vector<double> start_trim =
        options.kinematics_control_mode == KinematicsControlMode::mit
            ? options.mit_start_trim.value_or(std::vector<double>(6, 0.0))
            : options.posvel_start_trim.value_or(
                  std::vector<double>(6, 0.0));
    std::vector<double> target_trim =
        options.kinematics_control_mode == KinematicsControlMode::mit
            ? options.mit_target_trim.value_or(std::vector<double>(6, 0.0))
            : options.posvel_target_trim.value_or(
                  std::vector<double>(6, 0.0));

    auto run_phase = [&](const std::string& phase,
                         const std::vector<double>& from,
                         const std::vector<double>& to,
                         double duration) -> bool {
      const wit::control::MinimumJerkTransition transition(
          from, to, duration);
      const bool trim_enabled = endpoint_trim_enabled;
      const bool at_target_endpoint = trim_enabled &&
          phase.find("target_settle") != std::string::npos;
      const bool at_start_endpoint = trim_enabled &&
          options.cycle_start_joints.has_value() &&
          (phase.find("start_settle") != std::string::npos ||
           phase.find("cycle_start_prepare_settle") != std::string::npos);
      std::vector<double> position_trim(6, 0.0);
      std::vector<double> positive_breakaway_elapsed_s(6, 0.0);
      std::vector<double> positive_breakaway_boost_nm(6, 0.0);
      const auto phase_started = std::chrono::steady_clock::now();
      auto next_cycle = phase_started;
      while (!interrupted.load()) {
        const auto now = std::chrono::steady_clock::now();
        const auto phase_elapsed =
            std::chrono::duration<double>(now - phase_started).count();
        const auto transition_sample = transition.sample(phase_elapsed);
        const auto& target = transition_sample.position;
        const auto& target_velocity = transition_sample.velocity;

        const auto state = runtime.state();
        if (state == wit::runtime::RuntimeState::fault) {
          throw std::runtime_error("kinematics-test fault: " + runtime.fault());
        }
        const auto feedback = runtime.feedbackSnapshot();
        const auto actual = armPositions(feedback);
        const auto actual_velocity = armVelocities(feedback);
        const auto normalized_time = duration > 0.0
            ? std::clamp(phase_elapsed / duration, 0.0, 1.0)
            : 1.0;
        const auto blend = normalized_time * normalized_time * normalized_time *
            (10.0 - 15.0 * normalized_time +
             6.0 * normalized_time * normalized_time);
        const auto interpolate_trim = [&](double from_weight,
                                          double to_weight)
        {
          for (std::size_t index = 0; index < position_trim.size(); ++index)
          {
            position_trim[index] =
                start_trim[index] * from_weight +
                target_trim[index] * to_weight;
          }
        };
        if (at_target_endpoint)
        {
          position_trim = target_trim;
        }
        else if (at_start_endpoint)
        {
          position_trim = start_trim;
        }
        else if (trim_enabled &&
                 phase.find("outbound_to_waypoint") != std::string::npos)
        {
          interpolate_trim(1.0 - 0.5 * blend, 0.5 * blend);
        }
        else if (trim_enabled &&
                 phase.find("outbound_to_target") != std::string::npos)
        {
          interpolate_trim(0.5 * (1.0 - blend), 0.5 * (1.0 + blend));
        }
        else if (trim_enabled &&
                 phase.find("return_to_waypoint") != std::string::npos)
        {
          interpolate_trim(0.5 * blend, 1.0 - 0.5 * blend);
        }
        else if (trim_enabled &&
                 phase.find("return_to_start") != std::string::npos)
        {
          interpolate_trim(0.5 * (1.0 + blend), 0.5 * (1.0 - blend));
        }
        else if (trim_enabled && phase.find("outbound") != std::string::npos)
        {
          interpolate_trim(1.0 - blend, blend);
        }
        else if (trim_enabled && phase.find("return") != std::string::npos)
        {
          interpolate_trim(blend, 1.0 - blend);
        }
        if (options.kinematics_control_mode == KinematicsControlMode::mit &&
            options.mit_endpoint_fine_trim_rate > 0.0 &&
            (at_target_endpoint || at_start_endpoint) &&
            phase_elapsed >= options.mit_endpoint_fine_trim_delay_s)
        {
          auto& learned_trim = at_target_endpoint
              ? target_trim
              : start_trim;
          constexpr double feedback_deadband_rad = 0.0002;
          const auto trim_dt = 1.0 / options.rate_hz;
          for (std::size_t index = 0; index < learned_trim.size(); ++index)
          {
            const auto error = target[index] - actual[index];
            if (std::abs(error) <= feedback_deadband_rad) continue;
            const auto& limits = profiles[index].safety_limits;
            const auto lower_trim = std::max(
                -endpoint_trim_limit_rad,
                limits.position_min - target[index]);
            const auto upper_trim = std::min(
                endpoint_trim_limit_rad,
                limits.position_max - target[index]);
            learned_trim[index] = std::clamp(
                learned_trim[index] +
                    options.mit_endpoint_fine_trim_rate * error * trim_dt,
                lower_trim, upper_trim);
          }
          position_trim = learned_trim;
        }
        if (options.kinematics_control_mode ==
            KinematicsControlMode::position_velocity)
        {
          for (std::size_t index = 0; index < position_trim.size(); ++index)
          {
            if (!posvel_trim_axis(index)) position_trim[index] = 0.0;
          }
        }
        const auto execution_elapsed =
            std::chrono::duration<double>(now - execution_started).count();

        std::vector<double> model_gravity(6, 0.0);
        std::vector<double> torque_ff(6, 0.0);
        std::vector<double> pre_integral_ff(6, 0.0);
        if (options.kinematics_control_mode == KinematicsControlMode::mit) {
          std::vector<double> model_position(
              gravity_model->degreesOfFreedom(), 0.0);
          std::copy(actual.begin(), actual.end(), model_position.begin());
          const auto full_gravity = gravity_model->gravity(model_position);
          std::copy(
              full_gravity.begin(), full_gravity.begin() + 6,
              model_gravity.begin());
          const auto ramp = std::clamp(execution_elapsed / 1.0, 0.0, 1.0);
          auto scales = mitTauScales(options);
          if (options.mit_tau_scales_start.has_value()) {
            double numerator = 0.0;
            double denominator = 0.0;
            for (std::size_t index = 0; index < 6; ++index) {
              const auto delta = plan.target[index] - plan.start[index];
              numerator += (target[index] - plan.start[index]) * delta;
              denominator += delta * delta;
            }
            const auto progress = denominator > 1.0e-12
                ? std::clamp(numerator / denominator, 0.0, 1.0)
                : 0.0;
            for (std::size_t index = 0; index < 6; ++index) {
              scales[index] = options.mit_tau_scales_start->at(index) +
                  (scales[index] -
                   options.mit_tau_scales_start->at(index)) * progress;
            }
          }
          for (auto& scale : scales) scale *= ramp;
          torque_ff = feedforward->compute(
              model_gravity, scales, 0.0, 0.0);
          addMitTorqueBiases(
              options, ramp, gravity_config.torque_limits, torque_ff);
          updateMitDirectionalTorqueBiases(
              options, target_velocity, 1.0 / options.rate_hz,
              gravity_config.torque_limits, last_mit_direction,
              applied_mit_direction_bias_nm, torque_ff);
          pre_integral_ff = torque_ff;
          updateMitHoldIntegral(
              target, actual, target_velocity, actual_velocity,
              1.0 / options.rate_hz,
              gravity_config.torque_limits, mit_hold_integral_nm, torque_ff);
          applyMitPositiveBreakaway(
              target, actual, target_velocity, 1.0 / options.rate_hz,
              positive_breakaway_elapsed_s, positive_breakaway_boost_nm,
              gravity_config.torque_limits, torque_ff);
        }

        auto command_position = target;
        for (std::size_t index = 0; index < command_position.size(); ++index)
        {
          command_position[index] += position_trim[index];
        }
        std::optional<wit::control::JointImpedanceOutput> impedance_output;
        auto command_torque_ff = torque_ff;
        if (impedance_controller) {
          impedance_output = impedance_controller->compute({
              actual, actual_velocity, command_position, target_velocity,
              torque_ff, std::vector<double>(6, 0.0)});
          command_torque_ff = impedance_output->torque_ff_nm;
        }
        for (std::size_t index = 0; index < 6; ++index) {
          const auto motor_id = static_cast<std::uint8_t>(index + 1);
          if (options.kinematics_control_mode ==
              KinematicsControlMode::position_velocity) {
            runtime.sendPositionVelocity(
                motor_id, command_position[index],
                jointVelocityLimit(options, index));
          } else {
            wit::core::JointCommand command;
            command.motor_id = motor_id;
            command.mode = wit::core::ControlMode::mit;
            command.position = impedance_output->target_position[index];
            command.velocity = impedance_output->target_velocity[index];
            command.kp = impedance_output->kp[index];
            command.kd = impedance_output->kd[index];
            command.torque_ff = command_torque_ff[index];
            runtime.sendMit(motor_id, command, profiles[index].wire_limits);
          }
        }
        runtime.heartbeat(now);
        const auto actual_pose = kinematics.forward(actual);
        appendKinematicsLog(
            log, execution_elapsed, phase, target, command_position,
            feedback, actual_pose,
            model_gravity, pre_integral_ff, mit_hold_integral_nm,
            command_torque_ff,
            gravity_config.torque_limits);
        if (now >= next_report) {
          std::cout << "t=" << std::fixed << std::setprecision(3)
                    << execution_elapsed << "s phase=" << phase
                    << std::setprecision(6) << " max|qerr|="
                    << maximumPositionError(target, actual) << " rad XYZ=["
                    << actual_pose.translation[0] << ","
                    << actual_pose.translation[1] << ","
                    << actual_pose.translation[2] << "]\n";
          log.flush();
          next_report = now + std::chrono::milliseconds(500);
        }
        if (phase_elapsed >= duration) return true;
        next_cycle += std::chrono::duration_cast<
            std::chrono::steady_clock::duration>(period);
        std::this_thread::sleep_until(next_cycle);
      }
      return false;
    };

    // Learn a bounded command offset once per completed endpoint. Keeping the
    // offset fixed during settling avoids chasing encoder quantization and
    // static-friction transitions at the 200 Hz command rate.
    auto learn_endpoint_trim = [&](std::vector<double>& learned_trim,
                                   const std::vector<double>& expected,
                                   const std::vector<double>& actual)
    {
      if (!endpoint_trim_enabled) return;
      for (std::size_t index = 0; index < learned_trim.size(); ++index)
      {
        if (options.kinematics_control_mode ==
                KinematicsControlMode::position_velocity &&
            !posvel_trim_axis(index))
        {
          continue;
        }
        const auto& limits = profiles[index].safety_limits;
        const auto error = expected[index] - actual[index];
        if (options.kinematics_control_mode ==
                KinematicsControlMode::position_velocity &&
            std::abs(error) <= options.posvel_endpoint_trim_deadband_rad)
        {
          continue;
        }
        const auto lower_trim = std::max(
            -endpoint_trim_limit_rad,
            limits.position_min - expected[index]);
        const auto upper_trim = std::min(
            endpoint_trim_limit_rad,
            limits.position_max - expected[index]);
        learned_trim[index] = std::clamp(
            learned_trim[index] + endpoint_trim_gain * error,
            lower_trim, upper_trim);
      }
    };

    bool complete = run_phase(
        "startup_hold", measured_start, measured_start, 1.0);
    if (complete && prepare_cycle_start) {
      complete = run_phase(
          "approach_cycle_start", measured_start, plan.start,
          options.move_duration_s);
      complete = complete && run_phase(
          "cycle_start_prepare_settle", plan.start, plan.start,
          options.settle_s);
      // Do not learn A from the initial zero->A approach. Its friction and
      // cable direction differ from the repeated B->A return being tuned.
    }
    EndpointAccuracy target_accuracy;
    EndpointAccuracy return_accuracy;
    std::vector<std::vector<double>> target_samples;
    std::vector<std::vector<double>> start_samples;
    bool all_endpoints_passed = true;
    bool final_target_passed = false;
    bool final_start_passed = false;
    for (int cycle = 1;
         complete && cycle <= options.repeat_cycles; ++cycle) {
      const auto prefix = "cycle_" + std::to_string(cycle) + "_";
      if (options.cycle_waypoint_joints.has_value())
      {
        complete = run_phase(
            prefix + "outbound_to_waypoint", plan.start,
            *options.cycle_waypoint_joints, options.move_duration_s);
        complete = complete && run_phase(
            prefix + "outbound_to_target", *options.cycle_waypoint_joints,
            plan.target, options.move_duration_s);
      }
      else
      {
        complete = run_phase(
            prefix + "outbound", plan.start, plan.target,
            options.move_duration_s);
      }
      complete = complete && run_phase(
          prefix + "target_settle", plan.target, plan.target,
          options.settle_s);
      if (complete) {
        const auto feedback = runtime.feedbackSnapshot();
        const auto actual = armPositions(feedback);
        target_samples.push_back(actual);
        target_accuracy = measureEndpoint(
            kinematics, plan.target, plan.target_pose, feedback);
        const auto label = "Cycle " + std::to_string(cycle) +
                           " target acceptance";
        printEndpointAccuracy(label.c_str(), target_accuracy);
        all_endpoints_passed =
            all_endpoints_passed && endpointPassed(target_accuracy);
        final_target_passed = endpointPassed(target_accuracy);
        learn_endpoint_trim(target_trim, plan.target, actual);
        if (endpoint_trim_enabled)
        {
          std::cout << "  next-cycle target trim [rad]: [";
          for (std::size_t index = 0; index < target_trim.size(); ++index)
          {
            if (index != 0) std::cout << ", ";
            std::cout << target_trim[index];
          }
          std::cout << "]\n";
        }
      }
      if (complete && options.cycle_waypoint_joints.has_value())
      {
        complete = run_phase(
            prefix + "return_to_waypoint", plan.target,
            *options.cycle_waypoint_joints, options.move_duration_s);
        complete = complete && run_phase(
            prefix + "return_to_start", *options.cycle_waypoint_joints,
            plan.start, options.move_duration_s);
      }
      else if (complete)
      {
        complete = run_phase(
            prefix + "return", plan.target, plan.start,
            options.move_duration_s);
      }
      complete = complete && run_phase(
          prefix + "start_settle", plan.start, plan.start,
          options.settle_s);
      if (complete) {
        const auto feedback = runtime.feedbackSnapshot();
        const auto actual = armPositions(feedback);
        start_samples.push_back(actual);
        return_accuracy = measureEndpoint(
            kinematics, plan.start, plan.start_pose, feedback);
        const auto label = "Cycle " + std::to_string(cycle) +
                           " zero acceptance";
        printEndpointAccuracy(label.c_str(), return_accuracy);
        all_endpoints_passed =
            all_endpoints_passed && endpointPassed(return_accuracy);
        final_start_passed = endpointPassed(return_accuracy);
        learn_endpoint_trim(start_trim, plan.start, actual);
        if (endpoint_trim_enabled)
        {
          std::cout << "  next-cycle start trim [rad]: [";
          for (std::size_t index = 0; index < start_trim.size(); ++index)
          {
            if (index != 0) std::cout << ", ";
            std::cout << start_trim[index];
          }
          std::cout << "]\n";
        }
      }
    }

    if (!complete && options.exit_policy == ExitPolicy::return_home &&
        termination_signals.load() == 1 &&
        runtime.state() == wit::runtime::RuntimeState::active) {
      try {
        interrupted.store(false);
        wit::runtime::ReturnHomeOptions exit_options;
        exit_options.motor_ids = wit::runtime::witArmMotorIds();
        exit_options.home_positions.assign(6, 0.0);
        exit_options.velocity_limits_rad_s.assign(
            6, options.safe_home_velocity_limit_rad_s);
        exit_options.update_rate_hz = options.rate_hz;
        exit_options.disable_after = true;
        const auto result =
            wit::runtime::ControlledExitExecutor(runtime).returnHome(
                exit_options,
                [] { return termination_signals.load() >= 2; });
        std::cout << (result.aborted
            ? "Second Ctrl+C: safe-home aborted; J1-J6 disabled.\n"
            : "Interrupted test returned J1-J6 to zero and disabled.\n");
      } catch (const std::exception& error) {
        std::cerr << "Interrupted-test safe-home failed: " << error.what()
                  << "; disabling J1-J6.\n";
      }
    }
    if (complete && options.exit_policy == ExitPolicy::return_home &&
        runtime.state() == wit::runtime::RuntimeState::active)
    {
      wit::runtime::ReturnHomeOptions exit_options;
      exit_options.motor_ids = wit::runtime::witArmMotorIds();
      exit_options.home_positions.assign(6, 0.0);
      exit_options.velocity_limits_rad_s.assign(
          6, options.safe_home_velocity_limit_rad_s);
      exit_options.update_rate_hz = options.rate_hz;
      exit_options.disable_after = true;
      const auto result =
          wit::runtime::ControlledExitExecutor(runtime).returnHome(
              exit_options,
              [] { return termination_signals.load() >= 2; });
      std::cout << (result.aborted
          ? "Final safe-home aborted; J1-J6 disabled.\n"
          : "Final safe-home returned J1-J6 to zero and disabled.\n");
    }
    runtime.shutdown();
    log.flush();
    if (!complete) {
      std::cout << "Kinematics test interrupted; J1-J6 were disabled.\n"
                << "CSV saved: " << log_path << '\n';
      return 130;
    }
    const auto metrics = runtime.loopMetrics();
    printJointRepeatability("IK target", plan.target, target_samples);
    printJointRepeatability("Joint zero", plan.start, start_samples);
    const bool endpoint_acceptance = endpoint_trim_enabled
        ? (final_target_passed && final_start_passed)
        : all_endpoints_passed;
    const bool accuracy_passed = endpoint_acceptance &&
        static_cast<int>(target_samples.size()) == options.repeat_cycles &&
        static_cast<int>(start_samples.size()) == options.repeat_cycles;
    std::cout << "Kinematics lifecycle completed and J1-J6 were disabled.\n"
              << "measured_rate_hz=" << std::fixed << std::setprecision(3)
              << metrics.measured_rate_hz
              << " deadline_misses=" << metrics.deadline_misses << '\n'
              << "CSV saved: " << log_path << '\n'
              << "Precision acceptance: "
              << (accuracy_passed ? "PASS" : "FAIL") << '\n';
    return accuracy_passed ? 0 : 2;
  } catch (...) {
    runtime.shutdown();
    throw;
  }
}

std::vector<double> parseConsoleNumbers(
    std::istringstream& input, const std::string& first_value = {}) {
  std::vector<double> values;
  if (!first_value.empty()) {
    std::size_t consumed = 0;
    const auto value = std::stod(first_value, &consumed);
    if (consumed != first_value.size() || !std::isfinite(value)) {
      throw std::invalid_argument("invalid numeric value: " + first_value);
    }
    values.push_back(value);
  }
  double value = 0.0;
  while (input >> value) {
    if (!std::isfinite(value)) {
      throw std::invalid_argument("all target values must be finite");
    }
    values.push_back(value);
  }
  if (!input.eof()) {
    throw std::invalid_argument("target contains a non-numeric value");
  }
  return values;
}

enum class ConsoleMotionKind
{
  move_joint,
  move_linear
};

struct ConsoleMotionRequest
{
  Options options;
  ConsoleMotionKind motion_kind{ConsoleMotionKind::move_joint};
  std::optional<double> acceleration_limit_rad_s2{};
  std::optional<double> tcp_velocity_limit_m_s{};
};

double jointTransitionTcpSpeed(
    wit::control::IKinematicsModel& kinematics,
    const std::vector<double>& start, const std::vector<double>& target,
    double duration_s)
{
  const wit::control::MinimumJerkTransition transition(start, target, duration_s);
  double peak_speed = 0.0;
  constexpr int intervals = 100;
  for (int sample = 0; sample <= intervals; ++sample)
  {
    const auto state = transition.sample(duration_s * sample / intervals);
    const auto jacobian = kinematics.jacobian(state.position);
    std::array<double, 3> velocity{};
    for (std::size_t row = 0; row < velocity.size(); ++row)
    {
      for (std::size_t axis = 0; axis < state.velocity.size(); ++axis)
      {
        velocity[row] += jacobian.at(row, axis) * state.velocity[axis];
      }
    }
    peak_speed = std::max(peak_speed, std::hypot(velocity[0], velocity[1], velocity[2]));
  }
  return peak_speed;
}

class SampledJointTransition final
{
 public:
  SampledJointTransition(
      std::vector<std::vector<double>> positions,
      double duration_s)
      : positions_(std::move(positions)), duration_s_(duration_s)
  {
    if (positions_.size() < 2 || !std::isfinite(duration_s_) ||
        duration_s_ <= 0.0)
    {
      throw std::invalid_argument("sampled joint transition is invalid");
    }
  }

  double duration() const noexcept
  {
    return duration_s_;
  }

  const std::vector<double>& target() const
  {
    return positions_.back();
  }

  std::size_t sampleCount() const noexcept
  {
    return positions_.size();
  }

  wit::control::JointTransitionSample sample(double elapsed_s) const
  {
    const auto phase = std::clamp(elapsed_s / duration_s_, 0.0, 1.0);
    const auto coordinate = phase * static_cast<double>(positions_.size() - 1);
    const auto left = std::min(
        static_cast<std::size_t>(coordinate), positions_.size() - 2);
    const auto right = left + 1;
    const auto blend = coordinate - static_cast<double>(left);
    wit::control::JointTransitionSample result;
    result.position.resize(positions_.front().size());
    result.velocity.resize(positions_.front().size());
    const auto sample_rate =
        static_cast<double>(positions_.size() - 1) / duration_s_;
    for (std::size_t axis = 0; axis < result.position.size(); ++axis)
    {
      const auto delta = positions_[right][axis] - positions_[left][axis];
      result.position[axis] =
          positions_[left][axis] + blend * delta;
      result.velocity[axis] = elapsed_s >= duration_s_
          ? 0.0
          : delta * sample_rate;
    }
    result.complete = elapsed_s >= duration_s_;
    return result;
  }

 private:
  std::vector<std::vector<double>> positions_;
  double duration_s_{};
};

SampledJointTransition makeCartesianJointTransition(
    const Options& options,
    wit::pinocchio::PinocchioKinematicsModel& kinematics,
    const std::vector<double>& start,
    const wit::control::CartesianPose& target_pose)
{
  const auto start_pose = kinematics.forward(start);
  const wit::control::CartesianLinearTransition distance_probe(
      start_pose, target_pose, 1.0);
  auto duration = std::max({
      options.move_duration_s,
      1.875 * distance_probe.translationDistance() /
          options.movel_linear_speed_m_s,
      1.875 * distance_probe.rotationDistance() /
          options.movel_angular_speed_rad_s});

  // Pre-plan all Cartesian samples before asking for execution approval.
  // The 200 Hz motor loop then only interpolates a validated joint path and
  // never performs an unpredictable IK solve in the real-time cycle.
  const auto sample_count = static_cast<std::size_t>(
      std::max(2.0, std::ceil(duration * options.rate_hz) + 1.0));
  const wit::control::CartesianLinearTransition cartesian(
      start_pose, target_pose, duration);
  std::vector<std::vector<double>> positions;
  positions.reserve(sample_count);
  positions.push_back(start);
  auto seed = start;
  const auto& profiles = wit::runtime::witAllJointProfiles();
  for (std::size_t sample_index = 1;
       sample_index < sample_count; ++sample_index)
  {
    const auto elapsed = duration * static_cast<double>(sample_index) /
        static_cast<double>(sample_count - 1);
    const auto cartesian_sample = cartesian.sample(elapsed);
    const auto ik = kinematics.solvePose(
        seed, cartesian_sample.pose, 100, 1.0e-6, 1.0e-6, 0.5);
    if (!ik.success)
    {
      throw std::runtime_error(
          "MoveL IK failed at sample " + std::to_string(sample_index) +
          "/" + std::to_string(sample_count - 1));
    }
    for (std::size_t axis = 0; axis < ik.position.size(); ++axis)
    {
      const auto& limits = profiles.at(axis).safety_limits;
      if (ik.position[axis] < limits.position_min ||
          ik.position[axis] > limits.position_max)
      {
        throw std::runtime_error(
            "MoveL sample exceeds J" + std::to_string(axis + 1) +
            " joint limit");
      }
      if (std::abs(ik.position[axis] - seed[axis]) > 0.10)
      {
        throw std::runtime_error(
            "MoveL IK branch jump detected at J" +
            std::to_string(axis + 1));
      }
    }
    positions.push_back(ik.position);
    seed = ik.position;
  }

  // Slow the complete path uniformly if continuous IK reveals a joint-speed
  // requirement above the configured motor limit. Geometry is unchanged.
  auto velocity_limits = jointVelocityLimits(options);
  if (options.kinematics_control_mode ==
          KinematicsControlMode::position_velocity &&
      options.posvel_max_velocity_rad_s.has_value())
  {
    for (std::size_t axis = 0; axis < velocity_limits.size(); ++axis)
    {
      velocity_limits[axis] = std::min(
          velocity_limits[axis],
          options.posvel_max_velocity_rad_s->at(axis));
    }
  }
  auto speed_scale = 1.0;
  const auto nominal_rate =
      static_cast<double>(sample_count - 1) / duration;
  for (std::size_t sample_index = 1;
       sample_index < positions.size(); ++sample_index)
  {
    for (std::size_t axis = 0; axis < positions[sample_index].size(); ++axis)
    {
      const auto speed = std::abs(
          positions[sample_index][axis] -
          positions[sample_index - 1][axis]) * nominal_rate;
      speed_scale = std::max(speed_scale, speed / velocity_limits[axis]);
    }
  }
  duration *= speed_scale;
  return SampledJointTransition(std::move(positions), duration);
}

ConsoleMotionRequest consoleTargetRequest(
    const Options& base, const std::string& line) {
  constexpr double degrees_to_radians =
      0.01745329251994329576923690768489;
  Options target = base;
  ConsoleMotionRequest request{target, ConsoleMotionKind::move_joint};
  target.joint_target.reset();
  target.joint_delta.reset();
  target.target_xyz.reset();
  target.target_rpy.reset();
  target.relative_xyz_explicit = false;

  if (base.console_two_point_target) {
    if (line == "1") {
      target.joint_target = std::vector<double>(6, 0.0);
    } else if (line == "2") {
      target.joint_target = *base.console_two_point_target;
    } else {
      throw std::invalid_argument("请输入 1（原点）或 2（示教点）。");
    }
    request.options = std::move(target);
    return request;
  }

  std::istringstream input(line);
  std::string command;
  input >> command;
  if (command.empty()) {
    throw std::invalid_argument("empty command");
  }

  std::vector<double> values;
  if (command == "j" || command == "joint" || command == "movej") {
    values = parseConsoleNumbers(input);
    if (values.size() != 6) {
      throw std::invalid_argument(
          "joint command requires 6 joint angles in degrees");
    }
    for (auto& value : values) value *= degrees_to_radians;
    target.joint_target = std::move(values);
    request.options = std::move(target);
    return request;
  }
  const bool limited_joint_move = command == "jr-limited";
  if (command == "jr" || command == "joint-rad" || command == "movejr" || limited_joint_move) {
    values = parseConsoleNumbers(input);
    if (limited_joint_move)
    {
      if (values.size() != 9 ||
          values[0] <= 0.0 || values[1] <= 0.0 || values[2] <= 0.0)
      {
        throw std::invalid_argument(
            "jr-limited requires positive joint speed, joint acceleration, TCP speed, and six joint radians");
      }
      auto limits = jointVelocityLimits(base);
      for (auto& limit : limits)
      {
        limit = std::min(limit, values[0]);
      }
      target.joint_velocity_limits_rad_s = std::move(limits);
      request.acceleration_limit_rad_s2 = values[1];
      request.tcp_velocity_limit_m_s = values[2];
      values.erase(values.begin(), values.begin() + 3);
    }
    if (values.size() != 6) {
      throw std::invalid_argument(
          "joint-rad command requires 6 joint angles in radians");
    }
    target.joint_target = std::move(values);
    request.options = std::move(target);
    return request;
  }
  const bool linear_jog = command == "jog";
  if (command == "d" || command == "delta" || linear_jog) {
    if (linear_jog)
    {
      std::string axis;
      input >> axis;
      values = parseConsoleNumbers(input);
      if (values.size() != 1 ||
          (axis != "x" && axis != "y" && axis != "z"))
      {
        throw std::invalid_argument(
            "jog requires x|y|z and one distance in metres");
      }
      const auto distance = values.front();
      values = {0.0, 0.0, 0.0};
      values[axis == "x" ? 0 : axis == "y" ? 1 : 2] = distance;
      request.motion_kind = ConsoleMotionKind::move_linear;
    }
    else
    {
      values = parseConsoleNumbers(input);
    }
    if (values.size() != 3) {
      throw std::invalid_argument("delta command requires dx dy dz in metres");
    }
    const auto distance = std::sqrt(
        values[0] * values[0] + values[1] * values[1] +
        values[2] * values[2]);
    if (distance <= 0.0 || distance > 0.020) {
      throw std::invalid_argument(
          "delta XYZ distance must be in (0, 0.020] metres");
    }
    target.dx_m = values[0];
    target.dy_m = values[1];
    target.dz_m = values[2];
    target.relative_xyz_explicit = true;
    request.options = std::move(target);
    return request;
  }

  const bool explicit_movel = command == "movel" || command == "ml";
  if (command == "p" || command == "pose" || explicit_movel) {
    values = parseConsoleNumbers(input);
    if (explicit_movel)
    {
      request.motion_kind = ConsoleMotionKind::move_linear;
    }
  } else {
    // Three bare values are XYZ. Six bare values are J1..J6 in degrees.
    // A six-value Cartesian pose must use the explicit p/pose prefix.
    values = parseConsoleNumbers(input, command);
    if (values.size() == 6) {
      for (auto& value : values) value *= degrees_to_radians;
      target.joint_target = std::move(values);
      request.options = std::move(target);
      return request;
    }
  }
  if (values.size() != 3 && values.size() != 6) {
    if (values.size() == 7) {
      throw std::invalid_argument(
          "FK/IK accepts J1..J6 only; J7 is the gripper. "
          "Enter six joint angles, or add separate gripper control later");
    }
    throw std::invalid_argument(
        "pose requires x y z or x y z roll pitch yaw; RPY is in degrees");
  }
  target.target_xyz = std::array<double, 3>{
      values[0], values[1], values[2]};
  if (values.size() == 6) {
    target.target_rpy = std::array<double, 3>{
        values[3] * degrees_to_radians,
        values[4] * degrees_to_radians,
        values[5] * degrees_to_radians};
  }
  request.options = std::move(target);
  return request;
}

void printKinematicsConsoleHelp(const Options& options) {
  if (options.console_two_point_target) {
    std::cout
        << "\nPOS_VEL 两点测试\n"
        << "  1      运动到关节原点并保持\n"
        << "  2      运动到示教点并保持\n"
        << "  state  查看当前关节和 TCP\n"
        << "  q      "
        << (options.safe_home_on_console_exit ? "回零后失能" : "失能")
        << "并退出\n"
        << "  stop   立即失能并退出\n\n";
    return;
  }
  std::cout
      << "\n运动命令（输入后校验并执行）\n"
      << "  movej J1 J2 J3 J4 J5 J6     关节目标（°），也可直接输入六个数\n"
      << "  jr J1 J2 J3 J4 J5 J6        关节目标（rad）\n"
      << "  jr-limited v a tcp J1..J6   关节速度、加速度和 TCP 速度上限（rad/s、rad/s²、m/s）\n"
      << "  p x y z [roll pitch yaw]    IK 点到点（m、°），省略姿态则保持当前姿态\n"
      << "  movel x y z [roll pitch yaw] TCP 直线（m、°）\n"
      << "  jog x|y|z 距离 / d dx dy dz 基座坐标点动 / 相对 IK（m，每步 ≤20 mm）\n"
      << "  g 位置 / grasp [soft|standard]  J7 夹爪位置（rad）/ 接触闭合\n"
      << "  state / help                查看当前关节和 TCP / 显示帮助\n"
      << "  home / z / q                 回零保持 / 返回上层 / 退出\n"
      << "  stop                        立即失能并退出\n\n";
}

void printConsolePose(const char* label, const KinematicsPlan& plan) {
  constexpr double degrees_per_radian = 180.0 / 3.14159265358979323846;
  const auto rpy = rotationRpy(plan.target_pose.rotation);
  std::cout << std::fixed << std::setprecision(2) << label << " J1–J6 [°]:";
  for (const auto angle : plan.target) {
    std::cout << ' ' << angle * degrees_per_radian;
  }
  const auto& xyz = plan.target_pose.translation;
  std::cout << "\n  TCP XYZ [m]: " << std::setprecision(4) << xyz[0] << ' '
            << xyz[1] << ' ' << xyz[2] << " | RPY [°]: "
            << std::setprecision(2) << rpy[0] * degrees_per_radian << ' '
            << rpy[1] * degrees_per_radian << ' '
            << rpy[2] * degrees_per_radian << '\n';
}

int runKinematicsConsole(const Options& options) {
  wit::runtime::RuntimeCore runtime(
      hardwareRuntimeConfig(options.rate_hz, options.use_simulator),
      openHardware(options));
  std::atomic_bool keep_heartbeat{false};
  std::thread heartbeat_thread;
  std::unique_ptr<wit::runtime::WitdService> read_only_service;
  std::unique_ptr<wit::runtime::LocalRpcServer> read_only_server;
  std::exception_ptr read_only_rpc_error;
  std::atomic_bool read_only_rpc_failed{false};
  std::atomic_bool stop_read_only_rpc{false};
  std::thread read_only_rpc_thread;
  // The arm trajectory still controls J1--J6 only, but J7 is configured and
  // probed here so a grasp workflow can command the gripper through the same
  // hardware-owning runtime instead of opening a second serial connection.
  configureProfiles(runtime, true);
  runtime.start();
  try {
    const std::vector<std::uint8_t> console_motor_ids{1, 2, 3, 4, 5, 6, 7};
    const auto prepared = runtime.probeDisabledFeedback(
        console_motor_ids,
        std::chrono::milliseconds(options.probe_timeout_ms));
    const auto initial = armPositions(prepared);
    const auto initial_gripper = prepared.at(7).motion.position;
    wit::pinocchio::PinocchioKinematicsModel kinematics(
        options.urdf_path, "tcp_link", 6);
    const auto initial_pose = kinematics.forward(initial);
    if (options.console_verbose) {
      std::cout << std::fixed << std::setprecision(6)
                << "WIT interactive kinematics console\n"
                << "  mode=" << kinematicsModeName(options.kinematics_control_mode)
                << " rate=" << options.rate_hz << " Hz\n"
                << "  current XYZ [m]=[" << initial_pose.translation[0] << ", "
                << initial_pose.translation[1] << ", "
                << initial_pose.translation[2] << "]\n";
    }
    if (options.console_verbose && options.posvel_cartesian_trim)
    {
      std::cout
          << "  POS_VEL continuous tracking compensation: "
          << options.posvel_cartesian_trim_rate_hz << " Hz, gain="
          << options.posvel_cartesian_trim_gain << ", step<="
          << options.posvel_cartesian_trim_step_rad << " rad, total<="
          << options.posvel_cartesian_trim_limit_rad << " rad, deadband="
          << options.posvel_cartesian_trim_deadband_rad << " rad, delay="
          << options.posvel_cartesian_trim_delay_s << " s, settle speed<="
          << options.posvel_cartesian_trim_settle_velocity_limit_rad_s
          << " rad/s\n";
      std::cout << "  compensated motors: [";
      for (std::size_t index = 0;
           index < options.posvel_cartesian_trim_motor_ids.size(); ++index)
      {
        if (index != 0) std::cout << ", ";
        std::cout << "J" << static_cast<int>(
            options.posvel_cartesian_trim_motor_ids[index]);
      }
      std::cout << "]\n";
    }
    if (!options.confirm_kinematics_console) {
      runtime.shutdown();
      std::cout
          << "Read-only startup check complete; all J1-J6 remained disabled.\n"
          << "Use the commissioning launcher and explicitly confirm the "
             "real-arm session before enabling.\n";
      return 0;
    }

    if (options.read_only_rpc) {
      if (options.rpc_port < 1 || options.rpc_port > 65535) {
        throw std::invalid_argument("rpc-port must be in range 1..65535");
      }
      read_only_service = std::make_unique<wit::runtime::WitdService>(
          runtime, options.instance_id);
      read_only_server = std::make_unique<wit::runtime::LocalRpcServer>(
          options.rpc_host, static_cast<std::uint16_t>(options.rpc_port));
    }

    const auto profiles = wit::runtime::witArmJointProfiles();
    std::unique_ptr<wit::pinocchio::PinocchioGravityModel> gravity_model;
    std::unique_ptr<wit::control::GravityFeedforwardController> feedforward;
    std::unique_ptr<wit::control::PosVelGravityFeedforward>
        posvel_gravity_feedforward;
    std::unique_ptr<wit::control::JointImpedanceController>
        impedance_controller;
    const auto gravity_config = wit::runtime::witGravityControllerConfig();
    const auto& posvel_profile =
        wit::runtime::witPosVelCompensationProfile();
    const bool posvel_gravity_feedforward_enabled =
        options.kinematics_control_mode ==
            KinematicsControlMode::position_velocity &&
        std::any_of(
            posvel_profile.gravity_compliance_rad_per_nm.begin(),
            posvel_profile.gravity_compliance_rad_per_nm.end(),
            [](double value) { return value > 0.0; });
    if (options.kinematics_control_mode == KinematicsControlMode::mit ||
        posvel_gravity_feedforward_enabled) {
      gravity_model = makeGravityModel(options);
    }
    if (options.kinematics_control_mode == KinematicsControlMode::mit) {
      feedforward =
          std::make_unique<wit::control::GravityFeedforwardController>(
              gravity_config.torque_limits, gravity_config.j4_index);
      impedance_controller = makeMitImpedanceController(
          options, gravity_config.torque_limits);
    }
    if (posvel_gravity_feedforward_enabled)
    {
      posvel_gravity_feedforward =
          std::make_unique<wit::control::PosVelGravityFeedforward>(
              wit::control::PosVelGravityFeedforwardConfig{
                  posvel_profile.gravity_compliance_rad_per_nm,
                  posvel_profile.gravity_maximum_offset_rad});
      if (options.console_verbose) {
        std::cout
            << "  POS_VEL Pinocchio gravity position feed-forward enabled\n";
      }
    }
    if (options.console_verbose && options.kinematics_control_mode ==
            KinematicsControlMode::position_velocity &&
        posvel_profile.endpoint_vertical_guard_enabled)
    {
      std::cout
          << "  POS_VEL endpoint vertical guard enabled: clearance="
          << posvel_profile.endpoint_vertical_guard_clearance_m * 1000.0
          << " mm, prediction_horizon="
          << posvel_profile.endpoint_vertical_guard_prediction_horizon_s *
                 1000.0
          << " ms\n";
    }

    std::optional<wit::control::JointImpedanceOutput> initial_impedance;
    if (impedance_controller) {
      const std::vector<double> zeros(6, 0.0);
      initial_impedance = impedance_controller->compute({
          initial, armVelocities(prepared), initial, zeros, zeros, zeros});
    }

    for (std::size_t index = 0; index < 6; ++index) {
      const auto motor_id = static_cast<std::uint8_t>(index + 1);
      if (options.kinematics_control_mode ==
          KinematicsControlMode::position_velocity) {
        runtime.sendPositionVelocity(
            motor_id, initial[index], jointVelocityLimit(options, index));
      } else {
        wit::core::JointCommand command;
        command.motor_id = motor_id;
        command.mode = wit::core::ControlMode::mit;
        command.position = initial_impedance->target_position[index];
        command.velocity = initial_impedance->target_velocity[index];
        command.kp = initial_impedance->kp[index];
        command.kd = initial_impedance->kd[index];
        command.torque_ff = initial_impedance->torque_ff_nm[index];
        runtime.sendMit(motor_id, command, profiles[index].wire_limits);
      }
    }
    // Panthera J7 is used well below its 1 rad/s motor limit here.  The old
    // 0.15 rad/s cap spent 6--8 s merely opening/releasing the gripper and
    // dominated a short pick cycle.
    constexpr double gripper_velocity_limit_rad_s = 0.40;
    if (options.backend == "high_torque" &&
        options.kinematics_control_mode == KinematicsControlMode::mit)
    {
      // One Panthera CAN-FD port cannot contain mixed MIT/POS_VEL commands.
      // Preload J7 in the same MIT mode as J1--J6 before it is enabled, so a
      // later gripper activation cannot introduce either a position step or
      // a mixed-mode packet.
      wit::core::JointCommand command;
      command.motor_id = 7;
      command.mode = wit::core::ControlMode::mit;
      command.position = initial_gripper;
      command.velocity = 0.0;
      command.kp = 6.0;
      command.kd = 0.50;
      command.torque_ff = 0.0;
      runtime.sendMit(
          7, command,
          wit::runtime::witAllJointProfiles().back().wire_limits);
    }
    else
    {
      runtime.sendPositionVelocity(
          7, initial_gripper, gripper_velocity_limit_rad_s);
    }

    std::ofstream log;
    const auto log_path = openKinematicsLog(options, log);
    interrupted.store(false);
    termination_signals.store(0);
    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);
    if (read_only_server) {
      read_only_rpc_thread = std::thread([&] {
        try {
          read_only_server->serve(
              [&](std::uint64_t client_id, const std::string& request) {
                if (request != "HELLO" && request != "SNAPSHOT" &&
                    request != "TELEMETRY") {
                  return std::string(
                      "{\"ok\":false,\"error\":"
                      "\"kinematics RPC permits only HELLO, SNAPSHOT and TELEMETRY\"}");
                }
                return read_only_service->handle(client_id, request);
              },
              [&](std::uint64_t client_id) {
                read_only_service->clientDisconnected(client_id);
              },
              stop_read_only_rpc);
        } catch (...) {
          read_only_rpc_error = std::current_exception();
          read_only_rpc_failed.store(true);
          interrupted.store(true);
        }
      });
      if (options.console_verbose) {
        std::cout << "Kinematics read-only RPC listening on "
                  << options.rpc_host << ':' << options.rpc_port << '\n';
      }
    }
    keep_heartbeat.store(true);
    heartbeat_thread = std::thread([&]()
    {
      // A first Ctrl+C requests safe-home, so heartbeat must continue until
      // the main thread completes that transition or explicitly shuts down.
      while (keep_heartbeat.load())
      {
        if (runtime.state() == wit::runtime::RuntimeState::fault)
        {
          std::cerr << "\nWIT runtime fault: " << runtime.fault()
                    << "\nPress Enter to finish shutdown.\n";
          interrupted.store(true);
          break;
        }
        runtime.heartbeat();
        std::this_thread::sleep_for(std::chrono::milliseconds(40));
      }
    });

    runtime.activate(filteredEnableOrder(wit::runtime::witArmMotorIds()));
    const auto execution_started = std::chrono::steady_clock::now();
    const auto period = std::chrono::duration<double>(1.0 / options.rate_hz);
    auto next_log_flush = execution_started;
    std::vector<int> last_mit_direction(6, 0);
    std::vector<double> applied_mit_direction_bias_nm(6, 0.0);
    std::vector<double> mit_hold_integral_nm(6, 0.0);

    std::vector<double> lower_position_limits;
    std::vector<double> upper_position_limits;
    lower_position_limits.reserve(profiles.size());
    upper_position_limits.reserve(profiles.size());
    for (const auto& profile : profiles)
    {
      lower_position_limits.push_back(profile.safety_limits.position_min);
      upper_position_limits.push_back(profile.safety_limits.position_max);
    }

    // The compensator is deliberately kept outside run_phase. One command
    // therefore uses the same bounded correction state during both its
    // moving and settling phases, avoiding a second visible correction step
    // after the nominal trajectory has stopped.
    std::vector<bool> tracking_compensation_enabled_axes(6, false);
    for (const auto motor_id : options.posvel_cartesian_trim_motor_ids)
    {
      tracking_compensation_enabled_axes[
          static_cast<std::size_t>(motor_id - 1)] = true;
    }
    wit::control::CartesianEndpointTrim tracking_compensation(
        {options.posvel_cartesian_trim_gain,
         options.posvel_cartesian_trim_step_rad,
         options.posvel_cartesian_trim_limit_rad,
         options.posvel_cartesian_trim_deadband_rad,
         tracking_compensation_enabled_axes,
         options.posvel_cartesian_trim_deadbands_rad.value_or(
             std::vector<double>{})});
    tracking_compensation.reset(6);

    // Direction-dependent position lead for the standalone trajectory
    // console.  The resident streamed controller already consumes the same
    // generated profile; keeping this state here gives grasp/commissioning
    // motion the same load-tracking behaviour without duplicating constants.
    std::vector<double> filtered_posvel_target_velocity(6, 0.0);

    // Set only while a Panthera MIT gripper command is being executed.  The
    // arm hold and J7 minimum-jerk target are then emitted in the same 200 Hz
    // control loop, keeping every motor in the CAN packet in MIT mode.
    std::optional<std::array<double, 2>> pending_gripper_mit_transition;

    double commanded_gripper = initial_gripper;
    double gripper_target = initial_gripper;
    bool gripper_active = false;
    bool gripper_mit_hold = false;
    const char* gripper_contact_state = "IDLE";

    auto run_phase = [&](const std::string& phase,
                         const std::vector<double>& from,
                         const std::vector<double>& to,
                         double duration,
                         const wit::control::CartesianPose* settle_pose =
                             nullptr,
                         const wit::control::JerkLimitedTransition*
                             jerk_limited_transition = nullptr,
                         bool allow_tracking_compensation = false,
                         bool allow_posvel_gravity_feedforward = false,
                         const std::vector<double>* initial_trim_to_fade =
                             nullptr,
                         const wit::control::CartesianPose*
                             endpoint_guard_pose = nullptr,
                         const SampledJointTransition*
                             sampled_joint_transition = nullptr,
                         bool* command_vertical_guard_engaged =
                             nullptr,
                         bool preserve_existing_tracking_trim =
                             false) -> bool {
      const wit::control::MinimumJerkTransition transition(
          from, to, duration);
      std::optional<wit::control::MinimumJerkTransition>
          gripper_mit_transition;
      if (pending_gripper_mit_transition.has_value())
      {
        gripper_mit_transition.emplace(
            std::vector<double>{pending_gripper_mit_transition->at(0)},
            std::vector<double>{pending_gripper_mit_transition->at(1)},
            duration);
      }
      const auto phase_started = std::chrono::steady_clock::now();
      std::vector<double> positive_breakaway_elapsed_s(6, 0.0);
      std::vector<double> positive_breakaway_boost_nm(6, 0.0);
      const bool tracking_compensation_active =
          options.posvel_cartesian_trim && allow_tracking_compensation;
      auto next_cartesian_trim = phase_started +
          std::chrono::duration_cast<std::chrono::steady_clock::duration>(
              std::chrono::duration<double>(
                  options.posvel_cartesian_trim_delay_s));
      const auto cartesian_trim_period =
          std::chrono::duration_cast<std::chrono::steady_clock::duration>(
              std::chrono::duration<double>(
                  1.0 / options.posvel_cartesian_trim_rate_hz));
      bool tracking_compensation_available = tracking_compensation_active;
      bool quantized_endpoint_attempted = false;
      std::optional<std::vector<double>> quantized_feedback_target;
      // Save the correction that was active when the measured TCP first
      // reached the safe side of the endpoint plane.  If delayed drive
      // feedback predicts a downward crossing, this becomes the rollback
      // point instead of allowing the integrator to chase the overshoot.
      bool vertical_guard_armed = false;
      bool vertical_guard_blocked = false;
      std::vector<double> vertical_guard_safe_trim =
          tracking_compensation.trim();
      std::optional<double> previous_actual_z;
      std::optional<std::chrono::steady_clock::time_point>
          previous_actual_pose_time;
      double filtered_vertical_speed_m_s = 0.0;
      std::optional<wit::control::JerkLimitedTransition>
          vertical_guard_landing_transition;
      std::optional<std::chrono::steady_clock::time_point>
          vertical_guard_landing_started;
      auto next_quantized_endpoint_search = phase_started +
          std::chrono::milliseconds(250);
      auto next_cycle = phase_started;
      auto previous_cycle_time = phase_started;
      double trajectory_elapsed_s = 0.0;
      double trajectory_time_scale = 1.0;
      std::size_t stable_cycles = 0;
      const auto required_stable_cycles = static_cast<std::size_t>(
          std::max(5.0, std::ceil(options.rate_hz * 0.10)));
      std::size_t endpoint_pose_stable_cycles = 0;
      const auto required_endpoint_pose_stable_cycles =
          static_cast<std::size_t>(
              std::max(5.0, std::ceil(options.rate_hz * 0.50)));
      while (!interrupted.load()) {
        const auto now = std::chrono::steady_clock::now();
        const auto cycle_elapsed_s = std::max(
            0.0,
            std::chrono::duration<double>(now - previous_cycle_time).count());
        previous_cycle_time = now;
        const auto trajectory_scale_for_sample = trajectory_time_scale;
        trajectory_elapsed_s +=
            cycle_elapsed_s * trajectory_scale_for_sample;
        const auto phase_elapsed =
            std::chrono::duration<double>(now - phase_started).count();
        // 正常POS_VEL运动可使用Ruckig；保持、微调和安全回零继续走原五次轨迹。
        auto transition_sample = transition.sample(trajectory_elapsed_s);
        std::vector<double> target = transition_sample.position;
        std::vector<double> target_velocity = transition_sample.velocity;
        bool trajectory_complete = transition_sample.complete;
        if (jerk_limited_transition != nullptr)
        {
          const auto jerk_sample =
              jerk_limited_transition->sample(trajectory_elapsed_s);
          target = jerk_sample.position;
          target_velocity = jerk_sample.velocity;
          trajectory_complete = jerk_sample.complete;
        }
        if (sampled_joint_transition != nullptr)
        {
          const auto sampled =
              sampled_joint_transition->sample(trajectory_elapsed_s);
          target = sampled.position;
          target_velocity = sampled.velocity;
          trajectory_complete = sampled.complete;
        }
        if (vertical_guard_landing_transition.has_value() &&
            vertical_guard_landing_started.has_value())
        {
          const auto landing_elapsed = std::chrono::duration<double>(
              now - *vertical_guard_landing_started).count();
          const auto landing_sample =
              vertical_guard_landing_transition->sample(landing_elapsed);
          target = landing_sample.position;
          target_velocity = landing_sample.velocity;
          trajectory_complete = landing_sample.complete;
        }
        if (runtime.state() == wit::runtime::RuntimeState::fault) {
          throw std::runtime_error(
              "kinematics-console fault: " + runtime.fault());
        }
        const auto feedback = runtime.feedbackSnapshot();
        const auto actual = armPositions(feedback);
        const auto actual_velocity = armVelocities(feedback);
        const auto actual_pose = kinematics.forward(actual);
        const auto execution_elapsed =
            std::chrono::duration<double>(now - execution_started).count();

        if (previous_actual_z.has_value() &&
            previous_actual_pose_time.has_value())
        {
          const auto sample_period_s = std::chrono::duration<double>(
              now - *previous_actual_pose_time).count();
          if (sample_period_s > 0.0)
          {
            const auto raw_vertical_speed =
                (actual_pose.translation[2] - *previous_actual_z) /
                sample_period_s;
            // A short low-pass rejects the one-count velocity spikes from
            // the HT SDK while retaining enough lead for an 80 ms crossing
            // prediction.
            const auto alpha = std::clamp(
                sample_period_s / (0.03 + sample_period_s), 0.0, 1.0);
            filtered_vertical_speed_m_s +=
                alpha * (raw_vertical_speed - filtered_vertical_speed_m_s);
          }
        }
        previous_actual_z = actual_pose.translation[2];
        previous_actual_pose_time = now;

        double maximum_speed = 0.0;
        for (std::uint8_t motor_id = 1; motor_id <= 6; ++motor_id)
        {
          const auto found = feedback.find(motor_id);
          if (found != feedback.end())
          {
            maximum_speed = std::max(
                maximum_speed, std::abs(found->second.motion.velocity));
          }
        }

        const bool moving_phase =
            maximumPositionError(from, to) > 1.0e-9;
        const auto phase_joint_distance = maximumPositionError(from, to);
        const auto remaining_planned_joint_distance =
            maximumPositionError(target, to);
        const auto trajectory_progress = phase_joint_distance > 1.0e-9
            ? std::clamp(
                  1.0 - remaining_planned_joint_distance /
                      phase_joint_distance,
                  0.0, 1.0)
            : 1.0;
        const auto maximum_tracking_error =
            maximumPositionError(target, actual);
        const bool adaptive_timing_active =
            options.kinematics_control_mode ==
                KinematicsControlMode::position_velocity &&
            moving_phase &&
            posvel_profile.adaptive_trajectory_timing_enabled &&
            trajectory_progress >=
                posvel_profile.adaptive_trajectory_start_fraction &&
            remaining_planned_joint_distance <=
                posvel_profile.adaptive_trajectory_maximum_window_rad &&
            !vertical_guard_landing_transition.has_value();
        double desired_trajectory_time_scale = 1.0;
        if (adaptive_timing_active)
        {
          const auto error_span =
              posvel_profile.adaptive_trajectory_minimum_speed_error_rad -
              posvel_profile.adaptive_trajectory_full_speed_error_rad;
          const auto normalized_error = std::clamp(
              (maximum_tracking_error -
               posvel_profile.adaptive_trajectory_full_speed_error_rad) /
                  error_span,
              0.0, 1.0);
          // Smoothstep avoids a derivative discontinuity when the measured
          // error crosses either threshold.
          const auto blend = normalized_error * normalized_error *
              (3.0 - 2.0 * normalized_error);
          desired_trajectory_time_scale =
              1.0 - blend *
                  (1.0 - posvel_profile.adaptive_trajectory_minimum_scale);
        }
        const auto maximum_scale_change =
            posvel_profile.adaptive_trajectory_scale_slew_per_s *
            cycle_elapsed_s;
        trajectory_time_scale += std::clamp(
            desired_trajectory_time_scale - trajectory_time_scale,
            -maximum_scale_change, maximum_scale_change);
        trajectory_time_scale = std::clamp(
            trajectory_time_scale,
            posvel_profile.adaptive_trajectory_minimum_scale,
            1.0);
        if (adaptive_timing_active)
        {
          for (auto& velocity : target_velocity)
          {
            velocity *= trajectory_scale_for_sample;
          }
        }
        // A joint-space path can cross the endpoint Z plane early while its
        // X/Y position is still far away.  The contact guard must only own
        // the terminal approach; otherwise a large wrist rotation can hand
        // a sizeable part of an ordinary MoveJ to the low-speed landing
        // controller. Keep contact protection local to the actual endpoint:
        // arm it in the last 3% of joint travel, clamped to 0.01..0.03 rad.
        // Settle phases are terminal.
        const auto endpoint_guard_joint_window = std::clamp(
            phase_joint_distance * 0.03, 0.01, 0.03);
        const bool endpoint_guard_window =
            !moving_phase || trajectory_complete ||
            remaining_planned_joint_distance <=
                endpoint_guard_joint_window;
        const bool before_correction_window = moving_phase &&
            trajectory_elapsed_s <
                duration * options.posvel_cartesian_trim_start_fraction;
        const auto maximum_target_speed = target_velocity.empty()
            ? 0.0
            : *std::max_element(
                  target_velocity.begin(), target_velocity.end(),
                  [](double left, double right) {
                    return std::abs(left) < std::abs(right);
                  });
        const bool trajectory_is_slow =
            std::abs(maximum_target_speed) <=
                options.posvel_cartesian_trim_velocity_gate_rad_s;
        const bool feedback_is_slow =
            maximum_speed <=
                options.posvel_cartesian_trim_velocity_gate_rad_s;
        const bool adaptive_terminal_correction_window =
            adaptive_timing_active &&
            maximum_speed <= 2.0 *
                options.posvel_cartesian_trim_settle_velocity_limit_rad_s;
        const auto endpoint_joint_error = settle_pose == nullptr
            ? std::numeric_limits<double>::infinity()
            : maximumPositionError(to, actual);
        const auto endpoint_tcp_error = settle_pose == nullptr
            ? std::numeric_limits<double>::infinity()
            : posePositionError(actual_pose, *settle_pose);

        std::optional<wit::control::CartesianPose>
            vertical_guard_correction_pose;
        const auto* vertical_guard_pose = endpoint_guard_pose != nullptr
            ? endpoint_guard_pose
            : settle_pose;
        if (options.kinematics_control_mode ==
                KinematicsControlMode::position_velocity &&
            vertical_guard_pose != nullptr &&
            posvel_profile.endpoint_vertical_guard_enabled &&
            (command_vertical_guard_engaged == nullptr ||
             !*command_vertical_guard_engaged))
        {
          const auto endpoint_floor =
              vertical_guard_pose->translation[2] +
              posvel_profile.endpoint_vertical_guard_clearance_m;
          if (!vertical_guard_armed && endpoint_guard_window &&
              actual_pose.translation[2] >= endpoint_floor)
          {
            vertical_guard_armed = true;
            vertical_guard_safe_trim = tracking_compensation.trim();
          }
          const auto predicted_vertical_position =
              actual_pose.translation[2] +
              std::min(0.0, filtered_vertical_speed_m_s) *
                  posvel_profile
                      .endpoint_vertical_guard_prediction_horizon_s;
          if (vertical_guard_armed)
          {
            // Continue correcting X/Y/orientation, but move the correction's
            // temporary Z target upward by the distance the TCP is predicted
            // to travel during the drive/SDK response horizon.  As measured
            // vertical speed decays, this braking reserve smoothly tends to
            // the configured endpoint clearance instead of creating a second
            // stop-and-correct step.
            vertical_guard_correction_pose = *vertical_guard_pose;
            vertical_guard_correction_pose->translation[2] =
                endpoint_floor +
                std::max(0.0, -filtered_vertical_speed_m_s) *
                    posvel_profile
                        .endpoint_vertical_guard_prediction_horizon_s;
          }
          if (vertical_guard_armed && !vertical_guard_blocked &&
              predicted_vertical_position < endpoint_floor)
          {
            tracking_compensation.reset(6);
            tracking_compensation.applySelectedDelta(
                to, vertical_guard_safe_trim,
                lower_position_limits, upper_position_limits);
            quantized_feedback_target.reset();
            quantized_endpoint_attempted = true;
            vertical_guard_blocked = true;
            if (command_vertical_guard_engaged != nullptr)
            {
              *command_vertical_guard_engaged = true;
            }
            stable_cycles = 0;
            if (moving_phase &&
                !vertical_guard_landing_transition.has_value())
            {
              const std::vector<double> landing_velocity_limits(
                  6, posvel_profile
                         .endpoint_vertical_guard_landing_velocity_rad_s);
              const std::vector<double> landing_acceleration_limits(
                  6, posvel_profile
                         .endpoint_vertical_guard_landing_acceleration_rad_s2);
              const std::vector<double> landing_jerk_limits(
                  6, posvel_profile
                         .endpoint_vertical_guard_landing_jerk_rad_s3);
              vertical_guard_landing_transition.emplace(
                  target, to, landing_velocity_limits,
                  landing_acceleration_limits, landing_jerk_limits,
                  posvel_profile
                      .endpoint_vertical_guard_landing_minimum_duration_s);
              vertical_guard_landing_started = now;
              const auto landing_sample =
                  vertical_guard_landing_transition->sample(0.0);
              target = landing_sample.position;
              target_velocity = landing_sample.velocity;
              trajectory_complete = false;
            }
            if (options.console_verbose) {
              std::cout
                  << "POS_VEL endpoint vertical guard engaged: measured_z="
                  << std::fixed << std::setprecision(6)
                  << actual_pose.translation[2]
                  << " m, predicted_z=" << predicted_vertical_position
                  << " m, floor_z=" << endpoint_floor
                  << " m; constrained landing enabled";
              if (vertical_guard_landing_transition.has_value())
              {
                std::cout << " (Ruckig " << std::setprecision(3)
                          << vertical_guard_landing_transition->duration()
                          << " s)";
              }
              std::cout << ".\n";
            }
          }
        }
        if (settle_pose != nullptr &&
            posvel_profile.quantized_endpoint_enabled &&
            !quantized_endpoint_attempted &&
            !vertical_guard_blocked &&
            now >= next_quantized_endpoint_search &&
            endpoint_joint_error <= 0.002 &&
            endpoint_tcp_error <= 0.0007 &&
            feedback_is_slow)
        {
          // Once a better discrete endpoint is found, stop the continuous
          // integrator and hold the selected one-count displacement for the
          // rest of this command.  If the arm is not yet close enough, keep
          // the outer loop active and retry later.
          const auto selection = wit::control::optimizeQuantizedEndpoint(
              kinematics,
              {posvel_profile.feedback_quantum_rad,
               posvel_profile.quantized_search_radius_counts,
               posvel_profile.quantized_maximum_orientation_error_rad,
               posvel_profile.quantized_minimum_vertical_error_m},
              actual, *settle_pose,
              lower_position_limits, upper_position_limits);
          if (selection.improved)
          {
            quantized_endpoint_attempted = true;
            quantized_feedback_target = selection.position;
            std::vector<double> selected_delta(actual.size(), 0.0);
            for (std::size_t index = 0; index < actual.size(); ++index)
            {
              selected_delta[index] = selection.position[index] - actual[index];
            }
            tracking_compensation.applySelectedDelta(
                to, selected_delta,
                lower_position_limits, upper_position_limits);
            stable_cycles = 0;
            if (options.console_verbose) {
              std::cout
                  << "Quantized TCP endpoint selected: predicted_position_error="
                  << std::fixed << std::setprecision(3)
                  << selection.position_error_m * 1000.0
                  << " mm, predicted_orientation_error="
                  << selection.orientation_error_rad << " rad\n";
            }
          }
          else if (endpoint_tcp_error <= kEndpointPositionToleranceM)
          {
            // Already inside acceptance: freeze without injecting another
            // encoder-count command.
            quantized_endpoint_attempted = true;
            tracking_compensation_available = false;
          }
          else
          {
            // The endpoint is not yet close enough for a one-count solution.
            // Keep the continuous outer loop active and retry at low rate.
            next_quantized_endpoint_search = now +
                std::chrono::milliseconds(100);
          }
        }
        if (tracking_compensation_available &&
            (!vertical_guard_blocked || settle_pose != nullptr) &&
            !before_correction_window &&
            ((trajectory_is_slow && feedback_is_slow) ||
             adaptive_terminal_correction_window) &&
            now >= next_cartesian_trim)
        {
          // Track the already validated joint-space solution throughout the
          // move and settle phases. Re-solving Cartesian IK at the endpoint
          // can select another equivalent wrist/base configuration near a
          // singularity; that previously made J1/J5/J6 drift even though the
          // planned joint target was zero. Only the explicit vertical-contact
          // guard may request a temporary Cartesian correction.
          const auto result = vertical_guard_correction_pose.has_value()
              ? tracking_compensation.update(
                    kinematics, to, actual,
                    *vertical_guard_correction_pose,
                    lower_position_limits, upper_position_limits)
              : tracking_compensation.updateJointTracking(
                    quantized_feedback_target.has_value()
                        ? *quantized_feedback_target
                        : target,
                    actual,
                    lower_position_limits, upper_position_limits);
          if (!result.ik_success)
          {
            std::cerr
                << "POS_VEL continuous tracking compensation paused; "
                   "nominal trajectory remains active.\n";
            tracking_compensation_available = false;
          }
          else if (result.updated)
          {
            // 命令发生变化后重新累计稳定窗口，禁止旧采样直接通过验收。
            stable_cycles = 0;
          }
          next_cartesian_trim = now + cartesian_trim_period;
        }

        std::vector<double> model_gravity(6, 0.0);
        std::vector<double> posvel_gravity_offset(6, 0.0);
        std::vector<double> posvel_velocity_offset(6, 0.0);
        std::vector<double> torque_ff(6, 0.0);
        std::vector<double> pre_integral_ff(6, 0.0);
        if (options.kinematics_control_mode == KinematicsControlMode::mit) {
          std::vector<double> model_position(
              gravity_model->degreesOfFreedom(), 0.0);
          std::copy(actual.begin(), actual.end(), model_position.begin());
          const auto full_gravity = gravity_model->gravity(model_position);
          std::copy(
              full_gravity.begin(), full_gravity.begin() + 6,
              model_gravity.begin());
          const auto ramp = std::clamp(execution_elapsed / 1.0, 0.0, 1.0);
          auto scales = mitTauScales(options);
          for (auto& scale : scales) scale *= ramp;
          torque_ff = feedforward->compute(model_gravity, scales, 0.0, 0.0);
          addMitTorqueBiases(
              options, ramp, gravity_config.torque_limits, torque_ff);
          updateMitDirectionalTorqueBiases(
              options, target_velocity, 1.0 / options.rate_hz,
              gravity_config.torque_limits, last_mit_direction,
              applied_mit_direction_bias_nm, torque_ff);
          pre_integral_ff = torque_ff;
          updateMitHoldIntegral(
              target, actual, target_velocity, actual_velocity,
              1.0 / options.rate_hz,
              gravity_config.torque_limits, mit_hold_integral_nm, torque_ff);
          applyMitPositiveBreakaway(
              target, actual, target_velocity, 1.0 / options.rate_hz,
              positive_breakaway_elapsed_s, positive_breakaway_boost_nm,
              gravity_config.torque_limits, torque_ff);
        }
        else if (posvel_gravity_feedforward &&
                 allow_posvel_gravity_feedforward)
        {
          std::vector<double> model_position(
              gravity_model->degreesOfFreedom(), 0.0);
          std::copy(target.begin(), target.end(), model_position.begin());
          const auto full_gravity = gravity_model->gravity(model_position);
          std::copy(
              full_gravity.begin(), full_gravity.begin() + 6,
              model_gravity.begin());
          posvel_gravity_offset =
              posvel_gravity_feedforward->compute(model_gravity);
          // Position-mode gravity feed-forward is unnecessary and harmful at
          // the mechanical home boundary: it can lift the arm immediately on
          // enable even though the requested joint target is zero. Reuse the
          // profile's per-axis smooth fade window so compensation grows
          // continuously as the arm leaves home and is fully active in the
          // calibrated workspace.
          for (std::size_t index = 0;
               index < posvel_gravity_offset.size(); ++index)
          {
            const auto fade_start =
                posvel_profile.fade_start_abs_position_rad[index];
            const auto fade_full =
                posvel_profile.fade_full_abs_position_rad[index];
            double blend = 1.0;
            if (fade_full > fade_start)
            {
              const auto normalized = std::clamp(
                  (std::abs(target[index]) - fade_start) /
                      (fade_full - fade_start),
                  0.0, 1.0);
              const auto u2 = normalized * normalized;
              const auto u3 = u2 * normalized;
              blend = 10.0 * u3 - 15.0 * u3 * normalized +
                  6.0 * u3 * u2;
            }
            posvel_gravity_offset[index] *= blend;
          }
          // Avoid an enable-time step if the console starts away from zero.
          const auto ramp = std::clamp(execution_elapsed / 1.0, 0.0, 1.0);
          for (auto& value : posvel_gravity_offset) value *= ramp;
        }

        if (options.kinematics_control_mode ==
                KinematicsControlMode::position_velocity)
        {
          const auto dt = 1.0 / options.rate_hz;
          const auto filter_time_constant =
              posvel_profile.streamed_velocity_filter_time_constant_s;
          const auto weight = dt / (filter_time_constant + dt);
          for (std::size_t index = 0;
               index < filtered_posvel_target_velocity.size(); ++index)
          {
            const auto velocity_limit = jointVelocityLimit(options, index);
            const auto planned_velocity = std::clamp(
                target_velocity[index], -velocity_limit, velocity_limit);
            auto& filtered_velocity =
                filtered_posvel_target_velocity[index];
            filtered_velocity +=
                weight * (planned_velocity - filtered_velocity);
            const auto lead_s = filtered_velocity >= 0.0
                ? posvel_profile.streamed_positive_lead_s[index]
                : posvel_profile.streamed_negative_lead_s[index];
            const auto maximum_offset =
                posvel_profile.streamed_velocity_maximum_offset_rad[index];
            posvel_velocity_offset[index] = std::clamp(
                lead_s * filtered_velocity,
                -maximum_offset, maximum_offset);
          }
        }

        auto command_position = target;
        for (std::size_t index = 0; index < command_position.size(); ++index)
        {
          command_position[index] += posvel_gravity_offset[index];
          command_position[index] += posvel_velocity_offset[index];
        }
        // A J7-only operation must not drop the arm correction that was
        // established at the preceding Cartesian endpoint.  Removing that
        // trim for the duration of an open/release command caused J2/J3 to
        // jump by roughly one hundredth of a radian, then jump back when the
        // next arm segment started.  Freeze the correction during the gripper
        // operation; do not integrate it further until arm motion resumes.
        if (tracking_compensation_active ||
            preserve_existing_tracking_trim)
        {
          for (std::size_t index = 0; index < command_position.size(); ++index)
          {
            command_position[index] += tracking_compensation.trim()[index];
          }
        }
        if (initial_trim_to_fade != nullptr)
        {
          if (initial_trim_to_fade->size() != command_position.size())
          {
            throw std::logic_error("initial trim fade axis layout mismatch");
          }
          const auto fade_duration = std::min(0.5, duration);
          const auto u = fade_duration > 0.0
              ? std::clamp(trajectory_elapsed_s / fade_duration, 0.0, 1.0)
              : 1.0;
          const auto u2 = u * u;
          const auto u3 = u2 * u;
          const auto blend = 10.0 * u3 - 15.0 * u3 * u + 6.0 * u3 * u2;
          const auto remaining = 1.0 - blend;
          for (std::size_t index = 0; index < command_position.size(); ++index)
          {
            command_position[index] +=
                remaining * initial_trim_to_fade->at(index);
          }
        }
        if (options.kinematics_control_mode ==
            KinematicsControlMode::position_velocity)
        {
          // Safety limits apply to the final composite command, not to each
          // correction term independently. This lets a negative feedback
          // trim cancel positive gravity feed-forward at the zero boundary
          // without ever sending a below-limit motor target.
          for (std::size_t index = 0; index < command_position.size(); ++index)
          {
            command_position[index] = std::clamp(
                command_position[index],
                lower_position_limits[index],
                upper_position_limits[index]);
          }
        }
        std::optional<wit::control::JointImpedanceOutput> impedance_output;
        auto command_torque_ff = torque_ff;
        if (impedance_controller) {
          impedance_output = impedance_controller->compute({
              actual, actual_velocity, command_position, target_velocity,
              torque_ff, std::vector<double>(6, 0.0)});
          command_torque_ff = impedance_output->torque_ff_nm;
        }
        for (std::size_t index = 0; index < 6; ++index) {
          const auto motor_id = static_cast<std::uint8_t>(index + 1);
          if (options.kinematics_control_mode ==
              KinematicsControlMode::position_velocity) {
            auto motor_velocity_limit = jointVelocityLimit(options, index);
            if (options.posvel_cartesian_trim)
            {
              // POS_VEL accepts a position and a drive-side velocity ceiling,
              // not the Ruckig velocity itself.  Sending the full 1 rad/s
              // ceiling for every 5 ms position sample lets the internal
              // motor profile chase tiny terminal steps too aggressively,
              // then the old code abruptly changed that ceiling to 0.1 rad/s
              // at the move/settle boundary.  Follow the smooth Ruckig speed
              // with a bounded catch-up margin instead, so both position and
              // permitted drive speed converge continuously at the endpoint.
              const auto terminal_velocity =
                  options.posvel_cartesian_trim_settle_velocity_limit_rad_s;
              const auto planned_speed = index < target_velocity.size()
                  ? std::abs(target_velocity[index])
                  : 0.0;
              motor_velocity_limit = std::min(
                  motor_velocity_limit,
                  std::max(
                      terminal_velocity,
                      planned_speed + terminal_velocity));
            }
            runtime.sendPositionVelocity(
                motor_id, command_position[index],
                motor_velocity_limit);
          } else {
            wit::core::JointCommand command;
            command.motor_id = motor_id;
            command.mode = wit::core::ControlMode::mit;
            command.position = impedance_output->target_position[index];
            command.velocity = impedance_output->target_velocity[index];
            command.kp = impedance_output->kp[index];
            command.kd = impedance_output->kd[index];
            command.torque_ff = command_torque_ff[index];
            runtime.sendMit(motor_id, command, profiles[index].wire_limits);
          }
        }
        double gripper_command_for_log = commanded_gripper;
        if (gripper_mit_transition.has_value())
        {
          const auto gripper_sample =
              gripper_mit_transition->sample(phase_elapsed);
          wit::core::JointCommand command;
          command.motor_id = 7;
          command.mode = wit::core::ControlMode::mit;
          command.position = gripper_sample.position.at(0);
          gripper_command_for_log = command.position;
          command.velocity = gripper_sample.velocity.at(0);
          command.kp = 6.0;
          command.kd = 0.50;
          command.torque_ff = 0.0;
          runtime.sendMit(
              7, command,
              wit::runtime::witAllJointProfiles().back().wire_limits);
        }
        runtime.heartbeat(now);
        const GripperLogSample gripper_log{
            gripper_target, gripper_command_for_log,
            !gripper_active ? "disabled"
                : (gripper_mit_hold || gripper_mit_transition ? "mit" : "posvel"),
            gripper_contact_state};
        appendKinematicsLog(
            log, execution_elapsed, phase, target, command_position,
            feedback, actual_pose,
            model_gravity, pre_integral_ff, mit_hold_integral_nm,
            command_torque_ff,
            gravity_config.torque_limits, &gripper_log);
        if (now >= next_log_flush) {
          log.flush();
          next_log_flush = now + std::chrono::milliseconds(500);
        }
        if (settle_pose != nullptr) {
          const auto joint_error = maximumPositionError(to, actual);
          const auto position_error = posePositionError(
              actual_pose, *settle_pose);
          const auto orientation_error = poseOrientationError(
              actual_pose, *settle_pose);
          // Once the encoder/FK target has been reached, freeze the outer
          // integral for the remainder of this endpoint. Continuing to
          // integrate while the drive settles makes a quantised encoder hop
          // to the neighbouring count and produces visible micro-dither.
          const bool endpoint_position_reached =
              joint_error <= 0.001 &&
              position_error <= kEndpointPositionToleranceM &&
              orientation_error <= 0.01;
          endpoint_pose_stable_cycles = endpoint_position_reached
              ? endpoint_pose_stable_cycles + 1
              : 0;
          if (endpoint_pose_stable_cycles >=
                  required_endpoint_pose_stable_cycles &&
              tracking_compensation_available)
          {
            tracking_compensation_available = false;
          }
          const bool settled =
              endpoint_position_reached && maximum_speed <= 0.02;
          stable_cycles = settled ? stable_cycles + 1 : 0;
          if (stable_cycles >= required_stable_cycles) {
            return true;
          }
        }
        if (trajectory_complete) return true;
        next_cycle += std::chrono::duration_cast<
            std::chrono::steady_clock::duration>(period);
        std::this_thread::sleep_until(next_cycle);
      }
      return false;
    };

    auto safe_home = [&](const std::string& phase_prefix,
                         bool disable_after,
                         const std::vector<double>& commanded_from) -> bool {
      const std::vector<double> zero(6, 0.0);
      std::vector<double> velocity_limits(6);
      for (std::size_t index = 0; index < velocity_limits.size(); ++index) {
        velocity_limits[index] = std::min(
            jointVelocityLimit(options, index),
            options.safe_home_velocity_limit_rad_s);
      }
      const auto duration =
          wit::control::MinimumJerkTransition::requiredDuration(
              commanded_from, zero, velocity_limits, 2.0);
      std::cout << "Safe-home: keep "
                << kinematicsModeName(options.kinematics_control_mode)
                << " active and follow minimum-jerk to zero at <= "
                << std::fixed << std::setprecision(3)
                << options.safe_home_velocity_limit_rad_s
                << " rad/s; no control-mode switch. A second Ctrl+C "
                   "disables immediately.\n";
      const auto previous_tracking_trim = tracking_compensation.trim();
      tracking_compensation.reset(6);
      auto moved = run_phase(
          phase_prefix + "_move", commanded_from, zero, duration,
          nullptr, nullptr, false, true, &previous_tracking_trim);
      auto settled = moved && run_phase(
          phase_prefix + "_settle", zero, zero,
          options.console_settle_timeout_s, nullptr,
          nullptr, false, true);
      const auto actual = armPositions(runtime.feedbackSnapshot());
      const auto maximum_error = maximumPositionError(zero, actual);
      // 0.05 rad previously allowed a 1.65 degree J3 residual to be reported
      // as PASS. Safe-home is now evaluated from measured joint feedback and
      // must finish within roughly three HT encoder counts.
      constexpr double safe_home_acceptance_rad = 0.002;
      const auto accepted =
          settled && maximum_error <= safe_home_acceptance_rad;
      if (disable_after) {
        runtime.deactivate(wit::runtime::witArmMotorIds());
      }
      std::cout << "Safe-home acceptance: max|q|=" << maximum_error
                << " rad, result="
                << (accepted ? "PASS" : "OUTSIDE_TOLERANCE") << "\n";
      return accepted;
    };

    // Smoothly establish the initial hold (and MIT gravity feed-forward)
    // before accepting a target from the user.
    bool complete = run_phase(
        "startup_hold", initial, initial, 1.0,
        nullptr, nullptr, false, true);
    // Keep the commanded endpoint separate from measured feedback.  A real
    // arm can have a small static position error while holding a target.  If
    // the next minimum-jerk segment starts at that measured position, the
    // first command jumps from the previous endpoint back to the feedback
    // value before moving forward again.  Both MIT and POS_VEL feel like they
    // briefly release and re-acquire position.  Starting every segment at the
    // last commanded endpoint preserves C0/C1 continuity; measured feedback
    // is still used below for IK seeding, validation, and acceptance.
    std::vector<double> commanded_hold = initial;
    std::string next_phase;
    std::size_t command_index = 0;
    const auto command_phase = [&] {
      ++command_index;
      return next_phase.empty()
          ? "command_" + std::to_string(command_index)
          : std::exchange(next_phase, {});
    };
    std::cout << "CSV 记录文件：" << log_path << '\n';
    printKinematicsConsoleHelp(options);
    bool back_to_menu = false;
    bool normal_exit_requested = false;
    while (complete && !interrupted.load()) {
      std::cout << "WIT> " << std::flush;
      std::string line;
      if (!waitConsoleLine(line)) {
        normal_exit_requested = !interrupted.load();
        break;
      }
      if (interrupted.load()) break;
      if (line.empty()) continue;
      if (line == "q" || line == "quit" || line == "exit") {
        normal_exit_requested = true;
        break;
      }
      if (line == "z" || line == "back") {
        back_to_menu = true;
        normal_exit_requested = true;
        break;
      }
      if (line == "stop" || line == "disable") {
        std::cout << "Immediate disable requested; safe-home skipped.\n";
        break;
      }
      if (line == "help" || line == "h" || line == "?") {
        printKinematicsConsoleHelp(options);
        continue;
      }
      if (options.console_two_point_target &&
          line != "1" && line != "2" && line != "state" && line != "fk") {
        std::cout << "请输入 1、2、state、help、q 或 stop。\n";
        continue;
      }
      if (line.rfind("phase ", 0) == 0) {
        const auto label = line.substr(6);
        const auto allowed = "abcdefghijklmnopqrstuvwxyz0123456789_";
        if (label.empty() || label.size() > 48 ||
            label.find_first_not_of(allowed) != std::string::npos) {
          std::cout << "Phase rejected: use up to 48 lowercase letters, digits or underscores.\n";
        } else {
          next_phase = label;
          std::cout << "Phase set: " << label << '\n';
        }
        continue;
      }
      if (line == "home") {
        std::cout << "Return J1-J6 to zero now? [y/N] " << std::flush;
        std::string answer;
        if (!waitConsoleLine(answer)) {
          normal_exit_requested = !interrupted.load();
          break;
        }
        if (answer != "y" && answer != "Y" && answer != "yes" &&
            answer != "YES") {
          std::cout << "Safe-home cancelled; current hold remains active.\n";
          continue;
        }
        ++command_index;
        const auto homed = safe_home(
            "command_" + std::to_string(command_index) + "_safe_home",
            false, commanded_hold);
        commanded_hold.assign(6, 0.0);
        std::cout << (homed
            ? "Safe-home completed; zero pose remains enabled and held.\n"
            : "Safe-home finished outside precision acceptance; zero target remains held.\n");
        continue;
      }
      if (line == "state" || line == "fk") {
        const auto feedback = runtime.feedbackSnapshot();
        const auto joints = armPositions(feedback);
        Options state_options = options;
        state_options.joint_target = joints;
        const auto state_plan = makeKinematicsPlan(
            state_options, kinematics, joints);
        printConsolePose("当前", state_plan);
        const auto gripper_feedback = feedback.find(7);
        if (gripper_feedback != feedback.end()) {
          std::cout << "J7 gripper q="
                    << gripper_feedback->second.motion.position
                    << " rad v=" << gripper_feedback->second.motion.velocity
                    << " rad/s tau="
                    << gripper_feedback->second.motion.torque << " Nm\n";
        }
        continue;
      }

      if (line == "grasp" || line.rfind("grasp ", 0) == 0) {
        const auto phase = command_phase();
        std::istringstream grasp_input(line);
        std::string grasp_command;
        std::string grasp_mode;
        std::optional<double> requested_minimum_travel_rad;
        grasp_input >> grasp_command;
        if (grasp_input >> grasp_mode) {
          if (grasp_mode != "soft" && grasp_mode != "standard") {
            std::cout << "Gripper grasp rejected: expected 'grasp [soft|standard] [minimum_travel_rad]'.\n";
            continue;
          }
          double value = 0.0;
          if (grasp_input >> value) requested_minimum_travel_rad = value;
        }
        grasp_input >> std::ws;
        if (!grasp_input.eof() ||
            (requested_minimum_travel_rad &&
             (!std::isfinite(*requested_minimum_travel_rad) ||
              *requested_minimum_travel_rad < 0.0))) {
          std::cout << "Gripper grasp rejected: minimum travel must be one finite non-negative angle.\n";
          continue;
        }
        const bool soft = grasp_mode != "standard";
        const bool mit_gripper =
            options.kinematics_control_mode == KinematicsControlMode::mit;
        const bool ht_posvel = !mit_gripper && options.backend == "high_torque";
        const std::optional<double> drive_torque_cap = ht_posvel
            ? std::optional<double>{soft ? 0.25 : 0.50} : std::nullopt;
        bool close_started = false;
        try {
          if (!gripper_active) {
            throw std::runtime_error("use g to preopen and enable J7 before grasp");
          }
          // Width sets the preopening. Close toward the robot profile's
          // endpoint and use fresh drive feedback to confirm object contact.
          const double closed_position = wit::runtime::witGripperClosedPositionRad();
          const double open_position = wit::runtime::witGripperOpenPositionRad();
          const double open_direction = std::copysign(1.0, open_position - closed_position);
          const double close_velocity_rad_s = options.backend != "high_torque"
              ? 0.60 : (mit_gripper ? 0.30 : (soft ? 0.50 : 0.60));
          // Keep the target within a small distance of fresh J7 feedback.
          const double max_lead_rad = soft ? 0.014 : 0.024;
          const double contact_lag_rad = soft ? 0.005 : 0.008;
          const double hard_torque_nm = soft ? 0.35 : 0.65;
          constexpr double close_kd = 0.50;
          constexpr double close_torque_ff_nm = 0.05;
          constexpr double hold_kp = 6.0;
          constexpr double hold_kd = 0.50;
          const double hold_torque_nm = soft ? 0.10 : 0.15;
          constexpr double contact_velocity_rad_s = 0.03;
          constexpr double contact_torque_nm = 0.10;
          // Vision width, finger compliance and the HT encoder grid can put a
          // real soft-object stall a few counts before the predicted opening.
          // Keep the force/velocity/time gates authoritative, but allow this
          // small travel tolerance so a sustained contact is not reported as
          // TIMEOUT merely because it is 1--2 encoder counts early.
          constexpr double minimum_travel_tolerance_rad = 0.005;
          const double gripper_span_rad = std::abs(open_position - closed_position);
          const double minimum_travel_rad = requested_minimum_travel_rad.value_or(
              mit_gripper ? 0.10 : 0.0);
          if (minimum_travel_rad > gripper_span_rad - 0.04) {
            throw std::runtime_error(
                "minimum contact travel exceeds the usable J7 closing span");
          }
          constexpr double empty_distance_rad = 0.04;
          const double close_timeout_s = soft && !mit_gripper ? 22.0 : 12.0;
          constexpr double contact_confirm_s = 0.12;

          const auto before = runtime.feedbackSnapshot();
          const auto before_found = before.find(7);
          if (before_found == before.end()) {
            throw std::runtime_error("J7 feedback is unavailable");
          }
          const double preview_position = before_found->second.motion.position;
          if (open_direction * (preview_position - closed_position) <= empty_distance_rad)
          {
            throw std::runtime_error("J7 must be opened before contact-close");
          }
          std::cout
              << "J7 contact-close plan: start=" << preview_position
              << " rad -> closed position " << closed_position << " rad; velocity<="
              << close_velocity_rad_s << " rad/s, "
              << (mit_gripper
                      ? "low MIT torque"
                      : "incremental POS_VEL contact detection")
              << "; drive torque cap="
              << (drive_torque_cap ? std::to_string(*drive_torque_cap) + " Nm" : "unavailable")
              << "; ignore contact before travel=" << minimum_travel_rad << " rad"
              << "\n"
              << "Execute this gripper grasp? [y/N] " << std::flush;
          std::string answer;
          if (!waitConsoleLine(answer)) {
            normal_exit_requested = !interrupted.load();
            break;
          }
          if (answer != "y" && answer != "Y" && answer != "yes" &&
              answer != "YES") {
            std::cout << "Gripper grasp cancelled.\n";
            continue;
          }

          const auto confirmed_feedback = runtime.feedbackSnapshot();
          const auto confirmed_j7 = confirmed_feedback.find(7);
          if (confirmed_j7 == confirmed_feedback.end() ||
              std::chrono::steady_clock::now() - confirmed_j7->second.received_at >
                  std::chrono::milliseconds(100) ||
              !std::isfinite(confirmed_j7->second.motion.position) ||
              !std::isfinite(confirmed_j7->second.motion.torque)) {
            throw std::runtime_error("J7 feedback is stale or invalid before contact-close");
          }
          const double start_position = confirmed_j7->second.motion.position;
          const double initial_torque = std::abs(confirmed_j7->second.motion.torque);
          if (open_direction * (start_position - closed_position) <= empty_distance_rad ||
              initial_torque >= hard_torque_nm) {
            throw std::runtime_error("J7 is already closed or above the contact torque limit");
          }
          const auto& gripper_profile =
              wit::runtime::witAllJointProfiles().back();
          gripper_target = closed_position;
          gripper_contact_state = "CLOSING";
          if (mit_gripper) {
            wit::core::JointCommand closing;
            closing.motor_id = 7;
            closing.mode = wit::core::ControlMode::mit;
            closing.position = closed_position;
            closing.velocity = -open_direction * close_velocity_rad_s;
            closing.kp = 0.0;
            closing.kd = close_kd;
            closing.torque_ff = -open_direction * close_torque_ff_nm;
            runtime.sendMit(7, closing, gripper_profile.wire_limits);
          } else {
            // Panthera sends every enabled motor on a CAN port in one packet,
            // so J7 cannot switch to MIT while J1-J6 remain in POS_VEL.  Start
            // at the measured opening and advance the target in small steps;
            // this bounds the position-loop penetration when contact occurs.
            runtime.sendPositionVelocity(
                7, confirmed_j7->second.motion.position, close_velocity_rad_s, drive_torque_cap);
          }

          close_started = true;
          const auto started = std::chrono::steady_clock::now();
          auto previous_close_update = started;
          double posvel_close_target = confirmed_j7->second.motion.position;
          std::optional<std::chrono::steady_clock::time_point> contact_started;
          auto last_feedback_time = confirmed_j7->second.received_at;
          std::string result = "FAULT";
          double final_position = posvel_close_target;
          double final_torque = 0.0;
          // Arm commands remain latched during grasp. Only log feed-forward
          // values on cycles where the arm controller actually recomputes them.
          const std::vector<double> unavailable(6, std::numeric_limits<double>::quiet_NaN());
          const auto log_gripper = [&](const std::string& suffix,
                                       const auto& feedback, double target,
                                       double command, const char* state) {
            const GripperLogSample gripper_log{
                target, command, mit_gripper ? "mit" : "posvel", state};
            appendKinematicsLog(
                log, std::chrono::duration<double>(
                    std::chrono::steady_clock::now() - execution_started).count(),
                phase + suffix, commanded_hold, unavailable, feedback,
                kinematics.forward(armPositions(feedback)),
                unavailable, unavailable, unavailable, unavailable,
                gravity_config.torque_limits, &gripper_log);
          };
          while (!interrupted.load()) {
            const auto now = std::chrono::steady_clock::now();
            const auto feedback = runtime.feedbackSnapshot();
            const auto found = feedback.find(7);
            if (found == feedback.end() || runtime.state() != wit::runtime::RuntimeState::active ||
                now - found->second.received_at > std::chrono::milliseconds(100) ||
                !std::isfinite(found->second.motion.position) ||
                !std::isfinite(found->second.motion.velocity) ||
                !std::isfinite(found->second.motion.torque)) {
              log_gripper("_close", feedback, gripper_target,
                          mit_gripper ? closed_position : posvel_close_target, "FEEDBACK_LOST");
              throw std::runtime_error("J7 feedback disappeared during contact-close");
            }
            final_position = found->second.motion.position;
            const double velocity = std::abs(found->second.motion.velocity);
            final_torque = std::abs(found->second.motion.torque);
            const double remaining = open_direction * (final_position - closed_position);
            const double lag = open_direction * (final_position - posvel_close_target);
            const bool contact_candidate =
                open_direction * (start_position - final_position) >=
                    std::max(0.0, minimum_travel_rad - minimum_travel_tolerance_rad) &&
                velocity <= contact_velocity_rad_s &&
                final_torque >= std::max(contact_torque_nm, initial_torque + 0.05) &&
                (mit_gripper || lag >= contact_lag_rad);
            if (final_torque >= hard_torque_nm) {
              result = "FORCE_LIMIT";
            } else if (remaining <= empty_distance_rad) {
              result = "EMPTY";
            } else if (now - started >= std::chrono::duration<double>(close_timeout_s)) {
              result = "TIMEOUT";
            } else if (found->second.received_at > last_feedback_time) {
              if (!contact_candidate ||
                  found->second.received_at - last_feedback_time > std::chrono::milliseconds(50)) {
                contact_started.reset();
              }
              if (contact_candidate) {
                if (!contact_started) contact_started = found->second.received_at;
                if (found->second.received_at - *contact_started >=
                    std::chrono::duration<double>(contact_confirm_s)) {
                  result = "HELD";
                }
              }
              last_feedback_time = found->second.received_at;
            }
            if (result == "FAULT" && !mit_gripper) {
              const auto step_s = std::clamp(
                  std::chrono::duration<double>(now - previous_close_update).count(), 0.0, 0.05);
              const double advance = contact_candidate ? 0.0 : close_velocity_rad_s * step_s;
              const double next_remaining = std::clamp(
                  open_direction * (posvel_close_target - closed_position) - advance,
                  std::max(0.0, remaining - max_lead_rad), remaining);
              posvel_close_target = closed_position + open_direction * next_remaining;
              runtime.sendPositionVelocity(
                  7, posvel_close_target, close_velocity_rad_s, drive_torque_cap);
            }
            previous_close_update = now;
            log_gripper("_close", feedback, gripper_target,
                        mit_gripper ? closed_position : posvel_close_target,
                        result != "FAULT" ? result.c_str()
                            : (contact_candidate ? "CONFIRMING" : "CLOSING"));
            if (result != "FAULT") break;
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
          }

          if (mit_gripper) {
            wit::core::JointCommand hold;
            hold.motor_id = 7;
            hold.mode = wit::core::ControlMode::mit;
            hold.position = final_position;
            hold.velocity = 0.0;
            hold.kp = hold_kp;
            hold.kd = hold_kd;
            hold.torque_ff =
                result == "HELD" ? -open_direction * hold_torque_nm : 0.0;
            runtime.sendMit(7, hold, gripper_profile.wire_limits);
            commanded_gripper = hold.position;
            gripper_mit_hold = true;
          } else {
            runtime.sendPositionVelocity(
                7, result == "HELD" ? posvel_close_target : final_position,
                gripper_velocity_limit_rad_s, drive_torque_cap);
            commanded_gripper = result == "HELD" ? posvel_close_target : final_position;
            gripper_mit_hold = false;
          }
          gripper_target = commanded_gripper;
          gripper_contact_state = result == "HELD" ? "HELD" : "STOPPED";
          log_gripper("_hold", runtime.feedbackSnapshot(), gripper_target,
                      commanded_gripper, result.c_str());
          log.flush();
          std::cout << "J7 grasp result: " << result
                    << " position=" << final_position
                    << " rad torque=" << final_torque << " Nm\n";
        } catch (const std::exception& error) {
          // Never leave a velocity-like closing command latched after an
          // exception.  Fall back to a zero-torque position hold at the latest
          // measured J7 position before returning control to the console.
          if (close_started) {
            try {
              const auto feedback = runtime.feedbackSnapshot();
              const auto found = feedback.find(7);
              if (found == feedback.end() ||
                  std::chrono::steady_clock::now() - found->second.received_at >
                      std::chrono::milliseconds(100) ||
                  !std::isfinite(found->second.motion.position)) {
                throw std::runtime_error("no fresh J7 hold position");
              }
              {
                commanded_gripper = found->second.motion.position;
                if (options.kinematics_control_mode ==
                    KinematicsControlMode::mit) {
                  wit::core::JointCommand recovery_hold;
                  recovery_hold.motor_id = 7;
                  recovery_hold.mode = wit::core::ControlMode::mit;
                  recovery_hold.position = commanded_gripper;
                  recovery_hold.velocity = 0.0;
                  recovery_hold.kp = 6.0;
                  recovery_hold.kd = 0.50;
                  recovery_hold.torque_ff = 0.0;
                  runtime.sendMit(
                      7, recovery_hold,
                      wit::runtime::witAllJointProfiles().back().wire_limits);
                  gripper_mit_hold = true;
                } else {
                  runtime.sendPositionVelocity(
                      7, commanded_gripper,
                      gripper_velocity_limit_rad_s, drive_torque_cap);
                  gripper_mit_hold = false;
                }
              }
            } catch (...) {
              runtime.deactivate({7});
              gripper_active = false;
            }
          }
          gripper_target = commanded_gripper;
          gripper_contact_state = "STOPPED";
          std::cout << "Gripper grasp rejected: " << error.what()
                    << "\nJ7 contact-close stopped.\n";
        }
        continue;
      }

      if (line.rfind("g ", 0) == 0 || line.rfind("gripper ", 0) == 0) {
        const auto prefix = command_phase();
        const auto phase = prefix.rfind("command_", 0) == 0 ? prefix + "_gripper" : prefix;
        try {
          std::istringstream input(line);
          std::string command;
          double target = 0.0;
          input >> command >> target;
          input >> std::ws;
          if (!input.eof() || !std::isfinite(target)) {
            throw std::invalid_argument(
                "gripper command requires exactly one finite motor angle");
          }
          const auto& gripper_profile =
              wit::runtime::witAllJointProfiles().back();
          if (target < gripper_profile.safety_limits.position_min ||
              target > gripper_profile.safety_limits.position_max) {
            throw std::invalid_argument(
                "gripper target is outside configured J7 limits");
          }
          const auto duration = std::max(
              1.0, std::abs(target - commanded_gripper) /
                       gripper_velocity_limit_rad_s + 0.5);
          std::cout << "J7 gripper plan: " << commanded_gripper << " -> "
                    << target << " rad at <= "
                    << gripper_velocity_limit_rad_s << " rad/s; duration="
                    << duration << " s\n"
                    << "Execute this gripper target? [y/N] " << std::flush;
          std::string answer;
          if (!waitConsoleLine(answer)) {
            normal_exit_requested = !interrupted.load();
            break;
          }
          if (answer != "y" && answer != "Y" && answer != "yes" &&
              answer != "YES") {
            std::cout << "Gripper target cancelled.\n";
            continue;
          }
          if (!gripper_active) {
            // J7 already has a latched hold at its measured startup position.
            // Join it to the active group at that hold first, then update the
            // target so enabling can never introduce a position step.
            runtime.activate({7});
            gripper_active = true;
          }
          const bool unified_mit_gripper =
              options.backend == "high_torque" &&
              options.kinematics_control_mode == KinematicsControlMode::mit;
          if (gripper_mit_hold && !unified_mit_gripper) {
            // WIT motors retain their active control mode.  Recycling only J7
            // is required before returning from MIT contact hold to POS_VEL.
            // J1--J6 remain enabled and continue their existing hold.
            runtime.deactivate({7});
            gripper_active = false;
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
            runtime.activate({7});
            gripper_active = true;
            gripper_mit_hold = false;
          }
          gripper_target = target;
          gripper_contact_state = phase == "release" || phase == "emergency_release"
              ? "RELEASING" : "POSITIONING";
          if (unified_mit_gripper)
          {
            pending_gripper_mit_transition =
                std::array<double, 2>{commanded_gripper, target};
            try
            {
              complete = run_phase(
                  phase, commanded_hold, commanded_hold, duration,
                  nullptr, nullptr, false, true,
                  nullptr, nullptr, nullptr, nullptr, true);
            }
            catch (...)
            {
              pending_gripper_mit_transition.reset();
              throw;
            }
            pending_gripper_mit_transition.reset();
            gripper_mit_hold = true;
          }
          else
          {
            runtime.sendPositionVelocity(
                7, target, gripper_velocity_limit_rad_s);
            commanded_gripper = target;
            complete = run_phase(
                phase,
                commanded_hold, commanded_hold, duration,
                nullptr, nullptr, false, true,
                nullptr, nullptr, nullptr, nullptr, true);
          }
          if (!complete) break;
          const auto final_feedback = runtime.feedbackSnapshot();
          const auto found = final_feedback.find(7);
          if (found == final_feedback.end()) {
            throw std::runtime_error("J7 feedback disappeared after motion");
          }
          const auto actual = found->second.motion.position;
          const auto error = std::abs(actual - target);
          std::cout << "J7 gripper acceptance: target=" << target
                    << " actual=" << actual << " error=" << error
                    << " rad torque=" << found->second.motion.torque
                    << " Nm\n";
          if (error > 0.08) {
            throw std::runtime_error(
                "J7 did not reach the requested position tolerance");
          }
          commanded_gripper = target;
          gripper_contact_state = "IDLE";
        } catch (const std::exception& error) {
          std::cout << "Gripper target rejected: " << error.what()
                    << "\nCurrent hold remains active.\n";
        }
        continue;
      }

      const auto prefix = command_phase();
      try {
        const auto feedback = runtime.feedbackSnapshot();
        const auto start = armPositions(feedback);
        auto request = consoleTargetRequest(options, line);
        auto command_options = request.options;
        const auto draft_plan = makeKinematicsPlan(
            command_options, kinematics, start);
        const auto command_velocity_limits = jointVelocityLimits(command_options);
        std::optional<wit::control::JerkLimitedTransition>
            jerk_limited_transition;
        std::optional<SampledJointTransition> sampled_joint_transition;
        double command_duration = 0.0;
        KinematicsPlan plan = draft_plan;
        if (request.motion_kind == ConsoleMotionKind::move_linear)
        {
          sampled_joint_transition.emplace(
              makeCartesianJointTransition(
                  command_options, kinematics, commanded_hold,
                  draft_plan.requested_pose));
          command_duration = sampled_joint_transition->duration();
          plan.target = sampled_joint_transition->target();
          plan.target_pose = kinematics.forward(plan.target);
          plan.cartesian_error_m = posePositionError(
              plan.target_pose, plan.requested_pose);
          plan.orientation_error_rad = poseOrientationError(
              plan.target_pose, plan.requested_pose);
          if (plan.cartesian_error_m > 0.0005 ||
              plan.orientation_error_rad > 0.001)
          {
            throw std::runtime_error(
                "MoveL final IK verification exceeds 0.5 mm");
          }
        }
        else if (!request.tcp_velocity_limit_m_s &&
            options.posvel_jerk_limited_trajectory &&
            options.kinematics_control_mode ==
                KinematicsControlMode::position_velocity)
        {
          jerk_limited_transition.emplace(
              commanded_hold, draft_plan.target,
              *options.posvel_max_velocity_rad_s,
              *options.posvel_max_acceleration_rad_s2,
              *options.posvel_max_jerk_rad_s3,
              options.posvel_trajectory_minimum_duration_s);
          command_duration = jerk_limited_transition->duration();
        }
        else
        {
          command_duration =
              wit::control::MinimumJerkTransition::requiredDuration(
                  commanded_hold, draft_plan.target,
                  command_velocity_limits, options.move_duration_s,
                  request.acceleration_limit_rad_s2);
          if (request.tcp_velocity_limit_m_s)
          {
            // Retiming keeps the previously checked joint path and makes the
            // sampled peak TCP speed at least 2% below the requested limit.
            const auto peak = jointTransitionTcpSpeed(
                kinematics, commanded_hold, draft_plan.target, command_duration);
            command_duration *= std::max(1.0, 1.02 * peak / *request.tcp_velocity_limit_m_s);
            if (!std::isfinite(command_duration) || command_duration > 120.0)
            {
              throw std::invalid_argument("limited joint move would exceed 120 seconds");
            }
          }
        }
        command_options.move_duration_s = command_duration;
        if (request.motion_kind != ConsoleMotionKind::move_linear)
        {
          plan = makeKinematicsPlan(command_options, kinematics, start);
        }
        if (options.console_verbose) {
          printKinematicsPlan(command_options, plan);
        } else {
          printConsolePose("目标", plan);
        }
        if (options.console_verbose && sampled_joint_transition.has_value())
        {
          const wit::control::CartesianLinearTransition cartesian_summary(
              kinematics.forward(commanded_hold), plan.requested_pose,
              command_duration);
          std::cout << "  path: Cartesian straight line (MoveL)\n"
                    << "  Cartesian distance: " << std::fixed
                    << std::setprecision(3)
                    << cartesian_summary.translationDistance() * 1000.0
                    << " mm\n"
                    << "  orientation distance: "
                    << cartesian_summary.rotationDistance() << " rad\n"
                    << "  validated IK samples: "
                    << sampled_joint_transition->sampleCount() << '\n';
        }
        else if (options.console_verbose)
        {
          std::cout << "  path: joint-space point-to-point (MoveJ)\n";
        }
        std::cout << "  "
                  << (sampled_joint_transition ? "MoveL 直线" : "MoveJ 点到点")
                  << "，预计运动 " << std::fixed
                  << std::setprecision(3) << command_duration << " s\n"
                  << std::flush;
        if (interrupted.load()) break;

        const bool zero_transit_target =
            plan.target_kind == KinematicsTargetKind::joint_target &&
            std::all_of(
                plan.target.begin(), plan.target.end(),
                [](double value) { return std::abs(value) <= 1.0e-9; });
        // A new arm command starts with zero correction. The same bounded
        // correction state is retained through motion and settling. Zero is
        // a normal measured endpoint too: skipping its feedback loop left
        // J2/J3/J4 visibly away from home while the command was at zero.
        const auto previous_tracking_trim = tracking_compensation.trim();
        tracking_compensation.reset(6);
        bool command_vertical_guard_engaged = false;
        complete = run_phase(
            prefix + "_move", commanded_hold, plan.target,
            command_duration, nullptr,
            jerk_limited_transition.has_value()
                ? &*jerk_limited_transition
                : nullptr,
            true,
            true,
            &previous_tracking_trim,
            zero_transit_target ? nullptr : &plan.target_pose,
            sampled_joint_transition.has_value()
                ? &*sampled_joint_transition
                : nullptr,
            &command_vertical_guard_engaged);
        complete = complete && run_phase(
            prefix + "_settle", plan.target, plan.target,
            options.console_settle_timeout_s,
            zero_transit_target ? nullptr : &plan.target_pose,
            nullptr,
            true,
            true,
            nullptr,
            nullptr,
            nullptr,
            &command_vertical_guard_engaged);
        if (complete) commanded_hold = plan.target;
        if (complete && options.console_verbose) {
          const auto accuracy = measureEndpoint(
              kinematics, plan.target, plan.target_pose,
              runtime.feedbackSnapshot());
          printEndpointAccuracy("到位结果", accuracy);
        }
      } catch (const std::exception& error) {
        std::cout << "Target rejected: " << error.what()
                  << "\nCurrent hold remains active.\n";
      }
    }

    if (read_only_rpc_failed.load()) normal_exit_requested = true;
    const bool signal_exit_requested = termination_signals.load() == 1;
    if ((normal_exit_requested || signal_exit_requested) &&
        options.safe_home_on_console_exit && complete &&
        runtime.state() == wit::runtime::RuntimeState::active &&
        termination_signals.load() < 2) {
      try {
        // The first signal requests controlled exit. Clear the loop flag so
        // the shared transition executor can run; a second signal sets it
        // again and is observed by the abort callback.
        if (signal_exit_requested) interrupted.store(false);
        const auto homed = safe_home(
            "exit_safe_home", true, commanded_hold);
        if (!homed) {
          std::cerr
              << "Safe-home did not meet precision acceptance; disabling "
                 "J1-J6 before exit.\n";
        }
      } catch (const std::exception& error) {
        std::cerr << "Safe-home failed: " << error.what()
                  << "; disabling J1-J6 before exit.\n";
      }
    }

    interrupted.store(true);
    stop_read_only_rpc.store(true);
    if (read_only_rpc_thread.joinable()) read_only_rpc_thread.join();
    keep_heartbeat.store(false);
    if (heartbeat_thread.joinable()) heartbeat_thread.join();
    runtime.shutdown();
    log.flush();
    const auto metrics = runtime.loopMetrics();
    std::cout << "Interactive kinematics console stopped; J1-J6 disabled.\n"
              << "measured_rate_hz=" << std::fixed << std::setprecision(3)
              << metrics.measured_rate_hz
              << " deadline_misses=" << metrics.deadline_misses << '\n'
              << "CSV saved: " << log_path << '\n';
    if (read_only_rpc_error) std::rethrow_exception(read_only_rpc_error);
    if (!complete || termination_signals.load() > 0) return 130;
    return back_to_menu ? 10 : 0;
  } catch (...) {
    interrupted.store(true);
    stop_read_only_rpc.store(true);
    if (read_only_rpc_thread.joinable()) read_only_rpc_thread.join();
    keep_heartbeat.store(false);
    if (heartbeat_thread.joinable()) heartbeat_thread.join();
    runtime.shutdown();
    throw;
  }
}

#else

int runFkPreview(const Options&) {
  throw std::runtime_error(
      "witd was built without Pinocchio; rebuild with WIT_WITH_PINOCCHIO=ON");
}

int runKinematicsTest(const Options&) {
  throw std::runtime_error(
      "witd was built without Pinocchio; rebuild with WIT_WITH_PINOCCHIO=ON");
}

int runKinematicsConsole(const Options&) {
  throw std::runtime_error(
      "witd was built without Pinocchio; rebuild with WIT_WITH_PINOCCHIO=ON");
}

#endif

}  // namespace

int main(int argc, char** argv) {
  try {
    const auto options = parseOptions(argc, argv);
    if (options.mode == Mode::version) {
      std::cout << "witd 0.6.0\n";
      return 0;
    }
    if (options.mode == Mode::status || options.mode == Mode::self_test) {
      return runOffline(options);
    }
    if (options.mode == Mode::fk_preview) {
      return runFkPreview(options);
    }
    // Simulation is a motor backend, not a hardware session.  Do not take
    // serial/CAN ownership locks or probe /dev/ttyACM when witd is connected
    // to a localhost simulator bridge.
    if (options.use_simulator) {
      if (options.mode == Mode::monitor_disabled) {
        throw std::runtime_error(
            "use --serve --simulator for simulated telemetry; monitor-disabled is a serial handoff service");
      }
      if (options.mode == Mode::probe_disabled) {
        return runDisabledProbe(options);
      }
      if (options.mode == Mode::serve) {
        return runRpcServer(options);
      }
      if (options.mode == Mode::kinematics_test) {
        return runKinematicsTest(options);
      }
      if (options.mode == Mode::kinematics_console) {
        return runKinematicsConsole(options);
      }
      return runGravityTest(options);
    }
#ifndef _WIN32
    // Control sessions share these locks so existing multi-arm deployments
    // can run in parallel. A standalone observer runs only while none own a
    // bus, and releases it as soon as a control session requests ownership.
    HardwareSessionLock priority("control-intent");
    HardwareSessionLock hardware("hardware-session");
    if (options.mode == Mode::monitor_disabled) {
      if (options.backend != "high_torque") {
        throw std::runtime_error("失能监测目前只支持 HT 的只读状态查询");
      }
      const auto deployment = wit::runtime::witDeploymentProfile();
      if (options.device != deployment.device ||
          !sameFilesystemPath(
              options.vendor_config, deployment.vendor_config)) {
        throw std::runtime_error("失能监测须使用当前构建的 HT 通信配置");
      }
      const auto control_pending = [&priority] {
        if (!priority.tryLock(LOCK_EX)) return true;
        priority.unlock();
        return false;
      };
      if (control_pending() || !hardware.tryLock(LOCK_EX) || control_pending()) {
        return 2;
      }
      checkHighTorqueSerialAvailability(options.device);
      if (control_pending()) return 2;
      std::signal(SIGINT, onSignal);
      std::signal(SIGTERM, onSignal);
      return runRpcServer(options, control_pending);
    }

    const auto handoff_deadline = std::chrono::steady_clock::now() +
                                  std::chrono::seconds(8);
    // 设零确认期间独占仓库内的硬件会话，防止另一控制器同时启动。
    const bool exclusive_hardware =
        options.mode == Mode::motor_zero || options.mode == Mode::hardware_info;
    const auto hardware_lock = exclusive_hardware ? LOCK_EX : LOCK_SH;
    while (true) {
      if (priority.tryLock(LOCK_SH) && hardware.tryLock(hardware_lock)) break;
      if (std::chrono::steady_clock::now() >= handoff_deadline) {
        if (exclusive_hardware) {
          throw std::runtime_error(
              options.mode == Mode::motor_zero
                  ? "设零需要独占硬件，请先正常退出实机控制会话"
                  : "版本查询需要独占通信板，请先正常退出实机控制会话和厂家上位机");
        }
        throw std::runtime_error("等待失能监测释放串口超时");
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    if (options.backend == "high_torque") {
      // 检查在失能监测完成交接之后运行，避免把正常交接误报为串口冲突。
      checkHighTorqueSerialAvailability(options.device);
    }
#else
    if (options.mode == Mode::monitor_disabled) {
      throw std::runtime_error(
          "Windows 不启动独立失能监测；请使用常驻 witd --serve 读取状态");
    }
    WindowsHardwareSessionLock hardware;
    if (!hardware.tryLock()) {
      throw std::runtime_error(
          "HT 通信板已由另一个 WIT Runtime 占用，请先关闭旧会话");
    }
#endif
    if (options.mode == Mode::probe_disabled) {
      return runDisabledProbe(options);
    }
    if (options.mode == Mode::hardware_info) {
      if (options.backend != "high_torque" ||
          options.transport_type != "high_torque_sdk_serial") {
        throw std::runtime_error("版本查询仅支持当前 Wit_Rebot_HT 高擎后端");
      }
      const auto deployment = wit::runtime::witDeploymentProfile();
      if (options.device != deployment.device ||
          !sameFilesystemPath(
              options.vendor_config, deployment.vendor_config)) {
        throw std::runtime_error("版本查询须使用当前构建的 HT 通信配置");
      }
      auto hardware_backend = openHardware(options);
      hardware_backend->close();
      std::cout << "WIT hardware version query completed; no motor was enabled.\n";
      return 0;
    }
    if (options.mode == Mode::motor_zero) {
      return runMotorZero(options);
    }
    if (options.mode == Mode::serve) {
      return runRpcServer(options);
    }
    if (options.mode == Mode::kinematics_test) {
      return runKinematicsTest(options);
    }
    if (options.mode == Mode::kinematics_console) {
      return runKinematicsConsole(options);
    }
    return runGravityTest(options);
  } catch (const std::exception& error) {
    std::cerr << "witd: " << error.what() << '\n';
    usage(std::cerr);
    return 1;
  }
}

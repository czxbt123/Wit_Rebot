#include "wit/core/backend_factory.hpp"
#include "wit/core/dm_usb2can_serial.hpp"
#include "wit/control/gravity/gravity_feedforward.hpp"
#include "wit/control/interfaces/gravity_model.hpp"
#include "wit/control/interfaces/kinematics_model.hpp"
#include "wit/control/transition/minimum_jerk.hpp"
#include "wit/runtime/controlled_exit.hpp"
#include "wit/runtime/runtime.hpp"
#include "wit/runtime/local_rpc.hpp"
#include "wit/runtime/witd_service.hpp"
#include "wit/runtime/wit_profile.hpp"

#ifdef WIT_WITH_PINOCCHIO
#include "wit/pinocchio/gravity_model.hpp"
#include "wit/pinocchio/kinematics_model.hpp"
#endif

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cctype>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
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
#include <conio.h>
#else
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
  gravity_test,
  fk_preview,
  kinematics_test,
  kinematics_console,
  serve,
  version
};

enum class KinematicsControlMode { position_velocity, mit };
enum class ExitPolicy { disable, return_home };
enum class KinematicsTargetKind {
  relative_pose,
  absolute_pose,
  joint_target,
  joint_delta
};

struct Options {
  Mode mode{Mode::status};
  std::string instance_id{"wit_arm"};
  std::string backend{"wit"};
  std::string transport_type{"wit_usb2can_serial"};
  std::string device{"/dev/ttyACM0"};
  int baud{921600};
  double rate_hz{25.0};
  // Tracks whether --rate-hz was supplied. Offline self-test otherwise uses
  // the deployment control rate, while commissioning modes keep their own
  // configured default.
  bool rate_hz_explicit{false};
  double duration_s{10.0};
  int probe_timeout_ms{500};
  std::vector<std::uint8_t> motors{4};
  std::string urdf_path{WIT_DEFAULT_URDF_PATH};
  std::string log_dir{"logs/witd"};
  bool gravity_csv_log{false};
  ExitPolicy exit_policy{ExitPolicy::disable};
  bool confirm_supported{false};
  KinematicsControlMode kinematics_control_mode{
      KinematicsControlMode::position_velocity};
  double dx_m{0.005};
  double dy_m{0.0};
  double dz_m{0.0};
  bool relative_xyz_explicit{false};
  double move_duration_s{3.0};
  double settle_s{1.0};
  double console_settle_timeout_s{8.0};
  // Normal-exit safe-home speed. Python launchers override this from
  // WIT_commissioning/platform/commissioning.yaml.
  double safe_home_velocity_limit_rad_s{
      wit::runtime::kDefaultSafeHomeVelocityLimitRadS};
  bool safe_home_on_console_exit{false};
  double velocity_limit_rad_s{0.05};
  std::optional<std::vector<double>> joint_velocity_limits_rad_s;
  double max_joint_step_rad{0.08};
  double mit_kp{2.0};
  double mit_kd{1.0};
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
      << "  witd --serve [--instance-id wit_arm] [--backend wit|dm]\n"
      << "       [--transport wit_usb2can_serial]\n"
      << "       [--device /dev/ttyACM0] "
         "[--rpc-port 8765]\n"
      << "  witd --probe-disabled [--device /dev/ttyACM0] [--baud 921600]\n"
      << "  witd --gravity-test --confirm-supported --motors 4 "
         "[--rate-hz 25] [--duration-s 10] [--csv]\n"
      << "       [--exit-policy disable|home "
         "--safe-home-velocity-limit 0.2]\n"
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
      << "  witd --kinematics-console [--control-mode posvel|mit] "
         "[--rate-hz 200]\n"
      << "       [--move-duration-s 4 --settle-s 1] "
         "[--velocity-limit 0.05 | "
         "--joint-velocity-limits '0.5,0.5,0.5,1,1,1']\n"
      << "       [--console-settle-timeout-s 8] "
      << "[--safe-home-on-exit --safe-home-velocity-limit 0.2]\n"
      << "       [--max-joint-step 0.08 --mit-kp 2 --mit-kd 1] "
         "[--confirm-kinematics-console]\n"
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
    } else if (argument == "--device") {
      options.device = requireValue(argc, argv, index);
    } else if (argument == "--baud") {
      options.baud = std::stoi(requireValue(argc, argv, index));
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
    } else if (argument == "--log-dir") {
      options.log_dir = requireValue(argc, argv, index);
    } else if (argument == "--csv") {
      options.gravity_csv_log = true;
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
    } else if (argument == "--mit-kd") {
      options.mit_kd = std::stod(requireValue(argc, argv, index));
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
  if (options.backend != "wit" && options.backend != "dm")
  {
    throw std::invalid_argument("backend must be 'wit' or 'dm'");
  }
  if (options.transport_type != "wit_usb2can_serial")
  {
    throw std::invalid_argument("transport must be 'wit_usb2can_serial'");
  }
  if (options.duration_s < 0.0 || options.duration_s > 3600.0) {
    throw std::invalid_argument("duration-s must be in [0, 3600]");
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
        options.max_joint_step_rad > 0.20) {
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
  }
  if (options.mode == Mode::kinematics_console && has_motion_target) {
    throw std::invalid_argument(
        "kinematics-console receives targets from stdin, not command options");
  }
  return options;
}

wit::runtime::RuntimeConfig hardwareRuntimeConfig(double rate_hz) {
  const auto feedback_timeout_ms = static_cast<int>(
      std::max(50.0, std::ceil(3000.0 / rate_hz)));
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
  auto transport = std::make_unique<wit::core::DmUsb2CanClassicTransport>(
      options.device, options.baud);
  return wit::core::makeMotorBackend(options.backend, std::move(transport));
}

void configureProfiles(wit::runtime::RuntimeCore& runtime, bool include_j7);

int runRpcServer(const Options& options) {
  if (options.rpc_port < 1 || options.rpc_port > 65535) {
    throw std::invalid_argument("rpc-port must be in range 1..65535");
  }
  const auto deployment = wit::runtime::witDeploymentProfile();
  wit::runtime::RuntimeCore runtime(
      hardwareRuntimeConfig(deployment.control_rate_hz), openHardware(options));
  configureProfiles(runtime, true);
  runtime.start();
  wit::runtime::WitdService service(runtime, options.instance_id);
  wit::runtime::LocalRpcServer server(
      options.rpc_host, static_cast<std::uint16_t>(options.rpc_port));
  std::cout << "witd[" << options.instance_id << "] backend="
            << options.backend << " transport=" << options.transport_type
            << " owns " << options.device << " at "
            << deployment.control_rate_hz << " Hz; RPC listening on "
            << options.rpc_host << ':' << options.rpc_port << "\n";
  server.serve(
      [&service](std::uint64_t client_id, const std::string& request) {
        return service.handle(client_id, request);
      },
      [&service](std::uint64_t client_id) {
        service.clientDisconnected(client_id);
      }, interrupted);
  runtime.shutdown();
  return 0;
}

void configureProfiles(wit::runtime::RuntimeCore& runtime, bool include_j7) {
  const auto& profiles = wit::runtime::witAllJointProfiles();
  const auto count = include_j7 ? profiles.size() : profiles.size() - 1;
  for (std::size_t index = 0; index < count; ++index) {
    runtime.configureJoint(profiles[index].motor_id,
                           profiles[index].wire_limits,
                           profiles[index].safety_limits);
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
  wit::runtime::RuntimeCore runtime(hardwareRuntimeConfig(options.rate_hz),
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

std::vector<std::uint8_t> filteredEnableOrder(
    const std::vector<std::uint8_t>& selected) {
  std::vector<std::uint8_t> result;
  for (const auto motor_id : wit::runtime::witArmEnableOrder()) {
    if (std::find(selected.begin(), selected.end(), motor_id) !=
        selected.end()) {
      result.push_back(motor_id);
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
  for (int motor = 1; motor <= 6; ++motor) {
    output << ",j" << motor << "_status,j" << motor << "_q_rad,j"
           << motor << "_v_rad_s,j" << motor << "_tau_nm,j" << motor
           << "_mos_c,j" << motor << "_motor_c";
  }
  output << '\n';
  return path;
}

void appendGravityLog(
    std::ofstream& output, double elapsed,
    wit::runtime::RuntimeState state,
    const std::map<std::uint8_t, wit::runtime::RuntimeFeedback>& feedback) {
  output << std::setprecision(9) << elapsed << ','
         << wit::runtime::toString(state);
  for (std::uint8_t motor = 1; motor <= 6; ++motor) {
    const auto found = feedback.find(motor);
    if (found == feedback.end()) {
      output << ",,,,,,";
      continue;
    }
    const auto& value = found->second.motion;
    output << ',' << static_cast<int>(value.status_code) << ','
           << value.position << ',' << value.velocity << ',' << value.torque
           << ',' << value.mos_temperature_c << ','
           << value.motor_temperature_c;
  }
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
    std::ofstream* gravity_log,
    std::chrono::steady_clock::time_point gravity_started) {
  wit::runtime::ReturnHomeOptions exit_options;
  exit_options.motor_ids = options.motors;
  exit_options.home_positions.assign(options.motors.size(), 0.0);
  exit_options.velocity_limits_rad_s.assign(
      options.motors.size(), options.safe_home_velocity_limit_rad_s);
  exit_options.update_rate_hz = options.rate_hz;
  exit_options.disable_after = true;
  wit::runtime::ControlledExitExecutor executor(runtime);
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
  wit::runtime::RuntimeCore runtime(hardwareRuntimeConfig(options.rate_hz),
                                    openHardware(options));
  configureProfiles(runtime, false);
  auto controller =
      std::make_unique<wit::control::GravityClosedLoopController>(
          wit::runtime::witGravityControllerConfig(),
          std::make_unique<wit::pinocchio::PinocchioGravityModel>(
              options.urdf_path));
  runtime.attachGravityController(std::move(controller),
                                  wit::runtime::witArmMotorIds());
  runtime.start();
  const auto prepared = runtime.prepareGravityControl(
      std::chrono::milliseconds(options.probe_timeout_ms));
  std::cout << "Pre-enable disabled feedback verified:\n";
  printFeedback(prepared);

  std::ofstream log;
  std::optional<std::filesystem::path> log_path;
  if (options.gravity_csv_log) {
    log_path = openGravityLog(options, log);
  }
  std::cout << "Enabling selected motors at " << options.rate_hz << " Hz; "
            << (log_path ? "CSV: " + log_path->string()
                         : "CSV recording disabled")
            << '\n';
  runtime.activate(filteredEnableOrder(options.motors));

  interrupted.store(false);
  termination_signals.store(0);
  std::signal(SIGINT, onSignal);
  std::signal(SIGTERM, onSignal);
#ifndef _WIN32
  std::signal(SIGHUP, onSignal);
#endif
  const auto started = std::chrono::steady_clock::now();
  std::cout << "Gravity control active; periodic terminal telemetry is "
               "disabled. Enter q or press Ctrl+C for controlled exit.\n";
  auto next_log_flush = started + std::chrono::seconds(1);
  while (!interrupted.load()) {
    if (gravityQuitRequested()) {
      std::cout << "Gravity stop requested by q.\n";
      break;
    }
    const auto now = std::chrono::steady_clock::now();
    const auto elapsed = std::chrono::duration<double>(now - started).count();
    if (options.duration_s > 0.0 && elapsed >= options.duration_s) {
      break;
    }
    runtime.heartbeat(now);
    const auto state = runtime.state();
    if (log_path) {
      appendGravityLog(log, elapsed, state, runtime.feedbackSnapshot());
      if (now >= next_log_flush) {
        log.flush();
        next_log_flush = now + std::chrono::seconds(1);
      }
    }
    if (state == wit::runtime::RuntimeState::fault) {
      const auto fault = runtime.fault();
      runtime.shutdown();
      throw std::runtime_error("gravity-test fault: " + fault);
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  if (options.exit_policy == ExitPolicy::return_home &&
      runtime.state() == wit::runtime::RuntimeState::active &&
      termination_signals.load() < 2) {
    try {
      const auto accepted = runGravitySafeHome(
          runtime, options, log_path ? &log : nullptr, started);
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

double jointVelocityLimit(const Options& options, std::size_t index) {
  if (options.joint_velocity_limits_rad_s.has_value()) {
    return options.joint_velocity_limits_rad_s->at(index);
  }
  return options.velocity_limit_rad_s;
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
    const auto step = std::abs(plan.target[index] - plan.start[index]);
    plan.max_joint_step_rad = std::max(plan.max_joint_step_rad, step);
    const auto& limits = profiles.at(index).safety_limits;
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
    const auto peak_speed =
        1.875 * std::abs(plan.target[index] - plan.start[index]) /
        options.move_duration_s;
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
            << "FK/IK plan (motors remain disabled):\n"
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
  std::cout << "  maximum joint step: " << plan.max_joint_step_rad
            << " rad\n  peak quintic joint speed: "
            << plan.peak_command_speed_rad_s << " rad/s\n";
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
           << "_actual_rad,j" << motor << "_v_rad_s,j" << motor
           << "_tau_nm";
  }
  output << ",x_m,y_m,z_m\n";
  return path;
}

void appendKinematicsLog(
    std::ofstream& output, double elapsed, const std::string& phase,
    const std::vector<double>& target,
    const std::map<std::uint8_t, wit::runtime::RuntimeFeedback>& feedback,
    const wit::control::CartesianPose& actual_pose) {
  output << std::setprecision(9) << elapsed << ',' << phase;
  for (std::uint8_t motor = 1; motor <= 6; ++motor) {
    const auto found = feedback.find(motor);
    if (found == feedback.end()) {
      output << ',' << target[motor - 1] << ",,,";
      continue;
    }
    output << ',' << target[motor - 1] << ','
           << found->second.motion.position << ','
           << found->second.motion.velocity << ','
           << found->second.motion.torque;
  }
  output << ',' << actual_pose.translation[0] << ','
         << actual_pose.translation[1] << ','
         << actual_pose.translation[2] << '\n';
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
  constexpr double position_tolerance_m = 0.0005;
  constexpr double orientation_tolerance_rad = 0.01;
  return accuracy.joint_error_rad <= joint_tolerance_rad &&
         accuracy.position_error_m <= position_tolerance_m &&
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

int runFkPreview(const Options& options) {
  wit::pinocchio::PinocchioKinematicsModel kinematics(
      options.urdf_path, "end_link", 6);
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
  wit::runtime::RuntimeCore runtime(hardwareRuntimeConfig(options.rate_hz),
                                    openHardware(options));
  configureProfiles(runtime, false);
  runtime.start();
  try {
    const auto prepared = runtime.probeDisabledFeedback(
        wit::runtime::witArmMotorIds(),
        std::chrono::milliseconds(options.probe_timeout_ms));
    const auto start = armPositions(prepared);
    wit::pinocchio::PinocchioKinematicsModel kinematics(
        options.urdf_path, "end_link", 6);
    const auto plan = makeKinematicsPlan(options, kinematics, start);
    printKinematicsPlan(options, plan);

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
    const auto gravity_config = wit::runtime::witGravityControllerConfig();
    if (options.kinematics_control_mode == KinematicsControlMode::mit) {
      gravity_model =
          std::make_unique<wit::pinocchio::PinocchioGravityModel>(
              options.urdf_path);
      feedforward =
          std::make_unique<wit::control::GravityFeedforwardController>(
              gravity_config.torque_limits, gravity_config.j4_index);
    }

    for (std::size_t index = 0; index < 6; ++index) {
      const auto motor_id = static_cast<std::uint8_t>(index + 1);
      if (options.kinematics_control_mode ==
          KinematicsControlMode::position_velocity) {
        runtime.sendPositionVelocity(
            motor_id, plan.start[index], jointVelocityLimit(options, index));
      } else {
        wit::core::JointCommand command;
        command.motor_id = motor_id;
        command.mode = wit::core::ControlMode::mit;
        command.position = plan.start[index];
        command.velocity = 0.0;
        command.kp = options.mit_kp;
        command.kd = options.mit_kd;
        command.torque_ff = 0.0;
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

    auto run_phase = [&](const std::string& phase,
                         const std::vector<double>& from,
                         const std::vector<double>& to,
                         double duration) -> bool {
      const wit::control::MinimumJerkTransition transition(
          from, to, duration);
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
        const auto execution_elapsed =
            std::chrono::duration<double>(now - execution_started).count();

        std::vector<double> torque_ff(6, 0.0);
        if (options.kinematics_control_mode == KinematicsControlMode::mit) {
          std::vector<double> model_position(
              gravity_model->degreesOfFreedom(), 0.0);
          std::copy(actual.begin(), actual.end(), model_position.begin());
          const auto full_gravity = gravity_model->gravity(model_position);
          const std::vector<double> model_gravity(
              full_gravity.begin(), full_gravity.begin() + 6);
          const auto ramp = std::clamp(execution_elapsed / 1.0, 0.0, 1.0);
          auto scales = gravity_config.target_scales;
          for (auto& scale : scales) scale *= ramp;
          const auto bias = directionSafeBias(
              gravity_config.target_j4_bias_nm * ramp,
              model_gravity[gravity_config.j4_index]);
          torque_ff = feedforward->compute(
              model_gravity, scales, bias, 0.0);
        }

        for (std::size_t index = 0; index < 6; ++index) {
          const auto motor_id = static_cast<std::uint8_t>(index + 1);
          if (options.kinematics_control_mode ==
              KinematicsControlMode::position_velocity) {
            runtime.sendPositionVelocity(
                motor_id, target[index], jointVelocityLimit(options, index));
          } else {
            wit::core::JointCommand command;
            command.motor_id = motor_id;
            command.mode = wit::core::ControlMode::mit;
            command.position = target[index];
            command.velocity = target_velocity[index];
            command.kp = options.mit_kp;
            command.kd = options.mit_kd;
            command.torque_ff = torque_ff[index];
            runtime.sendMit(motor_id, command, profiles[index].wire_limits);
          }
        }
        runtime.heartbeat(now);
        const auto actual_pose = kinematics.forward(actual);
        appendKinematicsLog(
            log, execution_elapsed, phase, target, feedback, actual_pose);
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

    bool complete = run_phase("startup_hold", plan.start, plan.start, 1.0);
    complete = complete && run_phase(
        "outbound", plan.start, plan.target, options.move_duration_s);
    complete = complete && run_phase(
        "target_settle", plan.target, plan.target, options.settle_s);
    EndpointAccuracy target_accuracy;
    if (complete) {
      target_accuracy = measureEndpoint(
          kinematics, plan.target, plan.target_pose,
          runtime.feedbackSnapshot());
      printEndpointAccuracy("Target acceptance", target_accuracy);
    }
    complete = complete && run_phase(
        "return", plan.target, plan.start, options.move_duration_s);
    complete = complete && run_phase(
        "start_settle", plan.start, plan.start, options.settle_s);
    EndpointAccuracy return_accuracy;
    if (complete) {
      return_accuracy = measureEndpoint(
          kinematics, plan.start, plan.start_pose,
          runtime.feedbackSnapshot());
      printEndpointAccuracy("Return acceptance", return_accuracy);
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
    runtime.shutdown();
    log.flush();
    if (!complete) {
      std::cout << "Kinematics test interrupted; J1-J6 were disabled.\n"
                << "CSV saved: " << log_path << '\n';
      return 130;
    }
    const auto metrics = runtime.loopMetrics();
    const bool accuracy_passed = endpointPassed(target_accuracy) &&
                                 endpointPassed(return_accuracy);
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

Options consoleTargetOptions(const Options& base, const std::string& line) {
  constexpr double degrees_to_radians =
      0.01745329251994329576923690768489;
  Options target = base;
  target.joint_target.reset();
  target.joint_delta.reset();
  target.target_xyz.reset();
  target.target_rpy.reset();
  target.relative_xyz_explicit = false;

  std::istringstream input(line);
  std::string command;
  input >> command;
  if (command.empty()) {
    throw std::invalid_argument("empty command");
  }

  std::vector<double> values;
  if (command == "j" || command == "joint") {
    values = parseConsoleNumbers(input);
    if (values.size() != 6) {
      throw std::invalid_argument(
          "joint command requires 6 joint angles in degrees");
    }
    for (auto& value : values) value *= degrees_to_radians;
    target.joint_target = std::move(values);
    return target;
  }
  if (command == "jr" || command == "joint-rad") {
    values = parseConsoleNumbers(input);
    if (values.size() != 6) {
      throw std::invalid_argument(
          "joint-rad command requires 6 joint angles in radians");
    }
    target.joint_target = std::move(values);
    return target;
  }
  if (command == "d" || command == "delta") {
    values = parseConsoleNumbers(input);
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
    return target;
  }

  if (command == "p" || command == "pose") {
    values = parseConsoleNumbers(input);
  } else {
    // Three bare values are XYZ. Six bare values are J1..J6 in degrees.
    // A six-value Cartesian pose must use the explicit p/pose prefix.
    values = parseConsoleNumbers(input, command);
    if (values.size() == 6) {
      for (auto& value : values) value *= degrees_to_radians;
      target.joint_target = std::move(values);
      return target;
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
  return target;
}

void printKinematicsConsoleHelp() {
  std::cout
      << "\nWIT interactive FK/IK commands:\n"
      << "  state                         current joints and FK\n"
      << "  j J1 J2 J3 J4 J5 J6          absolute joints [degrees]\n"
      << "  J1 J2 J3 J4 J5 J6            same; bare 6 values are joints\n"
      << "  jr J1 J2 J3 J4 J5 J6         absolute joints [radians]\n"
      << "  x y z                         IK position [metres], keep orientation\n"
      << "  p x y z                       IK position, keep orientation\n"
      << "  p x y z roll pitch yaw        IK pose [metres, degrees]\n"
      << "  d dx dy dz                    relative XYZ step [metres]\n"
      << "  home                          slow minimum-jerk return to zero; keep enabled\n"
      << "  help                          show this help\n"
      << "  z                             safe-home, disable, return to upper menu\n"
      << "  q                             safe-home, disable, exit the program\n"
      << "  stop                          immediate disable and exit without motion\n"
      << "  Ctrl+C                        first: safe-home and disable; second: immediate disable\n"
      << "Each accepted target is previewed first. Type y before it moves.\n"
      << "Absolute joint and IK targets may span the configured URDF range; "
         "motion time is automatically extended to respect the joint "
         "velocity limits.\n"
      << "Absolute IK follows a joint-space quintic path, not a Cartesian "
         "straight line. Relative d steps remain <=20 mm.\n\n";
}

int runKinematicsConsole(const Options& options) {
  wit::runtime::RuntimeCore runtime(hardwareRuntimeConfig(options.rate_hz),
                                    openHardware(options));
  std::atomic_bool keep_heartbeat{false};
  std::thread heartbeat_thread;
  configureProfiles(runtime, false);
  runtime.start();
  try {
    const auto prepared = runtime.probeDisabledFeedback(
        wit::runtime::witArmMotorIds(),
        std::chrono::milliseconds(options.probe_timeout_ms));
    const auto initial = armPositions(prepared);
    wit::pinocchio::PinocchioKinematicsModel kinematics(
        options.urdf_path, "end_link", 6);
    const auto initial_pose = kinematics.forward(initial);
    std::cout << std::fixed << std::setprecision(6)
              << "WIT interactive kinematics console\n"
              << "  mode=" << kinematicsModeName(options.kinematics_control_mode)
              << " rate=" << options.rate_hz << " Hz\n"
              << "  current XYZ [m]=[" << initial_pose.translation[0] << ", "
              << initial_pose.translation[1] << ", "
              << initial_pose.translation[2] << "]\n";
    if (!options.confirm_kinematics_console) {
      runtime.shutdown();
      std::cout
          << "Read-only startup check complete; all J1-J6 remained disabled.\n"
          << "Use the commissioning launcher and explicitly confirm the "
             "real-arm session before enabling.\n";
      return 0;
    }

    const auto profiles = wit::runtime::witArmJointProfiles();
    std::unique_ptr<wit::pinocchio::PinocchioGravityModel> gravity_model;
    std::unique_ptr<wit::control::GravityFeedforwardController> feedforward;
    const auto gravity_config = wit::runtime::witGravityControllerConfig();
    if (options.kinematics_control_mode == KinematicsControlMode::mit) {
      gravity_model =
          std::make_unique<wit::pinocchio::PinocchioGravityModel>(
              options.urdf_path);
      feedforward =
          std::make_unique<wit::control::GravityFeedforwardController>(
              gravity_config.torque_limits, gravity_config.j4_index);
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
        command.position = initial[index];
        command.velocity = 0.0;
        command.kp = options.mit_kp;
        command.kd = options.mit_kd;
        command.torque_ff = 0.0;
        runtime.sendMit(motor_id, command, profiles[index].wire_limits);
      }
    }

    std::ofstream log;
    const auto log_path = openKinematicsLog(options, log);
    interrupted.store(false);
    termination_signals.store(0);
    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);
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
    auto next_report = execution_started;

    auto run_phase = [&](const std::string& phase,
                         const std::vector<double>& from,
                         const std::vector<double>& to,
                         double duration,
                         const wit::control::CartesianPose* settle_pose =
                             nullptr) -> bool {
      const wit::control::MinimumJerkTransition transition(
          from, to, duration);
      const auto phase_started = std::chrono::steady_clock::now();
      auto next_cycle = phase_started;
      std::size_t stable_cycles = 0;
      const auto required_stable_cycles = static_cast<std::size_t>(
          std::max(5.0, std::ceil(options.rate_hz * 0.10)));
      while (!interrupted.load()) {
        const auto now = std::chrono::steady_clock::now();
        const auto phase_elapsed =
            std::chrono::duration<double>(now - phase_started).count();
        const auto transition_sample = transition.sample(phase_elapsed);
        const auto& target = transition_sample.position;
        const auto& target_velocity = transition_sample.velocity;
        if (runtime.state() == wit::runtime::RuntimeState::fault) {
          throw std::runtime_error(
              "kinematics-console fault: " + runtime.fault());
        }
        const auto feedback = runtime.feedbackSnapshot();
        const auto actual = armPositions(feedback);
        const auto execution_elapsed =
            std::chrono::duration<double>(now - execution_started).count();

        std::vector<double> torque_ff(6, 0.0);
        if (options.kinematics_control_mode == KinematicsControlMode::mit) {
          std::vector<double> model_position(
              gravity_model->degreesOfFreedom(), 0.0);
          std::copy(actual.begin(), actual.end(), model_position.begin());
          const auto full_gravity = gravity_model->gravity(model_position);
          const std::vector<double> model_gravity(
              full_gravity.begin(), full_gravity.begin() + 6);
          const auto ramp = std::clamp(execution_elapsed / 1.0, 0.0, 1.0);
          auto scales = gravity_config.target_scales;
          for (auto& scale : scales) scale *= ramp;
          const auto bias = directionSafeBias(
              gravity_config.target_j4_bias_nm * ramp,
              model_gravity[gravity_config.j4_index]);
          torque_ff = feedforward->compute(model_gravity, scales, bias, 0.0);
        }

        for (std::size_t index = 0; index < 6; ++index) {
          const auto motor_id = static_cast<std::uint8_t>(index + 1);
          if (options.kinematics_control_mode ==
              KinematicsControlMode::position_velocity) {
            runtime.sendPositionVelocity(
                motor_id, target[index], jointVelocityLimit(options, index));
          } else {
            wit::core::JointCommand command;
            command.motor_id = motor_id;
            command.mode = wit::core::ControlMode::mit;
            command.position = target[index];
            command.velocity = target_velocity[index];
            command.kp = options.mit_kp;
            command.kd = options.mit_kd;
            command.torque_ff = torque_ff[index];
            runtime.sendMit(motor_id, command, profiles[index].wire_limits);
          }
        }
        runtime.heartbeat(now);
        const auto actual_pose = kinematics.forward(actual);
        appendKinematicsLog(
            log, execution_elapsed, phase, target, feedback, actual_pose);
        if (now >= next_report) {
          std::cout << "t=" << std::fixed << std::setprecision(2)
                    << execution_elapsed << "s " << phase
                    << " max|qerr|=" << std::setprecision(4)
                    << maximumPositionError(target, actual)
                    << " rad XYZ=[" << actual_pose.translation[0] << ","
                    << actual_pose.translation[1] << ","
                    << actual_pose.translation[2] << "]\n";
          log.flush();
          next_report = now + std::chrono::milliseconds(500);
        }
        if (settle_pose != nullptr) {
          double maximum_speed = 0.0;
          for (std::uint8_t motor_id = 1; motor_id <= 6; ++motor_id) {
            const auto found = feedback.find(motor_id);
            if (found != feedback.end()) {
              maximum_speed = std::max(
                  maximum_speed, std::abs(found->second.motion.velocity));
            }
          }
          const auto joint_error = maximumPositionError(to, actual);
          const auto position_error = posePositionError(
              actual_pose, *settle_pose);
          const auto orientation_error = poseOrientationError(
              actual_pose, *settle_pose);
          const bool settled =
              joint_error <= 0.01 && position_error <= 0.0005 &&
              orientation_error <= 0.01 && maximum_speed <= 0.02;
          stable_cycles = settled ? stable_cycles + 1 : 0;
          if (stable_cycles >= required_stable_cycles) {
            std::cout << "Target settled after " << std::fixed
                      << std::setprecision(3) << phase_elapsed
                      << " s: max|qerr|=" << joint_error
                      << " rad, position_error=" << position_error * 1000.0
                      << " mm, orientation_error=" << orientation_error
                      << " rad\n";
            return true;
          }
        }
        if (phase_elapsed >= duration) return true;
        next_cycle += std::chrono::duration_cast<
            std::chrono::steady_clock::duration>(period);
        std::this_thread::sleep_until(next_cycle);
      }
      return false;
    };

    auto safe_home = [&](const std::string& phase_prefix,
                         bool disable_after) -> bool {
      wit::runtime::ReturnHomeOptions exit_options;
      exit_options.motor_ids = wit::runtime::witArmMotorIds();
      exit_options.home_positions.assign(6, 0.0);
      exit_options.velocity_limits_rad_s.assign(
          6, options.safe_home_velocity_limit_rad_s);
      exit_options.update_rate_hz = options.rate_hz;
      exit_options.minimum_duration_s = 2.0;
      exit_options.settle_duration_s = 0.5;
      exit_options.acceptance_rad = 0.05;
      exit_options.disable_after = disable_after;
      auto next_home_report = std::chrono::steady_clock::now();
      std::cout << "Safe-home: minimum-jerk return to zero at <= "
                << std::fixed << std::setprecision(3)
                << options.safe_home_velocity_limit_rad_s
                << " rad/s. A second Ctrl+C disables immediately.\n";
      const auto result =
          wit::runtime::ControlledExitExecutor(runtime).returnHome(
              exit_options,
              [] { return termination_signals.load() >= 2; },
              [&] {
                const auto now = std::chrono::steady_clock::now();
                const auto feedback = runtime.feedbackSnapshot();
                const auto actual = armPositions(feedback);
                const auto actual_pose = kinematics.forward(actual);
                appendKinematicsLog(
                    log,
                    std::chrono::duration<double>(now - execution_started)
                        .count(),
                    phase_prefix, exit_options.home_positions, feedback,
                    actual_pose);
                if (now >= next_home_report) {
                  std::cout << phase_prefix << " max|q|="
                            << maximumPositionError(
                                   exit_options.home_positions, actual)
                            << " rad\n";
                  next_home_report = now + std::chrono::milliseconds(500);
                }
              });
      if (result.aborted) return false;
      std::cout << "Safe-home acceptance: max|q|="
                << result.maximum_error_rad << " rad, result="
                << (result.accepted ? "PASS" : "OUTSIDE_TOLERANCE")
                << "\n";
      return result.accepted;
    };

    // Smoothly establish the initial hold (and MIT gravity feed-forward)
    // before accepting a target from the user.
    bool complete = run_phase("startup_hold", initial, initial, 1.0);
    printKinematicsConsoleHelp();
    std::size_t command_index = 0;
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
        printKinematicsConsoleHelp();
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
            false);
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
        printKinematicsPlan(state_options, state_plan);
        continue;
      }

      try {
        const auto feedback = runtime.feedbackSnapshot();
        const auto start = armPositions(feedback);
        auto command_options = consoleTargetOptions(options, line);
        const auto draft_plan = makeKinematicsPlan(
            command_options, kinematics, start);
        std::vector<double> command_velocity_limits;
        command_velocity_limits.reserve(draft_plan.target.size());
        for (std::size_t index = 0; index < draft_plan.target.size(); ++index) {
          command_velocity_limits.push_back(
              jointVelocityLimit(options, index));
        }
        const auto command_duration =
            wit::control::MinimumJerkTransition::requiredDuration(
                draft_plan.start, draft_plan.target,
                command_velocity_limits, options.move_duration_s);
        command_options.move_duration_s = command_duration;
        const auto plan = makeKinematicsPlan(
            command_options, kinematics, start);
        printKinematicsPlan(command_options, plan);
        std::cout << "  automatic move duration: " << std::fixed
                  << std::setprecision(3) << command_duration << " s\n";
        std::cout << "Execute this target? [y/N] " << std::flush;
        std::string answer;
        if (!waitConsoleLine(answer)) {
          normal_exit_requested = !interrupted.load();
          break;
        }
        if (answer != "y" && answer != "Y" && answer != "yes" &&
            answer != "YES") {
          std::cout << "Target cancelled; current hold remains active.\n";
          continue;
        }

        ++command_index;
        const auto prefix = "command_" + std::to_string(command_index);
        complete = run_phase(
            prefix + "_move", plan.start, plan.target,
            command_duration);
        complete = complete && run_phase(
            prefix + "_settle", plan.target, plan.target,
            options.console_settle_timeout_s, &plan.target_pose);
        if (complete) {
          const auto accuracy = measureEndpoint(
              kinematics, plan.target, plan.target_pose,
              runtime.feedbackSnapshot());
          printEndpointAccuracy("Target acceptance", accuracy);
          if (!endpointPassed(accuracy)) {
            std::cout
                << "Target did not meet precision acceptance; it remains "
                   "held. Inspect the mechanism before another command.\n";
          }
        }
      } catch (const std::exception& error) {
        std::cout << "Target rejected: " << error.what()
                  << "\nCurrent hold remains active.\n";
      }
    }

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
        const auto homed = safe_home("exit_safe_home", true);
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
    if (!complete || termination_signals.load() > 0) return 130;
    return back_to_menu ? 10 : 0;
  } catch (...) {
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
    if (options.mode == Mode::probe_disabled) {
      return runDisabledProbe(options);
    }
    if (options.mode == Mode::serve) {
      return runRpcServer(options);
    }
    if (options.mode == Mode::fk_preview) {
      return runFkPreview(options);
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

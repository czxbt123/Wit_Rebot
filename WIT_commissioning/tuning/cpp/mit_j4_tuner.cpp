#include "wit/control/commissioning/mit_autotune.hpp"
#include "wit/control/gravity/gravity_feedforward.hpp"
#include "wit/control/transition/minimum_jerk.hpp"
#include "wit/core/backend/backend_factory.hpp"
#include "wit/core/transport/dm_usb2can_serial.hpp"
#include "wit/pinocchio/gravity_model.hpp"
#include "wit/runtime/controlled_exit.hpp"
#include "wit/runtime/runtime.hpp"
#include "wit/runtime/wit_profile.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace
{

std::atomic_uint termination_signals{0};

void onSignal(int)
{
  termination_signals.fetch_add(1);
}

struct Options
{
  std::uint8_t motor_id{4};
  std::string device{wit::runtime::witDeploymentProfile().device};
  int baud{wit::runtime::witDeploymentProfile().baud};
  double rate_hz{200.0};
  double target_a_rad{-0.1};
  double target_b_rad{-0.4};
  int rounds{8};
  double move_duration_s{6.0};
  double settle_duration_s{1.0};
  double hold_velocity_limit_rad_s{0.20};
  double j4_velocity_abort_rad_s{0.50};
  double j4_error_abort_rad{0.25};
  double j4_torque_abort_nm{3.0};
  // Optional fixed scale at target A. NaN keeps the legacy constant scale.
  double tau_scale_a{std::numeric_limits<double>::quiet_NaN()};
  // Fixed friction correction while returning from target B to target A.
  double return_bias_nm{0.0};
  // Slow outer-loop integral used only while holding an endpoint.
  double settle_ki_nm_per_rad_s{0.0};
  double settle_integral_limit_nm{0.10};
  double settle_velocity_nudge_rad_s{0.0};
  wit::control::MitAutotuneParameters initial{18.0, 2.0, 0.80, -0.196};
  wit::control::MitAutotuneBounds bounds;
  std::string urdf_path{WIT_DEFAULT_URDF_PATH};
  std::string log_dir{wit::runtime::witDeploymentProfile().log_root};
  bool confirm{false};
};

std::string requireValue(int argc, char** argv, int& index)
{
  if (index + 1 >= argc)
  {
    throw std::invalid_argument("missing value for " + std::string(argv[index]));
  }
  return argv[++index];
}

void usage(std::ostream& output)
{
  output
      << "usage: wit_mit_j4_tuner [options]\n"
      << "  --motor 3|4\n"
      << "  --device /dev/ttyACM0 --baud 921600 --rate-hz 200\n"
      << "  --target-a -0.1 --target-b -0.4 --rounds 8\n"
      << "  --move-duration-s 6 --settle-s 1\n"
      << "  --kp 18 --kd 2 --tau-scale 0.8 [--tau-scale-a 0.8]\n"
      << "  --j4-bias -0.196 --bias-min -0.5 --bias-max 0\n"
      << "  --return-bias 0.0\n"
      << "  --settle-ki 0.0 --integral-limit 0.1\n"
      << "  --settle-velocity-nudge 0.0\n"
      << "  --kp-min 8 --kp-max 20 --kd-min 0.5 --kd-max 3\n"
      << "  --tau-scale-min 0.6 --tau-scale-max 1.05\n"
      << "  --precision-error-rad 0.000765\n"
      << "  --confirm-mit-autotune\n\n"
      << "Without the confirmation flag this command only probes disabled "
         "feedback and prints the plan.\n";
}

Options parseOptions(int argc, char** argv)
{
  Options options;
  for (int index = 1; index < argc; ++index)
  {
    const std::string argument = argv[index];
    if (argument == "--device")
    {
      options.device = requireValue(argc, argv, index);
    }
    else if (argument == "--motor")
    {
      options.motor_id = static_cast<std::uint8_t>(
          std::stoi(requireValue(argc, argv, index)));
    }
    else if (argument == "--baud")
    {
      options.baud = std::stoi(requireValue(argc, argv, index));
    }
    else if (argument == "--rate-hz")
    {
      options.rate_hz = std::stod(requireValue(argc, argv, index));
    }
    else if (argument == "--target-a")
    {
      options.target_a_rad = std::stod(requireValue(argc, argv, index));
    }
    else if (argument == "--target-b")
    {
      options.target_b_rad = std::stod(requireValue(argc, argv, index));
    }
    else if (argument == "--rounds")
    {
      options.rounds = std::stoi(requireValue(argc, argv, index));
    }
    else if (argument == "--move-duration-s")
    {
      options.move_duration_s = std::stod(requireValue(argc, argv, index));
    }
    else if (argument == "--settle-s")
    {
      options.settle_duration_s =
          std::stod(requireValue(argc, argv, index));
    }
    else if (argument == "--kp")
    {
      options.initial.kp = std::stod(requireValue(argc, argv, index));
    }
    else if (argument == "--kd")
    {
      options.initial.kd = std::stod(requireValue(argc, argv, index));
    }
    else if (argument == "--tau-scale")
    {
      options.initial.gravity_scale =
          std::stod(requireValue(argc, argv, index));
    }
    else if (argument == "--tau-scale-a")
    {
      options.tau_scale_a = std::stod(requireValue(argc, argv, index));
    }
    else if (argument == "--j4-bias")
    {
      options.initial.directional_bias_nm =
          std::stod(requireValue(argc, argv, index));
    }
    else if (argument == "--return-bias")
    {
      options.return_bias_nm =
          std::stod(requireValue(argc, argv, index));
    }
    else if (argument == "--settle-ki")
    {
      options.settle_ki_nm_per_rad_s =
          std::stod(requireValue(argc, argv, index));
    }
    else if (argument == "--integral-limit")
    {
      options.settle_integral_limit_nm =
          std::stod(requireValue(argc, argv, index));
    }
    else if (argument == "--settle-velocity-nudge")
    {
      options.settle_velocity_nudge_rad_s =
          std::stod(requireValue(argc, argv, index));
    }
    else if (argument == "--kp-min")
    {
      options.bounds.kp_min = std::stod(requireValue(argc, argv, index));
    }
    else if (argument == "--kp-max")
    {
      options.bounds.kp_max = std::stod(requireValue(argc, argv, index));
    }
    else if (argument == "--kd-min")
    {
      options.bounds.kd_min = std::stod(requireValue(argc, argv, index));
    }
    else if (argument == "--kd-max")
    {
      options.bounds.kd_max = std::stod(requireValue(argc, argv, index));
    }
    else if (argument == "--tau-scale-min")
    {
      options.bounds.gravity_scale_min =
          std::stod(requireValue(argc, argv, index));
    }
    else if (argument == "--tau-scale-max")
    {
      options.bounds.gravity_scale_max =
          std::stod(requireValue(argc, argv, index));
    }
    else if (argument == "--bias-min")
    {
      options.bounds.directional_bias_min_nm =
          std::stod(requireValue(argc, argv, index));
    }
    else if (argument == "--bias-max")
    {
      options.bounds.directional_bias_max_nm =
          std::stod(requireValue(argc, argv, index));
    }
    else if (argument == "--precision-error-rad")
    {
      options.bounds.precision_target_error_rad =
          std::stod(requireValue(argc, argv, index));
    }
    else if (argument == "--confirm-j4-mit-autotune" ||
             argument == "--confirm-mit-autotune")
    {
      options.confirm = true;
    }
    else if (argument == "--help" || argument == "-h")
    {
      usage(std::cout);
      std::exit(0);
    }
    else
    {
      throw std::invalid_argument("unknown option: " + argument);
    }
  }
  return options;
}

void validateOptions(const Options& options)
{
  const auto finite = [](double value) { return std::isfinite(value); };
  if (options.device.empty() || options.baud <= 0)
  {
    throw std::invalid_argument("device and baud must be valid");
  }
  if (!finite(options.rate_hz) || options.rate_hz != 200.0)
  {
    throw std::invalid_argument("J4 autotune is locked to 200 Hz");
  }
  if (options.motor_id != 3 && options.motor_id != 4)
  {
    throw std::invalid_argument("MIT autotune supports motor 3 or 4");
  }
  const auto target_b_is_valid = options.target_b_rad == -0.4 ||
      (options.motor_id == 4 && options.target_b_rad == -0.5);
  if (!finite(options.target_a_rad) || !finite(options.target_b_rad) ||
      options.target_a_rad != -0.1 || !target_b_is_valid)
  {
    throw std::invalid_argument(
        "MIT autotune targets must be J3 -0.1/-0.4 or J4 "
        "-0.1/-0.4 (legacy -0.5 also accepted) rad");
  }
  if (options.rounds < 1 || options.rounds > 10)
  {
    throw std::invalid_argument("rounds must be in [1, 10]");
  }
  if (!finite(options.move_duration_s) || options.move_duration_s < 2.0 ||
      options.move_duration_s > 10.0 ||
      !finite(options.settle_duration_s) ||
      options.settle_duration_s < 0.5 ||
      options.settle_duration_s > 5.0)
  {
    throw std::invalid_argument(
        "move-duration-s must be in [2,10], settle-s in [0.5,5]");
  }
  if (options.initial.kp < options.bounds.kp_min ||
      options.initial.kp > options.bounds.kp_max ||
      options.initial.kd < options.bounds.kd_min ||
      options.initial.kd > options.bounds.kd_max ||
      options.initial.gravity_scale < options.bounds.gravity_scale_min ||
      options.initial.gravity_scale > options.bounds.gravity_scale_max ||
      options.initial.directional_bias_nm <
          options.bounds.directional_bias_min_nm ||
      options.initial.directional_bias_nm >
          options.bounds.directional_bias_max_nm)
  {
    throw std::invalid_argument("initial MIT parameters exceed tune bounds");
  }
  if (finite(options.tau_scale_a) &&
      (options.tau_scale_a < 0.0 || options.tau_scale_a > 2.0))
  {
    throw std::invalid_argument("tau-scale-a must be in [0, 2]");
  }
  if (!finite(options.return_bias_nm) ||
      std::abs(options.return_bias_nm) > 1.0)
  {
    throw std::invalid_argument("return-bias must be in [-1, 1] N.m");
  }
  if (!finite(options.settle_ki_nm_per_rad_s) ||
      options.settle_ki_nm_per_rad_s < 0.0 ||
      options.settle_ki_nm_per_rad_s > 50.0 ||
      !finite(options.settle_integral_limit_nm) ||
      options.settle_integral_limit_nm < 0.0 ||
      options.settle_integral_limit_nm > 1.0 ||
      !finite(options.settle_velocity_nudge_rad_s) ||
      options.settle_velocity_nudge_rad_s < 0.0 ||
      options.settle_velocity_nudge_rad_s > 0.05)
  {
    throw std::invalid_argument(
        "settle-ki [0,50], integral-limit [0,1], velocity nudge [0,0.05]");
  }
  // Constructing the tuner validates every bound and step.
  static_cast<void>(wit::control::MitAutotuner(options.bounds));
}

wit::runtime::RuntimeConfig runtimeConfig(const Options& options)
{
  wit::runtime::RuntimeConfig config;
  config.hardware_enabled = true;
  config.watchdog_timeout = std::chrono::milliseconds(150);
  config.control_rate_hz = options.rate_hz;
  config.feedback_timeout = std::chrono::milliseconds(50);
  config.feedback_startup_grace = std::chrono::milliseconds(500);
  config.max_receive_frames_per_cycle = 64;
  return config;
}

std::unique_ptr<wit::core::IMotorBackend> openHardware(
    const Options& options)
{
  auto transport = std::make_unique<wit::core::DmUsb2CanSerialTransport>(
      options.device, options.baud);
  return wit::core::makeMotorBackend("wit", std::move(transport));
}

void configureProfiles(wit::runtime::RuntimeCore& runtime)
{
  for (const auto& profile : wit::runtime::witArmJointProfiles())
  {
    runtime.configureJoint(
        profile.motor_id, profile.wire_limits, profile.safety_limits,
        {profile.direction, profile.zero_offset_rad});
  }
}

std::vector<double> armPositions(
    const std::map<std::uint8_t, wit::runtime::RuntimeFeedback>& feedback)
{
  std::vector<double> result;
  result.reserve(6);
  for (std::uint8_t motor_id = 1; motor_id <= 6; ++motor_id)
  {
    const auto found = feedback.find(motor_id);
    if (found == feedback.end())
    {
      throw std::runtime_error("MIT autotune feedback is incomplete");
    }
    result.push_back(found->second.motion.position);
  }
  return result;
}

double directionSafeBias(double requested, double model_torque)
{
  if (requested == 0.0 || model_torque == 0.0 ||
      std::signbit(requested) != std::signbit(model_torque))
  {
    return 0.0;
  }
  return requested * std::min(1.0, std::abs(model_torque) / 2.0);
}

struct RoundAccumulator
{
  void beginSettle()
  {
    previous_settle_sign = 0;
  }

  void add(double target, double actual, double velocity, double torque,
           double model_gravity, double estimated_command_torque,
           double direction,
           bool settle, double torque_limit)
  {
    const auto error = target - actual;
    squared_error += error * error;
    ++sample_count;
    peak_absolute_error = std::max(peak_absolute_error, std::abs(error));
    peak_absolute_velocity =
        std::max(peak_absolute_velocity, std::abs(velocity));
    peak_absolute_torque =
        std::max(peak_absolute_torque, std::abs(torque));
    torque_saturated = torque_saturated ||
        std::abs(estimated_command_torque) >= torque_limit * 0.98 ||
        std::abs(torque) >= torque_limit * 0.98;

    if (!settle)
    {
      return;
    }
    // Only classify overshoot after the trajectory has reached its endpoint.
    // Starting-point static error is not a dynamic overshoot event.
    peak_overshoot = std::max(
        peak_overshoot, std::max(0.0, direction * (actual - target)));
    settle_signed_error += error;
    settle_absolute_error += std::abs(error);
    settle_model_gravity += model_gravity;
    ++settle_count;
    if (direction < 0.0)
    {
      target_b_signed_error += error;
      target_b_absolute_error += std::abs(error);
      target_b_model_gravity += model_gravity;
      ++target_b_count;
    }
    else if (direction > 0.0)
    {
      target_a_signed_error += error;
      target_a_absolute_error += std::abs(error);
      ++target_a_count;
    }
    const auto sign = error > 0.002 ? 1 : (error < -0.002 ? -1 : 0);
    if (sign != 0 && previous_settle_sign != 0 &&
        sign != previous_settle_sign)
    {
      ++zero_crossings;
    }
    if (sign != 0)
    {
      previous_settle_sign = sign;
    }
  }

  wit::control::MitAutotuneMetrics metrics() const
  {
    if (sample_count == 0 || settle_count == 0 || target_a_count == 0 ||
        target_b_count == 0)
    {
      throw std::runtime_error("MIT autotune produced no analysis samples");
    }
    wit::control::MitAutotuneMetrics value;
    value.mean_signed_settle_error_rad =
        settle_signed_error / static_cast<double>(settle_count);
    value.mean_absolute_settle_error_rad =
        settle_absolute_error / static_cast<double>(settle_count);
    value.tracking_rmse_rad =
        std::sqrt(squared_error / static_cast<double>(sample_count));
    value.peak_absolute_error_rad = peak_absolute_error;
    value.peak_overshoot_rad = peak_overshoot;
    value.peak_absolute_velocity_rad_s = peak_absolute_velocity;
    value.peak_absolute_torque_nm = peak_absolute_torque;
    value.mean_model_gravity_nm =
        settle_model_gravity / static_cast<double>(settle_count);
    value.target_b_mean_signed_error_rad =
        target_b_signed_error / static_cast<double>(target_b_count);
    value.target_b_mean_absolute_error_rad =
        target_b_absolute_error / static_cast<double>(target_b_count);
    value.target_b_mean_model_gravity_nm =
        target_b_model_gravity / static_cast<double>(target_b_count);
    value.error_zero_crossings = zero_crossings;
    value.torque_saturated = torque_saturated;
    return value;
  }

  double targetAMeanSignedError() const
  {
    if (target_a_count == 0)
    {
      throw std::runtime_error("MIT autotune produced no target-A samples");
    }
    return target_a_signed_error / static_cast<double>(target_a_count);
  }

  double targetAMeanAbsoluteError() const
  {
    if (target_a_count == 0)
    {
      throw std::runtime_error("MIT autotune produced no target-A samples");
    }
    return target_a_absolute_error / static_cast<double>(target_a_count);
  }

  double squared_error{};
  std::size_t sample_count{};
  double settle_signed_error{};
  double settle_absolute_error{};
  double settle_model_gravity{};
  std::size_t settle_count{};
  double target_b_signed_error{};
  double target_b_absolute_error{};
  double target_b_model_gravity{};
  std::size_t target_b_count{};
  double target_a_signed_error{};
  double target_a_absolute_error{};
  std::size_t target_a_count{};
  double peak_absolute_error{};
  double peak_absolute_velocity{};
  double peak_absolute_torque{};
  double peak_overshoot{};
  std::size_t zero_crossings{};
  int previous_settle_sign{};
  bool torque_saturated{false};
};

std::filesystem::path openLog(const Options& options, std::ofstream& output)
{
  std::filesystem::create_directories(options.log_dir);
  const auto stamp = std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::system_clock::now().time_since_epoch()).count();
  const auto path = std::filesystem::path(options.log_dir) /
                    ("witd_mit_j" + std::to_string(options.motor_id) +
                     "_autotune_" + std::to_string(stamp) +
                     ".csv");
  output.open(path);
  if (!output)
  {
    throw std::runtime_error("cannot create MIT autotune CSV log");
  }
  const auto joint = "j" + std::to_string(options.motor_id);
  output
      << "elapsed_s,round,phase," << joint << "_target_rad," << joint
      << "_actual_rad," << joint << "_error_rad," << joint
      << "_target_velocity_rad_s," << joint << "_actual_velocity_rad_s,"
      << joint << "_feedback_torque_nm," << joint << "_model_gravity_nm,"
      << joint << "_tau_scale," << joint << "_tff_nm," << joint
      << "_estimated_command_torque_nm," << joint << "_kp," << joint
      << "_kd," << joint << "_directional_bias_nm," << joint
      << "_return_bias_nm," << joint << "_settle_integral_nm," << joint
      << "_mos_c," << joint << "_motor_c\n";
  return path;
}

void appendLog(std::ofstream& output, double elapsed, int round,
               const std::string& phase, double target, double actual,
               double target_velocity, double actual_velocity,
               double feedback_torque, double model_gravity,
               const wit::control::MitAutotuneParameters& parameters,
               double return_bias_nm,
               double effective_gravity_scale, double tff,
               double estimated_command_torque, double settle_integral_nm,
               double mos, double motor)
{
  output << std::setprecision(9) << elapsed << ',' << round << ',' << phase
         << ',' << target << ',' << actual << ',' << target - actual << ','
         << target_velocity << ',' << actual_velocity << ','
         << feedback_torque << ',' << model_gravity << ','
         << effective_gravity_scale << ',' << tff << ','
         << estimated_command_torque << ',' << parameters.kp << ','
         << parameters.kd << ',' << parameters.directional_bias_nm << ','
         << return_bias_nm << ',' << settle_integral_nm << ',' << mos << ','
         << motor << '\n';
}

void printMetrics(int round,
                  const wit::control::MitAutotuneMetrics& value)
{
  std::cout << std::fixed << std::setprecision(6)
            << "Round " << round
            << " metrics: settle_abs="
            << value.mean_absolute_settle_error_rad
            << " rad settle_signed=" << value.mean_signed_settle_error_rad
            << " rad RMSE=" << value.tracking_rmse_rad
            << " rad overshoot=" << value.peak_overshoot_rad
            << " rad crossings=" << value.error_zero_crossings
            << " peak_v=" << value.peak_absolute_velocity_rad_s
            << " rad/s peak_tau=" << value.peak_absolute_torque_nm
            << " N.m model_g=" << value.mean_model_gravity_nm
            << " N.m target_b_error="
            << value.target_b_mean_signed_error_rad << " rad\n";
}

int run(const Options& options)
{
  wit::runtime::RuntimeCore runtime(
      runtimeConfig(options), openHardware(options));
  configureProfiles(runtime);
  runtime.start();
  try
  {
    const auto prepared = runtime.probeDisabledFeedback(
        wit::runtime::witArmMotorIds(), std::chrono::milliseconds(1000));
    const auto initial_positions = armPositions(prepared);
    const auto profiles = wit::runtime::witArmJointProfiles();
    const auto joint_index = static_cast<std::size_t>(options.motor_id - 1);
    const auto& joint_profile = profiles.at(joint_index);
    if (options.target_b_rad < joint_profile.safety_limits.position_min ||
        options.target_a_rad > joint_profile.safety_limits.position_max)
    {
      throw std::runtime_error("MIT autotune target exceeds configured limits");
    }

    std::cout << std::fixed << std::setprecision(4)
              << "J" << static_cast<int>(options.motor_id)
              << " MIT autotune plan (motors remain disabled)\n"
              << "  current J" << static_cast<int>(options.motor_id) << ": "
              << initial_positions[joint_index] << " rad\n"
              << "  cycle: " << options.target_a_rad << " <-> "
              << options.target_b_rad << " rad\n"
              << "  rate: " << options.rate_hz << " Hz, rounds: "
              << options.rounds << "\n"
              << "  initial: Kp=" << options.initial.kp
              << " Kd=" << options.initial.kd
              << " tau_scale_b=" << options.initial.gravity_scale
              << " tau_scale_a="
              << (std::isfinite(options.tau_scale_a)
                      ? options.tau_scale_a
                      : options.initial.gravity_scale)
              << " directional_bias=" << options.initial.directional_bias_nm
              << " return_bias=" << options.return_bias_nm
              << " settle_ki=" << options.settle_ki_nm_per_rad_s
              << " integral_limit=" << options.settle_integral_limit_nm
              << " velocity_nudge="
              << options.settle_velocity_nudge_rad_s
              << " rad/s\n"
              << "  selected joint: MIT + dynamic TFF; other joints: "
                 "POS_VEL hold\n";
    if (!options.confirm)
    {
      runtime.shutdown();
      std::cout << "Preview complete: J1-J6 remained disabled.\n";
      return 0;
    }

    wit::pinocchio::PinocchioGravityModel gravity_model(options.urdf_path);
    const auto gravity_config = wit::runtime::witGravityControllerConfig();
    wit::control::GravityFeedforwardController feedforward(
        gravity_config.torque_limits, gravity_config.j4_index);
    wit::control::MitAutotuner tuner(options.bounds);
    auto parameters = options.initial;
    auto return_bias_nm = options.return_bias_nm;

    // Preload POS_VEL holds and one selected-joint MIT hold before enabling.
    for (std::size_t index = 0; index < profiles.size(); ++index)
    {
      if (index == joint_index)
      {
        wit::core::JointCommand command;
        command.motor_id = options.motor_id;
        command.mode = wit::core::ControlMode::mit;
        command.position = initial_positions[joint_index];
        command.kp = parameters.kp;
        command.kd = parameters.kd;
        runtime.sendMit(
            options.motor_id, command, profiles[index].wire_limits);
      }
      else
      {
        runtime.sendPositionVelocity(
            profiles[index].motor_id, initial_positions[index],
            options.hold_velocity_limit_rad_s);
      }
    }

    std::ofstream log;
    const auto log_path = openLog(options, log);
    termination_signals.store(0);
    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);
    runtime.activate(wit::runtime::witArmEnableOrder());
    const auto execution_started = std::chrono::steady_clock::now();
    const auto period = std::chrono::duration<double>(1.0 / options.rate_hz);
    auto next_report = execution_started;

    auto commandPhase = [&](int round, const std::string& phase,
                            double from, double to, double duration,
                            bool settle, RoundAccumulator* accumulator,
                            double scale_ramp = 1.0,
                            double analysis_direction = 0.0) -> bool
    {
      const wit::control::MinimumJerkTransition transition(
          {from}, {to}, duration);
      const auto phase_started = std::chrono::steady_clock::now();
      auto next_cycle = phase_started;
      auto previous_integral_update = phase_started;
      double settle_integral_nm = 0.0;
      const auto direction = analysis_direction != 0.0
          ? analysis_direction
          : (to >= from ? 1.0 : -1.0);
      while (termination_signals.load() == 0)
      {
        const auto now = std::chrono::steady_clock::now();
        if (runtime.state() == wit::runtime::RuntimeState::fault)
        {
          throw std::runtime_error("MIT autotune fault: " + runtime.fault());
        }
        const auto phase_elapsed =
            std::chrono::duration<double>(now - phase_started).count();
        const auto sample = transition.sample(phase_elapsed);
        const auto feedback = runtime.feedbackSnapshot();
        const auto positions = armPositions(feedback);
        const auto found = feedback.find(options.motor_id);
        const auto& actual = found->second.motion;
        const auto target = sample.position[0];
        const auto error = target - actual.position;
        auto target_velocity = sample.velocity[0];
        // A tiny velocity term helps cross static friction at an endpoint.
        // It is removed as soon as the encoder enters the precision band.
        if (settle &&
            std::abs(error) > options.bounds.precision_target_error_rad)
        {
          target_velocity = std::copysign(
              options.settle_velocity_nudge_rad_s, error);
        }
        const auto integral_dt = std::clamp(
            std::chrono::duration<double>(
                now - previous_integral_update).count(),
            0.0, 0.02);
        previous_integral_update = now;
        if (settle &&
            std::abs(error) > options.bounds.precision_target_error_rad)
        {
          settle_integral_nm = std::clamp(
              settle_integral_nm +
                  options.settle_ki_nm_per_rad_s * error * integral_dt,
              -options.settle_integral_limit_nm,
              options.settle_integral_limit_nm);
        }

        std::vector<double> model_position(
            gravity_model.degreesOfFreedom(), 0.0);
        std::copy(positions.begin(), positions.end(), model_position.begin());
        const auto model_gravity_all = gravity_model.gravity(model_position);
        const auto model_gravity = model_gravity_all.at(joint_index);
        auto scales = gravity_config.target_scales;
        // J3's measured gravity mismatch changes substantially across this
        // commissioning stroke. Interpolate two endpoint scales against the
        // commanded position; omitting --tau-scale-a keeps a constant scale.
        const auto scale_a = std::isfinite(options.tau_scale_a)
            ? options.tau_scale_a
            : parameters.gravity_scale;
        const auto endpoint_progress = std::clamp(
            (sample.position[0] - options.target_a_rad) /
                (options.target_b_rad - options.target_a_rad),
            0.0, 1.0);
        const auto effective_gravity_scale =
            (scale_a + (parameters.gravity_scale - scale_a) *
                endpoint_progress) * scale_ramp;
        scales[joint_index] = effective_gravity_scale;
        // Use independent feedforward corrections for the two directions.
        // This avoids forcing one friction/load compensation to fit both
        // endpoint approaches.
        const auto selected_joint_bias = direction < 0.0
            ? directionSafeBias(
                  parameters.directional_bias_nm * scale_ramp,
                  model_gravity)
            : return_bias_nm * scale_ramp;
        const std::vector<double> model_six(
            model_gravity_all.begin(), model_gravity_all.begin() + 6);
        // GravityFeedforwardController's legacy bias input targets J4 only.
        // Add the commissioning correction after the six-axis calculation so
        // --motor 3 and --motor 4 both tune the selected joint.
        const auto nominal_tff = feedforward.compute(
            model_six, scales, 0.0, 0.0).at(joint_index);
        const auto torque_limit =
            gravity_config.torque_limits.at(joint_index);
        const auto tff = std::clamp(
            nominal_tff + selected_joint_bias + settle_integral_nm,
            -torque_limit, torque_limit);
        const auto estimated_command_torque =
            parameters.kp * error +
            parameters.kd * (target_velocity - actual.velocity) + tff;
        // Use the motor-reported velocity here. Differentiating quantized
        // position feedback can create isolated false spikes; the
        // RuntimeCore joint limit remains an independent hard safety layer.
        if (std::abs(actual.velocity) > options.j4_velocity_abort_rad_s ||
            std::abs(error) > options.j4_error_abort_rad ||
            std::abs(actual.torque) > torque_limit ||
            std::abs(estimated_command_torque) >
                torque_limit)
        {
          std::ostringstream message;
          message << "J" << static_cast<int>(options.motor_id)
                  << " autotune safety threshold exceeded: speed="
                  << actual.velocity << " rad/s error=" << error
                  << " rad feedback_tau=" << actual.torque
                  << " N.m estimated_tau=" << estimated_command_torque
                  << " N.m";
          throw std::runtime_error(message.str());
        }

        wit::core::JointCommand command;
        command.motor_id = options.motor_id;
        command.mode = wit::core::ControlMode::mit;
        command.position = target;
        command.velocity = target_velocity;
        command.kp = parameters.kp;
        command.kd = parameters.kd;
        command.torque_ff = tff;
        runtime.sendMit(
            options.motor_id, command, joint_profile.wire_limits);
        runtime.heartbeat(now);

        const auto elapsed =
            std::chrono::duration<double>(now - execution_started).count();
        appendLog(log, elapsed, round, phase, target, actual.position,
                  target_velocity, actual.velocity, actual.torque,
                  model_gravity, parameters, return_bias_nm,
                  effective_gravity_scale, tff, estimated_command_torque,
                  settle_integral_nm,
                  actual.mos_temperature_c, actual.motor_temperature_c);
        if (accumulator != nullptr)
        {
          // Judge endpoint precision only after the settling transient. This
          // keeps friction breakaway time out of the final accuracy average.
          const auto endpoint_window =
              settle && phase_elapsed >= duration * 0.5;
          accumulator->add(
              target, actual.position, actual.velocity, actual.torque,
              model_gravity, estimated_command_torque, direction,
              endpoint_window,
              gravity_config.torque_limits[joint_index]);
        }
        if (now >= next_report)
        {
          std::cout << "round=" << round << " phase=" << phase
                    << " q=" << actual.position << " qd=" << target
                    << " err=" << error << " Kp=" << parameters.kp
                    << " Kd=" << parameters.kd
                    << " scale=" << effective_gravity_scale
                    << " I=" << settle_integral_nm
                    << " TFF=" << tff << " N.m\n";
          next_report = now + std::chrono::milliseconds(500);
        }
        if (sample.complete)
        {
          return true;
        }
        next_cycle += std::chrono::duration_cast<
            std::chrono::steady_clock::duration>(period);
        std::this_thread::sleep_until(next_cycle);
      }
      return false;
    };

    // Ramp TFF for one second while holding the measured start position.
    const auto startup_started = std::chrono::steady_clock::now();
    auto next_startup = startup_started;
    while (termination_signals.load() == 0)
    {
      const auto elapsed = std::chrono::duration<double>(
          std::chrono::steady_clock::now() - startup_started).count();
      const auto ramp = std::clamp(elapsed / 1.0, 0.0, 1.0);
      if (!commandPhase(0, "startup_hold", initial_positions[joint_index],
                        initial_positions[joint_index], 0.02, false, nullptr,
                        ramp))
      {
        break;
      }
      if (elapsed >= 1.0)
      {
        break;
      }
      next_startup += std::chrono::milliseconds(20);
      std::this_thread::sleep_until(next_startup);
    }

    bool complete = termination_signals.load() == 0;
    const auto approach_duration =
        wit::control::MinimumJerkTransition::requiredDuration(
            {initial_positions[joint_index]}, {options.target_a_rad},
            {options.hold_velocity_limit_rad_s}, options.move_duration_s);
    complete = complete && commandPhase(
        0, "approach_a", initial_positions[joint_index], options.target_a_rad,
        approach_duration, false, nullptr);
    complete = complete && commandPhase(
        0, "approach_settle", options.target_a_rad, options.target_a_rad,
        options.settle_duration_s, false, nullptr);

    int completed_rounds = 0;
    int consecutive_precision_passes = 0;
    bool precision_verified = false;
    for (int round = 1; complete && round <= options.rounds; ++round)
    {
      RoundAccumulator accumulator;
      complete = commandPhase(
          round, "move_to_b", options.target_a_rad, options.target_b_rad,
          options.move_duration_s, false, &accumulator);
      accumulator.beginSettle();
      complete = complete && commandPhase(
          round, "settle_b", options.target_b_rad, options.target_b_rad,
          options.settle_duration_s, true, &accumulator, 1.0, -1.0);
      complete = complete && commandPhase(
          round, "move_to_a", options.target_b_rad, options.target_a_rad,
          options.move_duration_s, false, &accumulator);
      accumulator.beginSettle();
      complete = complete && commandPhase(
          round, "settle_a", options.target_a_rad, options.target_a_rad,
          options.settle_duration_s, true, &accumulator, 1.0, 1.0);
      if (!complete)
      {
        break;
      }
      ++completed_rounds;
      const auto metrics = accumulator.metrics();
      printMetrics(round, metrics);
      const auto target_a_signed_error =
          accumulator.targetAMeanSignedError();
      const auto target_a_absolute_error =
          accumulator.targetAMeanAbsoluteError();
      std::cout << "  endpoint A error: signed="
                << target_a_signed_error << " rad absolute="
                << target_a_absolute_error << " rad return_bias="
                << return_bias_nm << " N.m\n";
      const auto recommendation = tuner.recommend(parameters, metrics);
      const auto both_endpoints_converged = recommendation.converged &&
          target_a_absolute_error <=
              options.bounds.precision_target_error_rad;
      if (!both_endpoints_converged &&
          target_a_absolute_error >
              options.bounds.precision_target_error_rad)
      {
        const auto correction = std::clamp(
            parameters.kp * target_a_signed_error,
            -options.bounds.directional_bias_step_nm,
            options.bounds.directional_bias_step_nm);
        return_bias_nm = std::clamp(
            return_bias_nm + correction, -1.0, 1.0);
      }
      std::cout << "  recommendation: " << recommendation.reason
                << " -> Kp=" << recommendation.next.kp
                << " Kd=" << recommendation.next.kd
                << " tau_scale=" << recommendation.next.gravity_scale
                << " directional_bias="
                << recommendation.next.directional_bias_nm << " N.m"
                << " return_bias=" << return_bias_nm << " N.m"
                << (both_endpoints_converged
                        ? " [BOTH ENDPOINTS CONVERGED]\n"
                        : "\n");
      parameters = recommendation.next;
      log.flush();
      if (both_endpoints_converged)
      {
        ++consecutive_precision_passes;
        std::cout << "  precision verification: "
                  << consecutive_precision_passes << "/3 consecutive passes\n";
        if (consecutive_precision_passes >= 3)
        {
          precision_verified = true;
          break;
        }
      }
      else
      {
        consecutive_precision_passes = 0;
      }
    }

    // Exit through POS_VEL instead of MIT. A gravity-feedforward scale below
    // one can leave a static MIT position offset even when the target is zero.
    const auto returnToMeasuredStart = [&]()
    {
      wit::runtime::ReturnHomeOptions exit;
      exit.motor_ids = wit::runtime::witArmMotorIds();
      exit.home_positions = initial_positions;
      exit.velocity_limits_rad_s.assign(6, 0.10);
      exit.update_rate_hz = options.rate_hz;
      exit.minimum_duration_s = 2.0;
      exit.settle_duration_s = 0.5;
      exit.acceptance_rad = 0.02;
      exit.disable_after = true;
      return wit::runtime::ControlledExitExecutor(runtime).returnHome(
          exit, [] { return termination_signals.load() >= 2; });
    };

    if (complete && runtime.state() == wit::runtime::RuntimeState::active)
    {
      std::cout << "Returning all axes to the measured start with POS_VEL "
                   "minimum-jerk control.\n";
      const auto result = returnToMeasuredStart();
      complete = result.completed && result.accepted && !result.aborted;
      std::cout << "Return-to-start: max_error="
                << result.maximum_error_rad << " rad, result="
                << (complete ? "PASS" : "FAIL") << "\n";
    }
    else if (!complete && termination_signals.load() == 1 &&
             runtime.state() == wit::runtime::RuntimeState::active)
    {
      std::cout << "First Ctrl+C: returning all axes to measured start. "
                   "Press Ctrl+C again for immediate disable.\n";
      const auto result = returnToMeasuredStart();
      std::cout << "Interrupted return-to-start: max_error="
                << result.maximum_error_rad << " rad, completed="
                << (result.completed ? "yes" : "no") << "\n";
    }

    // Close the periodic loop and transport after the motors are disabled.
    runtime.shutdown();

    const auto loop = runtime.loopMetrics();
    std::cout << "J" << static_cast<int>(options.motor_id)
              << " autotune finished: rounds=" << completed_rounds
              << " final Kp=" << parameters.kp
              << " Kd=" << parameters.kd
              << " tau_scale=" << parameters.gravity_scale
              << " directional_bias=" << parameters.directional_bias_nm
              << " N.m return_bias=" << return_bias_nm << " N.m\n"
              << "precision_0.2mm_model="
              << (precision_verified ? "PASS" : "NOT_REACHED") << "\n"
              << "measured_rate_hz=" << loop.measured_rate_hz
              << " deadline_misses=" << loop.deadline_misses << "\n"
              << "CSV: " << log_path << "\n";
    if (termination_signals.load() != 0)
    {
      return 130;
    }
    if (!complete)
    {
      return 2;
    }
    return precision_verified ? 0 : 3;
  }
  catch (...)
  {
    runtime.shutdown();
    throw;
  }
}

}  // namespace

int main(int argc, char** argv)
{
  try
  {
    const auto options = parseOptions(argc, argv);
    validateOptions(options);
    return run(options);
  }
  catch (const std::exception& error)
  {
    std::cerr << "wit_mit_j4_tuner: " << error.what() << '\n';
    return 1;
  }
}

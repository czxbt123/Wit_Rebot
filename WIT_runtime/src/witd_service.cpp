#include "wit/runtime/witd_service.hpp"

#include "wit/runtime/controlled_exit.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <utility>
#include <vector>

namespace wit::runtime {
namespace {

std::string escapeJson(const std::string& value) {
  std::ostringstream out;
  for (const auto ch : value) {
    switch (ch) {
      case '\\': out << "\\\\"; break;
      case '"': out << "\\\""; break;
      case '\n': out << "\\n"; break;
      case '\r': out << "\\r"; break;
      case '\t': out << "\\t"; break;
      default: out << ch; break;
    }
  }
  return out.str();
}

std::vector<std::string> tokens(const std::string& line) {
  std::istringstream input(line);
  std::vector<std::string> result;
  std::string token;
  while (input >> token) result.push_back(token);
  return result;
}

std::uint8_t motorId(const std::string& text) {
  const auto value = std::stoi(text);
  if (value < 1 || value > 7) throw std::invalid_argument("motor ID must be 1..7");
  return static_cast<std::uint8_t>(value);
}

double number(const std::string& text) {
  const auto value = std::stod(text);
  if (!std::isfinite(value)) throw std::invalid_argument("number must be finite");
  return value;
}

}  // namespace

WitdService::WitdService(
    RuntimeCore& runtime,
    std::string instance_id,
    ArmPosVelFilter arm_posvel_filter)
    : runtime_(runtime),
      instance_id_(std::move(instance_id)),
      arm_posvel_filter_(std::move(arm_posvel_filter)) {
  for (const auto& joint : witAllJointProfiles()) {
    sessions_[joint.motor_id] = MotorSession{
        "", joint.safety_limits.position_min,
        joint.safety_limits.position_max, true, 0.0};
  }
}

void WitdService::claimControl(std::uint64_t client_id) {
  if (control_owner_.has_value() && *control_owner_ != client_id) {
    throw std::logic_error("another local client owns the motion-control lease");
  }
  control_owner_ = client_id;
}

const WitJointProfile& WitdService::profile(std::uint8_t motor_id) const {
  for (const auto& joint : witAllJointProfiles()) {
    if (joint.motor_id == motor_id) return joint;
  }
  throw std::invalid_argument("unknown WIT motor ID");
}

void WitdService::ensureScanned(std::uint8_t motor_id) {
  if (runtime_.state() == RuntimeState::ready) {
    const auto feedback = runtime_.probeDisabledFeedback(
        {motor_id}, std::chrono::milliseconds(300));
    observed_.insert_or_assign(motor_id, feedback.at(motor_id));
    return;
  }
  const auto found = observed_.find(motor_id);
  if (found == observed_.end()) {
    throw std::logic_error("scan all required motors before enabling any motor");
  }
}

std::string WitdService::motorJson(std::uint8_t motor_id) const {
  const auto active = runtime_.activeMotorIds();
  const auto live = runtime_.feedbackSnapshot();
  const RuntimeFeedback* sample = nullptr;
  const auto current = live.find(motor_id);
  if (current != live.end()) sample = &current->second;
  if (!sample) {
    const auto observed = observed_.find(motor_id);
    if (observed != observed_.end()) sample = &observed->second;
  }
  return motorJson(motor_id, active, sample);
}

std::string WitdService::motorJson(
    std::uint8_t motor_id, const std::vector<std::uint8_t>& active,
    const RuntimeFeedback* sample) const {
  const auto& joint = profile(motor_id);
  const auto& session = sessions_.at(motor_id);
  const auto enabled = std::find(active.begin(), active.end(), motor_id) != active.end();
  std::ostringstream out;
  out << std::setprecision(12)
      << "{\"motor_id\":" << static_cast<int>(motor_id)
      << ",\"feedback_id\":" << joint.feedback_id
      << ",\"online\":" << (sample ? "true" : "false")
      << ",\"enabled_hint\":" << (enabled ? "true" : "false")
      << ",\"control_mode\":\"" << escapeJson(session.mode) << "\""
      << ",\"target_position\":" << session.target_position
      << ",\"motor_model\":\"" << escapeJson(joint.motor_model) << "\""
      << ",\"joint_name\":\"" << escapeJson(joint.joint_name) << "\""
      << ",\"position_min\":" << session.software_min
      << ",\"position_max\":" << session.software_max
      << ",\"velocity_max\":" << joint.safety_limits.hard_speed_rad_s
      << ",\"wire_position_max\":" << joint.wire_limits.position_max
      << ",\"wire_velocity_max\":" << joint.wire_limits.velocity_max
      << ",\"wire_torque_max\":" << joint.wire_limits.torque_max;
  if (sample) {
    out << ",\"status_code\":" << static_cast<int>(sample->motion.status_code)
        << ",\"position\":" << sample->motion.position
        << ",\"velocity\":" << sample->motion.velocity
        << ",\"torque\":" << sample->motion.torque
        << ",\"feedback_age_ms\":" << std::chrono::duration<double, std::milli>(
               RuntimeCore::Clock::now() - sample->received_at).count();
    if (std::isfinite(sample->motion.mos_temperature_c)) {
      out << ",\"mos_temperature\":" << sample->motion.mos_temperature_c;
    }
    if (std::isfinite(sample->motion.motor_temperature_c)) {
      out << ",\"motor_temperature\":" << sample->motion.motor_temperature_c;
    }
  }
  out << '}';
  return out.str();
}

std::string WitdService::snapshotJson(bool send_heartbeat, bool live_only) {
  if (send_heartbeat &&
      (runtime_.state() == RuntimeState::active ||
       runtime_.state() == RuntimeState::transitioning)) {
    runtime_.heartbeat();
  }
  const auto live = runtime_.feedbackSnapshot();
  const auto active = runtime_.activeMotorIds();
  const auto capabilities = runtime_.backendCapabilities();
  if (!live_only) observed_.insert(live.begin(), live.end());
  std::ostringstream out;
  out << "{\"ok\":true,\"instance_id\":\"" << escapeJson(instance_id_)
      << "\",\"backend\":\"" << escapeJson(capabilities.backend_name)
      << "\",\"motion_protocol\":\""
      << escapeJson(capabilities.motion_protocol)
      << "\",\"vendor_extension\":\""
      << escapeJson(capabilities.vendor_extension)
      << "\",\"vendor_parameter_access\":"
      << (capabilities.vendor_parameter_access ? "true" : "false")
      << ",\"temperature_feedback\":"
      << (capabilities.temperature_feedback ? "true" : "false")
      << ",\"state\":\"" << toString(runtime_.state())
      << "\",\"fault\":\"" << escapeJson(runtime_.fault()) << "\",\"motors\":[";
  bool first = true;
  for (const auto& joint : witAllJointProfiles()) {
    if (!first) out << ',';
    first = false;
    const RuntimeFeedback* sample = nullptr;
    if (const auto current = live.find(joint.motor_id); current != live.end()) {
      sample = &current->second;
    } else if (!live_only) {
      const auto observed = observed_.find(joint.motor_id);
      if (observed != observed_.end()) sample = &observed->second;
    }
    out << motorJson(joint.motor_id, active, sample);
  }
  out << "]}";
  return out.str();
}

std::string WitdService::dispatch(
    std::uint64_t client_id, const std::string& request) {
  const auto args = tokens(request);
  if (args.empty()) throw std::invalid_argument("empty RPC request");
  const auto& method = args[0];
  if (method == "HELLO") {
    const auto capabilities = runtime_.backendCapabilities();
    std::ostringstream out;
    out << "{\"ok\":true,\"service\":\"witd\",\"protocol\":\"WIT_RPC/1\""
        << ",\"instance_id\":\"" << escapeJson(instance_id_)
        << "\",\"backend\":\"" << escapeJson(capabilities.backend_name)
        << "\",\"motion_protocol\":\""
        << escapeJson(capabilities.motion_protocol) << "\"}";
    return out.str();
  }
  if (method == "SNAPSHOT") return snapshotJson(control_owner_ == client_id);
  // Monitoring must never extend the lifetime of a controller's commands.
  if (method == "TELEMETRY") return snapshotJson(false, true);
  if (runtime_.state() == RuntimeState::protective_hold &&
      method != "EXIT" && method != "RELEASE") {
    throw std::logic_error("protective hold is active; use EXIT home or EXIT disable");
  }
  if (method == "MOVE_ARM_POSVEL") {
    claimControl(client_id);
    // One request updates J1..J6 atomically at the service boundary.  This
    // avoids six independent ROS RPC round trips and routes every streamed
    // MoveIt sample through the same tuned POS_VEL controller as commissioning.
    if (args.size() != 13) {
      throw std::invalid_argument(
          "MOVE_ARM_POSVEL q1 q2 q3 q4 q5 q6 v1 v2 v3 v4 v5 v6");
    }
    const auto active = runtime_.activeMotorIds();
    std::vector<double> nominal(6, 0.0);
    std::vector<double> velocity_limits(6, 0.0);
    for (std::size_t index = 0; index < 6; ++index) {
      const auto motor_id = static_cast<std::uint8_t>(index + 1);
      if (sessions_.at(motor_id).mode != "pos_vel") {
        throw std::logic_error("arm motor is not prepared for POS_VEL");
      }
      if (std::find(active.begin(), active.end(), motor_id) == active.end()) {
        throw std::logic_error("arm motor is not active");
      }
      nominal[index] = number(args[index + 1]);
      velocity_limits[index] = number(args[index + 7]);
      const auto& session = sessions_.at(motor_id);
      if (nominal[index] < session.software_min ||
          nominal[index] > session.software_max ||
          velocity_limits[index] <= 0.0) {
        throw std::invalid_argument("streamed POS_VEL command exceeds limits");
      }
    }
    const auto feedback = runtime_.feedbackSnapshot();
    std::vector<double> actual(6, 0.0);
    std::vector<double> actual_velocity(6, 0.0);
    for (std::size_t index = 0; index < 6; ++index) {
      const auto motor_id = static_cast<std::uint8_t>(index + 1);
      const auto sample = feedback.find(motor_id);
      if (sample == feedback.end()) {
        throw std::logic_error("streamed POS_VEL feedback is incomplete");
      }
      actual[index] = sample->second.motion.position;
      actual_velocity[index] = sample->second.motion.velocity;
    }
    auto command = arm_posvel_filter_
        ? arm_posvel_filter_(nominal, velocity_limits, actual, actual_velocity)
        : nominal;
    if (command.size() != 6 ||
        !std::all_of(command.begin(), command.end(), [](double value) {
          return std::isfinite(value);
        })) {
      throw std::logic_error("streamed POS_VEL filter returned invalid output");
    }
    for (std::size_t index = 0; index < 6; ++index) {
      const auto motor_id = static_cast<std::uint8_t>(index + 1);
      auto& session = sessions_.at(motor_id);
      command[index] = std::clamp(
          command[index], session.software_min, session.software_max);
      runtime_.sendPositionVelocity(
          motor_id, command[index], velocity_limits[index]);
      session.target_position = command[index];
    }
    return "{\"ok\":true}";
  }
  if (method == "SCAN") {
    if (args.size() != 4) throw std::invalid_argument("SCAN start end timeout_ms");
    if (runtime_.state() != RuntimeState::ready) throw std::logic_error("scan requires all motors disabled");
    const auto start = motorId(args[1]);
    const auto end = motorId(args[2]);
    if (end < start) throw std::invalid_argument("scan end precedes start");
    const auto timeout = std::chrono::milliseconds(std::stoi(args[3]));
    for (int id = start; id <= end; ++id) {
      try {
        const auto result = runtime_.probeDisabledFeedback(
            {static_cast<std::uint8_t>(id)}, timeout);
        observed_.insert(result.begin(), result.end());
      } catch (const std::exception&) {
        // A scan reports found devices and does not turn one missing ID into a
        // process-level fault.
      }
    }
    return snapshotJson(false);
  }
  if (method == "RELEASE") {
    runtime_.deactivateAll();
    control_owner_.reset();
    return snapshotJson(false);
  }
  if (method == "EXIT")
  {
    claimControl(client_id);
    if (args.size() < 2 || args.size() > 3 || (args[1] != "home" && args[1] != "disable"))
    {
      throw std::invalid_argument("EXIT home|disable [velocity_limit]");
    }

    // EXIT disable is the immediate path: no automatic motion is attempted.
    if (args[1] == "disable")
    {
      if (args.size() != 2)
      {
        throw std::invalid_argument("EXIT disable");
      }
      runtime_.deactivateAll();
      control_owner_.reset();
      return snapshotJson(false);
    }

    // An explicit return can also take over a locally held arm.
    const auto state = runtime_.state();
    if (state != RuntimeState::active && state != RuntimeState::protective_hold)
    {
      throw std::logic_error("return-home requires an active runtime");
    }

    // Direct RPC callers may override the speed. Python launchers normally
    // pass the value configured in Wit_Rebot_commissioning.yaml.
    const auto velocity_limit = args.size() == 3
        ? number(args[2])
        : kDefaultSafeHomeVelocityLimitRadS;
    if (!std::isfinite(velocity_limit) || velocity_limit < kMinimumSafeHomeVelocityLimitRadS || velocity_limit > kMaximumSafeHomeVelocityLimitRadS)
    {
      throw std::invalid_argument(
          "return-home velocity limit must be within [0.05, 1.0] rad/s");
    }
    // J7 is intentionally excluded: arm homing controls J1--J6 only.
    const auto active_ids = runtime_.activeMotorIds();
    std::vector<std::uint8_t> ids;
    for (const auto id : witArmMotorIds())
    {
      if (std::find(active_ids.begin(), active_ids.end(), id) !=
          active_ids.end())
      {
        ids.push_back(id);
      }
    }
    if (ids.empty())
    {
      throw std::logic_error("return-home has no active motors");
    }

    // Generate one synchronized minimum-jerk trajectory to the arm zero pose.
    ReturnHomeOptions options;
    options.motor_ids = ids;
    options.home_positions.assign(ids.size(), 0.0);
    options.velocity_limits_rad_s.assign(ids.size(), velocity_limit);
    options.update_rate_hz = witDeploymentProfile().control_rate_hz;
    options.disable_after = true;
    const auto result = ControlledExitExecutor(runtime_).returnHome(options);
    for (const auto id : ids)
    {
      sessions_.at(id).mode = "pos_vel";
      sessions_.at(id).target_position = 0.0;
    }
    control_owner_.reset();
    std::ostringstream out;
    out << std::setprecision(12)
        << "{\"ok\":true,\"state\":\"" << toString(runtime_.state())
        << "\",\"exit_policy\":\"home\",\"completed\":"
        << (result.completed ? "true" : "false")
        << ",\"accepted\":" << (result.accepted ? "true" : "false")
        << ",\"maximum_error_rad\":" << result.maximum_error_rad
        << ",\"duration_s\":" << result.duration_s << ",\"motors\":[";
    bool first = true;
    for (const auto& joint : witAllJointProfiles())
    {
      if (!first)
      {
        out << ',';
      }
      first = false;
      out << motorJson(joint.motor_id);
    }
    out << "]}";
    return out.str();
  }
  if (method == "HOLD") {
    claimControl(client_id);
    if (args.size() != 2) throw std::invalid_argument("HOLD velocity_limit");
    if (runtime_.state() != RuntimeState::ready) throw std::logic_error("arm hold requires all motors disabled");
    const auto velocity_limit = number(args[1]);
    const std::vector<std::uint8_t> ids{1, 2, 3, 4, 5, 6, 7};
    observed_ = runtime_.probeDisabledFeedback(ids, std::chrono::milliseconds(500));
    for (const auto id : ids) {
      const auto position = observed_.at(id).motion.position;
      sessions_.at(id).mode = "pos_vel";
      sessions_.at(id).target_position = position;
      runtime_.sendPositionVelocity(id, position, velocity_limit);
    }
    auto order = witArmEnableOrder();
    order.push_back(7);
    // Only the full-arm POS_VEL session can hold itself on command loss.
    runtime_.activate(order, CommandLossPolicy::hold_position);
    return snapshotJson(true);
  }
  if (args.size() < 2) throw std::invalid_argument("RPC method requires a motor ID");
  const auto id = motorId(args[1]);
  auto& session = sessions_.at(id);
  if (method == "PREPARE") {
    claimControl(client_id);
    if (args.size() != 3 || (args[2] != "mit" && args[2] != "pos_vel" && args[2] != "velocity"))
      throw std::invalid_argument("PREPARE id mit|pos_vel|velocity");
    const auto active = runtime_.activeMotorIds();
    if (std::find(active.begin(), active.end(), id) != active.end())
      throw std::logic_error("disable the motor before changing mode");
    session.mode = args[2];
    return "{\"ok\":true,\"motor\":" + motorJson(id) + "}";
  }
  if (method == "COMMAND") {
    if (args.size() < 3) throw std::invalid_argument("COMMAND id action [velocity_limit]");
    const auto& action = args[2];
    if (action == "feedback") {
      if (runtime_.state() == RuntimeState::ready) observed_[id] = runtime_.probeDisabledFeedback({id}).at(id);
    } else if (action == "enable") {
      claimControl(client_id);
      ensureScanned(id);
      if (session.mode.empty()) throw std::logic_error("prepare a control mode before enable");
      const auto position = observed_.at(id).motion.position;
      const auto velocity_limit = args.size() > 3 ? number(args[3]) : 0.2;
      if (session.mode == "pos_vel") runtime_.sendPositionVelocity(id, position, velocity_limit);
      else if (session.mode == "velocity") runtime_.sendVelocity(id, 0.0);
      else {
        wit::core::JointCommand command;
        command.motor_id = id; command.mode = wit::core::ControlMode::mit;
        command.position = position; command.kp = 2.0; command.kd = 1.0;
        runtime_.sendMit(id, command, profile(id).wire_limits);
      }
      session.target_position = position;
      runtime_.activate({id});
    } else if (action == "disable") runtime_.deactivate({id});
    else if (action == "clear_error") { claimControl(client_id); runtime_.clearMotorError(id); runtime_.recoverFromFault(); }
    else if (action == "zero") { claimControl(client_id); runtime_.setMotorZero(id); }
    else if (action == "store") { claimControl(client_id); runtime_.storeMotorParameters(id); }
    else throw std::invalid_argument("unsupported motor command");
    return "{\"ok\":true,\"motor\":" + motorJson(id) + "}";
  }
  if (method == "MOVE") {
    claimControl(client_id);
    if (args.size() != 9) throw std::invalid_argument("MOVE id mode position velocity velocity_limit kp kd torque");
    const auto& mode = args[2];
    if (mode != session.mode) throw std::logic_error("requested mode was not prepared");
    const auto position = number(args[3]);
    if (mode != "velocity" && (position < session.software_min || position > session.software_max))
      throw std::invalid_argument("target is outside software limits");
    if (mode == "pos_vel") runtime_.sendPositionVelocity(id, position, number(args[5]));
    else if (mode == "velocity") runtime_.sendVelocity(id, number(args[4]));
    else {
      wit::core::JointCommand command;
      command.motor_id = id; command.mode = wit::core::ControlMode::mit;
      command.position = position; command.velocity = number(args[4]);
      command.kp = number(args[6]); command.kd = number(args[7]);
      command.torque_ff = number(args[8]);
      runtime_.sendMit(id, command, profile(id).wire_limits);
    }
    session.target_position = position;
    runtime_.heartbeat();
    return "{\"ok\":true,\"motor\":" + motorJson(id) + "}";
  }
  if (method == "LIMIT") {
    claimControl(client_id);
    if (args.size() != 4) throw std::invalid_argument("LIMIT id minimum maximum");
    const auto minimum = number(args[2]);
    const auto maximum = number(args[3]);
    const auto& joint = profile(id);
    if (!(minimum < maximum) || minimum < joint.safety_limits.position_min || maximum > joint.safety_limits.position_max)
      throw std::invalid_argument("software limits must stay inside the robot profile");
    session.software_min = minimum; session.software_max = maximum;
    return "{\"ok\":true,\"motor\":" + motorJson(id) + "}";
  }
  throw std::invalid_argument("unknown witd RPC method");
}

std::string WitdService::handle(
    std::uint64_t client_id, const std::string& request) noexcept {
  std::lock_guard<std::mutex> lock(mutex_);
  try {
    return dispatch(client_id, request);
  } catch (const std::exception& error) {
    return "{\"ok\":false,\"error\":\"" + escapeJson(error.what()) + "\"}";
  } catch (...) {
    return "{\"ok\":false,\"error\":\"unknown witd service error\"}";
  }
}

void WitdService::clientDisconnected(std::uint64_t client_id) noexcept {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!control_owner_.has_value() || *control_owner_ != client_id) return;
  try {
    if (!runtime_.tryProtectiveHold()) {
      runtime_.deactivateAll();
    }
  } catch (...) {}
  control_owner_.reset();
}

}  // namespace wit::runtime

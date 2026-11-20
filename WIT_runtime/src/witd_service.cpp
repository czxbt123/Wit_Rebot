#include "wit/runtime/witd_service.hpp"

#include "wit/runtime/controlled_exit.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <set>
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

std::array<std::uint8_t, 4> rawBytes(const std::string& text) {
  if (text.size() != 8) throw std::invalid_argument("raw object value must be 8 hex digits");
  std::array<std::uint8_t, 4> result{};
  for (std::size_t i = 0; i < result.size(); ++i) {
    result[i] = static_cast<std::uint8_t>(std::stoul(text.substr(i * 2, 2), nullptr, 16));
  }
  return result;
}

bool genericWriteAllowed(std::uint16_t index) {
  // Motion, communication, persistence and firmware objects are owned by
  // RuntimeCore or an explicit maintenance workflow, never a generic UI form.
  static const std::set<std::uint16_t> denied{
      0x1010, 0x1011, 0x1017, 0x2001, 0x2003, 0x2004, 0x2020,
      0x3001, 0x6040, 0x6060, 0x6071, 0x6072, 0x607A, 0x6081,
      0x6083, 0x6084, 0x6085, 0x60FF};
  return denied.find(index) == denied.end();
}

}  // namespace

WitdService::WitdService(RuntimeCore& runtime, std::string instance_id)
    : runtime_(runtime), instance_id_(std::move(instance_id)) {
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
  const auto& joint = profile(motor_id);
  const auto session = sessions_.at(motor_id);
  const auto active = runtime_.activeMotorIds();
  const auto enabled = std::find(active.begin(), active.end(), motor_id) != active.end();
  const auto live = runtime_.feedbackSnapshot();
  const RuntimeFeedback* sample = nullptr;
  const auto current = live.find(motor_id);
  if (current != live.end()) sample = &current->second;
  if (!sample) {
    const auto observed = observed_.find(motor_id);
    if (observed != observed_.end()) sample = &observed->second;
  }
  std::ostringstream out;
  out << std::setprecision(12)
      << "{\"motor_id\":" << static_cast<int>(motor_id)
      << ",\"feedback_id\":" << 16 + static_cast<int>(motor_id)
      << ",\"online\":" << (sample ? "true" : "false")
      << ",\"enabled_hint\":" << (enabled ? "true" : "false")
      << ",\"control_mode\":\"" << escapeJson(session.mode) << "\""
      << ",\"target_position\":" << session.target_position
      << ",\"motor_model\":\"" << escapeJson(joint.motor_model) << "\""
      << ",\"joint_name\":\"" << escapeJson(joint.joint_name) << "\""
      << ",\"position_min\":" << session.software_min
      << ",\"position_max\":" << session.software_max
      << ",\"velocity_max\":" << joint.safety_limits.hard_speed_rad_s;
  if (sample) {
    out << ",\"status_code\":" << static_cast<int>(sample->motion.status_code)
        << ",\"position\":" << sample->motion.position
        << ",\"velocity\":" << sample->motion.velocity
        << ",\"torque\":" << sample->motion.torque
        << ",\"mos_temperature\":" << sample->motion.mos_temperature_c
        << ",\"motor_temperature\":" << sample->motion.motor_temperature_c;
  }
  out << '}';
  return out.str();
}

std::string WitdService::snapshotJson(bool send_heartbeat) {
  if (send_heartbeat &&
      (runtime_.state() == RuntimeState::active ||
       runtime_.state() == RuntimeState::transitioning)) {
    runtime_.heartbeat();
  }
  const auto live = runtime_.feedbackSnapshot();
  const auto capabilities = runtime_.backendCapabilities();
  observed_.insert(live.begin(), live.end());
  std::ostringstream out;
  out << "{\"ok\":true,\"instance_id\":\"" << escapeJson(instance_id_)
      << "\",\"backend\":\"" << escapeJson(capabilities.backend_name)
      << "\",\"motion_protocol\":\""
      << escapeJson(capabilities.motion_protocol)
      << "\",\"vendor_extension\":\""
      << escapeJson(capabilities.vendor_extension)
      << "\",\"private_object_access\":"
      << (capabilities.private_object_access ? "true" : "false")
      << ",\"vendor_parameter_access\":"
      << (capabilities.vendor_parameter_access ? "true" : "false")
      << ",\"state\":\"" << toString(runtime_.state())
      << "\",\"fault\":\"" << escapeJson(runtime_.fault()) << "\",\"motors\":[";
  bool first = true;
  for (const auto& joint : witAllJointProfiles()) {
    if (!first) out << ',';
    first = false;
    out << motorJson(joint.motor_id);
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
  if (method == "SNAPSHOT") return snapshotJson(true);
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

    // EXIT home is a normal-exit action and requires active motor ownership.
    if (runtime_.state() != RuntimeState::active)
    {
      throw std::logic_error("return-home requires an active runtime");
    }

    // Direct RPC callers may override the speed. Python launchers normally
    // pass the value configured in commissioning.yaml.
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
    runtime_.activate(order);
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
  if (method == "PARAM_READ") {
    if (args.size() != 4) throw std::invalid_argument("PARAM_READ id index subindex");
    const auto index = static_cast<std::uint16_t>(std::stoul(args[2], nullptr, 0));
    const auto subindex = static_cast<std::uint8_t>(std::stoul(args[3], nullptr, 0));
    const auto value = runtime_.readObject(id, index, subindex);
    std::ostringstream hex;
    for (const auto byte : value) hex << std::hex << std::setw(2) << std::setfill('0') << static_cast<int>(byte);
    return "{\"ok\":true,\"raw\":\"" + hex.str() + "\"}";
  }
  if (method == "PARAM_WRITE") {
    claimControl(client_id);
    if (args.size() != 6) throw std::invalid_argument("PARAM_WRITE id index subindex command rawhex");
    const auto index = static_cast<std::uint16_t>(std::stoul(args[2], nullptr, 0));
    if (!genericWriteAllowed(index)) throw std::logic_error("object is runtime-owned or requires a maintenance workflow");
    runtime_.writeObject(id, index,
        static_cast<std::uint8_t>(std::stoul(args[3], nullptr, 0)),
        static_cast<std::uint8_t>(std::stoul(args[4], nullptr, 0)), rawBytes(args[5]));
    return "{\"ok\":true}";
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
  try { runtime_.deactivateAll(); } catch (...) {}
  control_owner_.reset();
}

}  // namespace wit::runtime

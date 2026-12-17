#include "wit/runtime/witd_service.hpp"

#include "wit/runtime/controlled_exit.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <utility>
#include <vector>
#include <thread>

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
  std::size_t consumed{};
  const auto value = std::stod(text, &consumed);
  if (consumed != text.size() || !std::isfinite(value)) {
    throw std::invalid_argument("expected one finite number");
  }
  return value;
}

std::vector<double> commaNumbers(const std::string& text) {
  if (text.empty() || text.back() == ',') {
    throw std::invalid_argument("empty joint coordinate");
  }
  std::vector<double> values;
  std::istringstream input(text);
  std::string token;
  while (std::getline(input, token, ',')) values.push_back(number(token));
  return values;
}

}  // namespace

WitdService::WitdService(
    RuntimeCore& runtime,
    std::string instance_id,
    ArmPosVelFilter arm_posvel_filter,
    DemoHooks demo_hooks,
    ArmMitFeedforward arm_mit_feedforward,
    RpcLifecycle lifecycle)
    : runtime_(runtime),
      instance_id_(std::move(instance_id)),
      arm_posvel_filter_(std::move(arm_posvel_filter)),
      demo_hooks_(std::move(demo_hooks)),
      arm_mit_feedforward_(std::move(arm_mit_feedforward)),
      lifecycle_(std::move(lifecycle)) {
  for (const auto& joint : witAllJointProfiles()) {
    sessions_[joint.motor_id] = MotorSession{
        "", joint.safety_limits.position_min,
        joint.safety_limits.position_max, true, 0.0};
  }
}

WitdService::~WitdService() {
  stopArmPath();
  stopGripperGrasp("service_shutdown");
}

std::string WitdService::gripperTaskJson() const {
  std::lock_guard<std::mutex> lock(gripper_mutex_);
  const auto active = gripper_result_ == "running";
  std::ostringstream out;
  out << std::setprecision(12)
      << "{\"active\":" << (active ? "true" : "false")
      << ",\"grasp_result\":\"" << escapeJson(gripper_result_) << "\""
      << ",\"error\":\"" << escapeJson(gripper_error_) << "\""
      << ",\"grasp_target_position_rad\":" << gripper_target_position_rad_
      << ",\"grasp_measured_position_rad\":" << gripper_measured_position_rad_
      << ",\"grasp_velocity_rad_s\":" << gripper_velocity_rad_s_
      << ",\"grasp_torque_nm\":" << gripper_torque_nm_
      << ",\"grasp_closure_travel_rad\":" << gripper_closure_travel_rad_
      << ",\"grasp_required_travel_rad\":" << gripper_required_travel_rad_
      << ",\"grasp_target_lag_rad\":" << gripper_target_lag_rad_
      << ",\"grasp_required_lag_rad\":" << gripper_required_lag_rad_
      << ",\"grasp_required_torque_nm\":" << gripper_required_torque_nm_
      << ",\"grasp_contact_dwell_s\":" << gripper_contact_dwell_s_
      << ",\"grasp_required_dwell_s\":0.12"
      << ",\"grasp_held_criteria\":{"
      << "\"travel\":" << (gripper_travel_ok_ ? "true" : "false")
      << ",\"velocity\":" << (gripper_velocity_ok_ ? "true" : "false")
      << ",\"torque\":" << (gripper_torque_ok_ ? "true" : "false")
      << ",\"lag\":" << (gripper_lag_ok_ ? "true" : "false")
      << ",\"dwell\":" << (gripper_dwell_ok_ ? "true" : "false")
      << "},\"grasp_unmet_criteria\":[";
  bool first = true;
  const auto unmet = [&](const char* name, bool passed) {
    if (passed) return;
    if (!first) out << ',';
    first = false;
    out << '\"' << name << '\"';
  };
  unmet("minimum_travel", gripper_travel_ok_);
  unmet("low_velocity", gripper_velocity_ok_);
  unmet("torque_rise", gripper_torque_ok_);
  unmet("target_lag", gripper_lag_ok_);
  unmet("contact_dwell", gripper_dwell_ok_);
  out << "]}";
  return out.str();
}

void WitdService::stopGripperGrasp(const std::string& result) {
  gripper_stop_.store(true);
  if (gripper_thread_.joinable() &&
      gripper_thread_.get_id() != std::this_thread::get_id()) {
    gripper_thread_.join();
  }
  std::lock_guard<std::mutex> lock(gripper_mutex_);
  if (gripper_result_ == "running") gripper_result_ = result;
  gripper_owner_.reset();
}

std::string WitdService::armPathTaskJson() const {
  std::lock_guard<std::mutex> lock(arm_path_mutex_);
  std::ostringstream out;
  out << std::setprecision(12)
      << "{\"active\":" << (arm_path_running_.load() ? "true" : "false")
      << ",\"result\":\"" << escapeJson(arm_path_result_) << "\""
      << ",\"error\":\"" << escapeJson(arm_path_error_) << "\""
      << ",\"source_points\":" << arm_path_source_points_
      << ",\"duration_s\":" << arm_path_duration_s_ << '}';
  return out.str();
}

void WitdService::reapArmPath() {
  if (task_kind_ != "arm_path" || arm_path_running_.load()) return;
  if (arm_path_thread_.joinable()) arm_path_thread_.join();
  std::lock_guard<std::mutex> lock(arm_path_mutex_);
  if (arm_path_final_command_.size() == 6) {
    for (std::size_t index = 0; index < 6; ++index) {
      sessions_.at(static_cast<std::uint8_t>(index + 1)).target_position =
          arm_path_final_command_[index];
    }
  }
  task_kind_ = "idle";
  task_mode_.clear();
  task_motor_ids_.clear();
  task_result_ = arm_path_result_;
  task_error_ = arm_path_error_;
  arm_path_owner_.reset();
}

void WitdService::stopArmPath() {
  if (!arm_path_thread_.joinable()) return;
  arm_path_stop_.store(true);
  // The worker holds no service lock. Joining is bounded by one update cycle
  // plus the time needed to latch a measured hold.
  arm_path_thread_.join();
  reapArmPath();
}

void WitdService::startArmPath(
    std::uint64_t client_id,
    std::vector<std::vector<double>> points,
    double keyframe_period_s,
    double velocity_limit_rad_s) {
  reapArmPath();
  ensureNoDemoTask("arm path");
  {
    std::lock_guard<std::mutex> lock(gripper_mutex_);
    if (gripper_result_ == "running") {
      throw std::logic_error("arm path conflicts with active gripper grasp");
    }
  }
  if (runtime_.state() != RuntimeState::active) {
    throw std::logic_error("arm path requires an active POS_VEL hold");
  }
  if (points.size() < 2 || points.size() > 800 ||
      !std::isfinite(keyframe_period_s) || keyframe_period_s < 0.02 ||
      keyframe_period_s > 0.20 || !std::isfinite(velocity_limit_rad_s) ||
      velocity_limit_rad_s <= 0.0) {
    throw std::invalid_argument("invalid native arm path timing");
  }
  const auto duration = (points.size() - 1) * keyframe_period_s;
  if (duration > 30.0) {
    throw std::invalid_argument("native arm path duration exceeds 30 seconds");
  }
  const auto active = runtime_.activeMotorIds();
  const auto feedback = runtime_.feedbackSnapshot();
  for (std::size_t point_index = 0; point_index < points.size(); ++point_index) {
    auto& point = points[point_index];
    if (point.size() != 6) {
      throw std::invalid_argument("each native arm path point must contain J1..J6");
    }
    for (std::size_t axis = 0; axis < 6; ++axis) {
      const auto motor_id = static_cast<std::uint8_t>(axis + 1);
      const auto& session = sessions_.at(motor_id);
      if (session.mode != "pos_vel" ||
          std::find(active.begin(), active.end(), motor_id) == active.end()) {
        throw std::logic_error("native arm path requires active J1..J6 POS_VEL");
      }
      if (point[axis] < session.software_min ||
          point[axis] > session.software_max ||
          velocity_limit_rad_s >
              profile(motor_id).safety_limits.command_velocity_max_rad_s) {
        throw std::invalid_argument("native arm path exceeds product limits");
      }
      if (point_index == 0) {
        // The browser plans from a measured snapshot. Reject plans generated
        // before another command or a manual movement changed the start.
        const auto sample = feedback.find(motor_id);
        if (sample == feedback.end() || sample->second.motion.status_code != 1 ||
            std::abs(point[axis] - sample->second.motion.position) > 0.05) {
          throw std::logic_error("native arm path start differs from active feedback");
        }
      } else {
        const auto maximum_step = std::max(
            0.004, 1.05 * velocity_limit_rad_s * keyframe_period_s) + 1e-7;
        if (std::abs(point[axis] - points[point_index - 1][axis]) >
            maximum_step) {
          throw std::invalid_argument("native arm path contains a discontinuous IK step");
        }
      }
    }
  }
  claimControl(client_id);
  {
    std::lock_guard<std::mutex> lock(arm_path_mutex_);
    arm_path_owner_ = client_id;
    arm_path_result_ = "running";
    arm_path_error_.clear();
    arm_path_final_command_.clear();
    arm_path_source_points_ = points.size();
    arm_path_duration_s_ = duration;
  }
  task_kind_ = "arm_path";
  task_motor_ids_ = {1, 2, 3, 4, 5, 6};
  task_csv_path_.clear();
  task_mode_ = "pos_vel";
  task_result_ = "running";
  task_error_.clear();
  arm_path_stop_.store(false);
  runtime_.heartbeat();
  arm_path_running_.store(true);
  try {
    arm_path_thread_ = std::thread(
        &WitdService::runArmPath, this, std::move(points),
        keyframe_period_s, velocity_limit_rad_s);
  } catch (const std::exception& error) {
    arm_path_running_.store(false);
    arm_path_result_ = "fault";
    arm_path_error_ = error.what();
    reapArmPath();
    throw;
  }
}

void WitdService::runArmPath(
    std::vector<std::vector<double>> points,
    double keyframe_period_s,
    double velocity_limit_rad_s) {
  std::string result = "done";
  std::string error;
  std::vector<double> final_command;
  try {
    const auto update_rate_hz = std::clamp(
        witDeploymentProfile().control_rate_hz, 50.0, 500.0);
    const auto update_period = std::chrono::duration<double>(1.0 / update_rate_hz);
    const auto update_tick =
        std::chrono::duration_cast<RuntimeCore::Clock::duration>(update_period);
    const double duration_s = (points.size() - 1) * keyframe_period_s;
    const std::vector<double> velocity_limits(6, velocity_limit_rad_s);
    std::vector<double> nominal(6), actual(6), actual_velocity(6);
    const auto started = RuntimeCore::Clock::now();
    auto next_cycle = started;
    while (true) {
      const auto now = RuntimeCore::Clock::now();
      if (arm_path_stop_.load()) {
        const auto feedback = runtime_.feedbackSnapshot();
        std::vector<double> measured(6);
        for (std::size_t axis = 0; axis < 6; ++axis) {
          const auto motor_id = static_cast<std::uint8_t>(axis + 1);
          const auto sample = feedback.find(motor_id);
          if (sample == feedback.end()) {
            throw std::runtime_error("arm path stop feedback is incomplete");
          }
          measured[axis] = sample->second.motion.position;
        }
        runtime_.sendArmPositionVelocity(measured, velocity_limits, true);
        final_command = std::move(measured);
        result = "stopped";
        break;
      }
      if (runtime_.state() != RuntimeState::active) {
        throw std::runtime_error("runtime left active state during arm path");
      }
      const auto elapsed_s = std::clamp(
          std::chrono::duration<double>(now - started).count(), 0.0, duration_s);
      const auto source = std::min(
          points.size() - 2,
          static_cast<std::size_t>(elapsed_s / keyframe_period_s));
      const auto source_time = source * keyframe_period_s;
      const auto alpha = std::clamp(
          (elapsed_s - source_time) / keyframe_period_s, 0.0, 1.0);
      for (std::size_t axis = 0; axis < 6; ++axis) {
        nominal[axis] = points[source][axis] +
            alpha * (points[source + 1][axis] - points[source][axis]);
      }
      if (elapsed_s >= duration_s) nominal = points.back();

      const auto feedback = runtime_.feedbackSnapshot();
      for (std::size_t axis = 0; axis < 6; ++axis) {
        const auto sample = feedback.find(static_cast<std::uint8_t>(axis + 1));
        if (sample == feedback.end()) {
          throw std::runtime_error("native arm path feedback is incomplete");
        }
        actual[axis] = sample->second.motion.position;
        actual_velocity[axis] = sample->second.motion.velocity;
      }
      auto command = arm_posvel_filter_
          ? arm_posvel_filter_(nominal, velocity_limits, actual, actual_velocity)
          : nominal;
      if (command.size() != 6 ||
          !std::all_of(command.begin(), command.end(),
                       [](double value) { return std::isfinite(value); })) {
        throw std::runtime_error("native arm path filter returned invalid output");
      }
      for (std::size_t axis = 0; axis < 6; ++axis) {
        const auto motor_id = static_cast<std::uint8_t>(axis + 1);
        const auto& session = sessions_.at(motor_id);
        command[axis] = std::clamp(
            command[axis], session.software_min, session.software_max);
      }
      runtime_.sendArmPositionVelocity(command, velocity_limits);
      final_command = std::move(command);
      if (elapsed_s >= duration_s) break;
      next_cycle += update_tick;
      if (next_cycle <= now) next_cycle = now + update_tick;
      std::this_thread::sleep_until(next_cycle);
    }
  } catch (const std::exception& exception) {
    result = "fault";
    error = exception.what();
    try {
      runtime_.tryProtectiveHold();
    } catch (...) {}
  }
  {
    std::lock_guard<std::mutex> lock(arm_path_mutex_);
    arm_path_result_ = result;
    arm_path_error_ = error;
    arm_path_final_command_ = std::move(final_command);
    arm_path_running_.store(false);
  }
}

void WitdService::startGripperGrasp(
    std::uint64_t client_id, const std::string& mode,
    double minimum_travel_rad) {
  if (mode != "soft" && mode != "standard") {
    throw std::invalid_argument("gripper grasp mode must be soft or standard");
  }
  if (!std::isfinite(minimum_travel_rad) || minimum_travel_rad < 0.0) {
    throw std::invalid_argument("gripper minimum travel must be finite and non-negative");
  }
  if (gripper_thread_.joinable()) {
    bool running = false;
    {
      std::lock_guard<std::mutex> lock(gripper_mutex_);
      running = gripper_result_ == "running";
    }
    if (running) {
      throw std::logic_error("a native J7 grasp task is already active");
    }
    gripper_thread_.join();
  }
  if (runtime_.state() != RuntimeState::active) {
    throw std::logic_error("native J7 grasp requires the persistent runtime to be active");
  }
  const auto active = runtime_.activeMotorIds();
  if (std::find(active.begin(), active.end(), 7) == active.end() ||
      sessions_.at(7).mode != "pos_vel") {
    throw std::logic_error("J7 must be active in POS_VEL before native grasp");
  }
  const auto feedback = runtime_.feedbackSnapshot();
  const auto found = feedback.find(7);
  if (found == feedback.end() ||
      RuntimeCore::Clock::now() - found->second.received_at >
          std::chrono::milliseconds(100)) {
    throw std::logic_error("fresh J7 feedback is required before native grasp");
  }
  const auto start = found->second.motion.position;
  const auto initial_torque = std::abs(found->second.motion.torque);
  if (start <= 0.04) {
    throw std::logic_error("J7 must be opened before native grasp");
  }
  {
    std::lock_guard<std::mutex> lock(gripper_mutex_);
    gripper_owner_ = client_id;
    gripper_result_ = "running";
    gripper_error_.clear();
    gripper_target_position_rad_ = start;
    gripper_measured_position_rad_ = start;
    gripper_velocity_rad_s_ = std::abs(found->second.motion.velocity);
    gripper_torque_nm_ = initial_torque;
    gripper_closure_travel_rad_ = 0.0;
    gripper_required_travel_rad_ = std::max(0.0, minimum_travel_rad - 0.005);
    gripper_required_lag_rad_ = mode == "soft" ? 0.005 : 0.008;
    gripper_required_torque_nm_ = std::max(0.10, initial_torque + 0.05);
    gripper_contact_dwell_s_ = 0.0;
    gripper_travel_ok_ = gripper_velocity_ok_ = gripper_torque_ok_ =
        gripper_lag_ok_ = gripper_dwell_ok_ = false;
  }
  gripper_stop_.store(false);
  gripper_thread_ = std::thread(
      &WitdService::runGripperGrasp, this, mode, minimum_travel_rad,
      start, initial_torque);
}

void WitdService::runGripperGrasp(
    std::string mode, double minimum_travel_rad,
    double start_position_rad, double initial_torque_nm) {
  const bool soft = mode == "soft";
  const double velocity = soft ? 0.50 : 0.60;
  const double max_lead = soft ? 0.014 : 0.024;
  const double lag_required = soft ? 0.005 : 0.008;
  const double hard_torque = soft ? 0.35 : 0.65;
  const double torque_required = std::max(0.10, initial_torque_nm + 0.05);
  const double travel_required = std::max(0.0, minimum_travel_rad - 0.005);
  const auto started = RuntimeCore::Clock::now();
  auto previous = started;
  std::optional<RuntimeCore::Clock::time_point> contact_since;
  double target = start_position_rad;
  std::string result = "FAULT";
  std::string error;
  try {
    while (!gripper_stop_.load()) {
      const auto now = RuntimeCore::Clock::now();
      const auto feedback = runtime_.feedbackSnapshot();
      const auto found = feedback.find(7);
      if (found == feedback.end() ||
          now - found->second.received_at > std::chrono::milliseconds(100)) {
        throw std::runtime_error("J7 feedback disappeared during native grasp");
      }
      const auto measured = found->second.motion.position;
      const auto measured_velocity = std::abs(found->second.motion.velocity);
      const auto torque = std::abs(found->second.motion.torque);
      const auto travel = start_position_rad - measured;
      const auto lag = measured - target;
      const bool travel_ok = travel >= travel_required;
      const bool velocity_ok = measured_velocity <= 0.03;
      const bool torque_ok = torque >= torque_required;
      const bool lag_ok = lag >= lag_required;
      const bool candidate = travel_ok && velocity_ok && torque_ok && lag_ok;
      if (candidate) {
        if (!contact_since) contact_since = now;
      } else {
        contact_since.reset();
      }
      const auto dwell = contact_since
          ? std::chrono::duration<double>(now - *contact_since).count() : 0.0;
      const bool dwell_ok = candidate && dwell >= 0.12;
      {
        std::lock_guard<std::mutex> lock(gripper_mutex_);
        gripper_target_position_rad_ = target;
        gripper_measured_position_rad_ = measured;
        gripper_velocity_rad_s_ = measured_velocity;
        gripper_torque_nm_ = torque;
        gripper_closure_travel_rad_ = travel;
        gripper_target_lag_rad_ = lag;
        gripper_contact_dwell_s_ = dwell;
        gripper_travel_ok_ = travel_ok;
        gripper_velocity_ok_ = velocity_ok;
        gripper_torque_ok_ = torque_ok;
        gripper_lag_ok_ = lag_ok;
        gripper_dwell_ok_ = dwell_ok;
      }
      if (torque >= hard_torque) result = "FORCE_LIMIT";
      else if (measured <= 0.04) result = "EMPTY";
      else if (now - started >= std::chrono::seconds(22)) result = "TIMEOUT";
      else if (dwell_ok) result = "HELD";
      if (result != "FAULT") break;
      const auto step = std::clamp(
          std::chrono::duration<double>(now - previous).count(), 0.0, 0.05);
      const auto advance = candidate ? 0.0 : velocity * step;
      target = std::min(measured, std::max(measured - max_lead, target - advance));
      runtime_.sendPositionVelocity(7, target, velocity, soft ? 0.25 : 0.50);
      previous = now;
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  } catch (const std::exception& exception) {
    error = exception.what();
    result = "FAULT";
  }
  const auto feedback = runtime_.feedbackSnapshot();
  if (const auto found = feedback.find(7); found != feedback.end()) {
    try {
      runtime_.sendPositionVelocity(
          7, found->second.motion.position, velocity, soft ? 0.25 : 0.50);
    } catch (...) {}
  }
  std::lock_guard<std::mutex> lock(gripper_mutex_);
  gripper_result_ = gripper_stop_.load() && result == "FAULT" ? "STOPPED" : result;
  gripper_error_ = error;
}

void WitdService::ensureNoDemoTask(const char* operation) const {
  if (task_kind_ != "idle") {
    throw std::logic_error(
        std::string(operation) + " conflicts with active demo task " +
        task_kind_);
  }
}

std::string WitdService::taskJson() const {
  std::ostringstream out;
  out << "{\"kind\":\"" << escapeJson(task_kind_)
      << "\",\"mode\":\"" << escapeJson(task_mode_)
      << "\",\"active\":" << (task_kind_ == "idle" ? "false" : "true")
      << ",\"csv_enabled\":" << (task_csv_enabled_ ? "true" : "false")
      << ",\"csv_path\":\"" << escapeJson(task_csv_path_) << "\""
      << ",\"result\":\"" << escapeJson(task_result_)
      << "\",\"error\":\"" << escapeJson(task_error_)
      << "\",\"motor_ids\":[";
  for (std::size_t index = 0; index < task_motor_ids_.size(); ++index) {
    if (index) out << ',';
    out << static_cast<int>(task_motor_ids_[index]);
  }
  out << "]}";
  return out.str();
}

void WitdService::stopDemoTask(const std::string& result) {
  try {
    if (task_kind_ == "gravity" && demo_hooks_.stop_gravity) {
      demo_hooks_.stop_gravity();
    } else {
      runtime_.deactivateAll();
    }
  } catch (...) {
    task_kind_ = "idle";
    task_mode_.clear();
    task_motor_ids_.clear();
    task_csv_enabled_ = false;
    if (task_csv_.is_open()) task_csv_.close();
    task_result_ = "stop_failed";
    control_owner_.reset();
    throw;
  }
  task_kind_ = "idle";
  task_mode_.clear();
  task_motor_ids_.clear();
  task_csv_enabled_ = false;
  if (task_csv_.is_open()) task_csv_.close();
  task_result_ = result;
  task_error_.clear();
  control_owner_.reset();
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
      << ",\"velocity_max\":"
      << joint.safety_limits.command_velocity_max_rad_s
      << ",\"hard_speed_limit\":" << joint.safety_limits.hard_speed_rad_s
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
  if (task_csv_enabled_ && task_csv_.is_open()) {
    task_csv_ << std::setprecision(12)
              << std::chrono::duration<double>(
                     RuntimeCore::Clock::now() - task_started_).count();
    for (std::uint8_t id = 1; id <= 6; ++id) {
      const auto sample = live.find(id);
      if (sample == live.end()) {
        task_csv_ << ",,,";
      } else {
        task_csv_ << ',' << sample->second.motion.position
                  << ',' << sample->second.motion.velocity
                  << ',' << sample->second.motion.torque;
      }
    }
    task_csv_ << '\n';
    task_csv_.flush();
  }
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
      << "\",\"fault\":\"" << escapeJson(runtime_.fault())
      << "\",\"task\":" << taskJson() << ",\"motors\":[";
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
  if (lifecycle_.stop_requested && lifecycle_.stop_requested->load()) {
    throw std::logic_error("witd is stopping");
  }
  if (lifecycle_.read_only && request != "HELLO" && request != "TELEMETRY") {
    throw std::logic_error("idle monitor only permits HELLO and TELEMETRY");
  }
  const bool can_shutdown = lifecycle_.stop_requested &&
      !lifecycle_.owner_token.empty() && !lifecycle_.read_only;
  reapArmPath();
  if (method == "SHUTDOWN_IDLE") {
    if (!can_shutdown || args.size() != 2 || args[1] != lifecycle_.owner_token) {
      throw std::logic_error("idle shutdown requires the launching Web instance");
    }
    // handle() serializes this check with every command on every connection.
    // Mark the server stopping before releasing that lock. Already queued
    // requests must not be able to activate a motor after this response.
    std::lock_guard<std::mutex> lock(gripper_mutex_);
    if (task_kind_ != "idle" || gripper_result_ == "running" ||
        control_owner_ || runtime_.state() != RuntimeState::ready ||
        !runtime_.activeMotorIds().empty()) {
      throw std::logic_error("witd is busy or not confirmed disabled");
    }
    // READY only records the requested state. A failed hardware disable
    // must not look like an idle service. Wait for the ordinary 100 ms
    // HT status poll, without sending a motion packet or extending a lease.
    const auto requested = RuntimeCore::Clock::now();
    const auto deadline = requested + std::chrono::milliseconds(300);
    while (true) {
      const auto feedback = runtime_.feedbackSnapshot();
      const bool disabled = std::all_of(
          sessions_.begin(), sessions_.end(), [&](const auto& entry) {
            const auto sample = feedback.find(entry.first);
            return sample != feedback.end() &&
                   sample->second.received_at >= requested &&
                   sample->second.motion.status_code == 0;
          });
      if (runtime_.state() != RuntimeState::ready) {
        throw std::logic_error("witd left the ready state during idle shutdown");
      }
      if (disabled) break;
      if (RuntimeCore::Clock::now() >= deadline) {
        throw std::logic_error("missing fresh disabled feedback for idle shutdown");
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    lifecycle_.stop_requested->store(true);
    return R"({"ok":true,"state":"stopping"})";
  }
  if (task_kind_ == "arm_path" && method != "ARM_PATH" &&
      method != "HELLO" && method != "SNAPSHOT" && method != "TELEMETRY" &&
      method != "HARDWARE_INFO" &&
      !(method == "DEMO" && args.size() == 2 && args[1] == "STATUS")) {
    // No writer may modify the sessions or controller during interpolation.
    if (method == "RELEASE" || method == "EXIT" ||
        (method == "COMMAND" && args.size() >= 3 && args[2] == "disable")) {
      if (control_owner_ != client_id && method == "EXIT" &&
          args.size() >= 2 && args[1] == "home") {
        throw std::logic_error("another client owns the native arm path");
      }
      stopArmPath();
    } else {
      throw std::logic_error("command conflicts with active arm_path");
    }
  }
  if (method == "HELLO") {
    const auto capabilities = runtime_.backendCapabilities();
    std::ostringstream out;
    out << "{\"ok\":true,\"service\":\"witd\",\"protocol\":\"WIT_RPC/1\""
        << ",\"instance_id\":\"" << escapeJson(instance_id_)
        << "\",\"product\":\"" << escapeJson(witDeploymentProfile().robot_model)
        << "\",\"backend\":\"" << escapeJson(capabilities.backend_name)
        << "\",\"motion_protocol\":\""
        << escapeJson(capabilities.motion_protocol)
        << "\",\"read_only\":" << (lifecycle_.read_only ? "true" : "false");
    if (lifecycle_.read_only) return out.str() + ",\"features\":[]}";
    out << ",\"features\":[\"follow_mit_v2\",\"arm_path\"";
    if (capabilities.broadcast_zero) out << ",\"zero_all\"";
    if (capabilities.hardware_info) out << ",\"hardware_info\"";
    if (can_shutdown) out << ",\"shutdown_idle\"";
    out << "]}";
    return out.str();
  }
  if (method == "SNAPSHOT") return snapshotJson(control_owner_ == client_id);
  // Monitoring must never extend the lifetime of a controller's commands.
  if (method == "TELEMETRY") return snapshotJson(false, true);
  if (method == "HARDWARE_INFO") {
    if (args.size() != 1) throw std::invalid_argument("HARDWARE_INFO");
    const auto info = runtime_.hardwareVersionInfo();
    if (!info) {
      throw std::logic_error("hardware firmware information is unavailable");
    }
    std::ostringstream out;
    out << "{\"ok\":true,\"sdk_version\":\""
        << escapeJson(info->sdk_version) << "\",\"motors\":[";
    for (std::size_t index = 0; index < info->motors.size(); ++index) {
      if (index) out << ',';
      const auto& motor = info->motors[index];
      out << "{\"motor_id\":" << static_cast<int>(motor.motor_id)
          << ",\"version\":\"" << motor.major << '.' << motor.minor
          << '.' << motor.patch << "\"}";
    }
    out << "]}";
    return out.str();
  }
  if (method == "ZERO_ALL") {
    if (args.size() != 1) throw std::invalid_argument("ZERO_ALL");
    ensureNoDemoTask("all-motor zero");
    if (!runtime_.backendCapabilities().broadcast_zero) {
      throw std::logic_error("backend does not support broadcast zero");
    }
    if (control_owner_ && control_owner_ != client_id) {
      throw std::logic_error("another client owns the motion-control lease");
    }
    if (runtime_.state() != RuntimeState::ready ||
        !runtime_.activeMotorIds().empty()) {
      throw std::logic_error("all motors must be disabled before setting zero");
    }
    // Apply the same speed, drift and readback checks as the HT zero Demo.
    // The service mutex prevents any interposed enable or move command.
    const std::vector<std::uint8_t> ids{1, 2, 3, 4, 5, 6, 7};
    const auto stationary = [&]() {
      const auto samples = runtime_.probeDisabledFeedback(
          ids, std::chrono::milliseconds(1200));
      for (const auto id : ids) {
        const auto& sample = samples.at(id);
        if (!std::isfinite(sample.motor_position_rad) ||
            !std::isfinite(sample.safety_speed_rad_s) ||
            sample.safety_speed_rad_s > 0.05) {
          throw std::runtime_error("J" + std::to_string(id) +
                                   " invalid feedback or still moving");
        }
      }
      return samples;
    };
    const auto before = stationary();
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    const auto confirmed = stationary();
    for (const auto id : ids) {
      if (std::abs(before.at(id).motor_position_rad -
                   confirmed.at(id).motor_position_rad) > 0.01) {
        throw std::runtime_error("J" + std::to_string(id) +
                                 " moved before broadcast zero");
      }
    }
    observed_.clear();
    try {
      runtime_.setAllMotorZeros(ids);
      auto verified = stationary();
      for (const auto id : ids) {
        if (std::abs(verified.at(id).motor_position_rad) > 0.005) {
          throw std::runtime_error("J" + std::to_string(id) +
                                   " zero readback outside tolerance");
        }
      }
      observed_ = std::move(verified);
    } catch (const std::exception& error) {
      throw std::runtime_error(
          std::string("ZERO_ALL not verified, keep motors disabled and check feedback. ") +
          error.what());
    }
    for (auto& [id, session] : sessions_) {
      session.target_position = observed_.at(id).motion.position;
    }
    control_owner_.reset();
    return snapshotJson(false);
  }
  if (method == "GRIPPER") {
    if (args.size() < 3 || args[1] != "GRASP") {
      throw std::invalid_argument(
          "GRIPPER GRASP START soft|standard minimum_travel|STATUS|STOP");
    }
    if (args[2] == "STATUS") {
      if (args.size() != 3) throw std::invalid_argument("GRIPPER GRASP STATUS");
      return "{\"ok\":true,\"gripper\":" + gripperTaskJson() + "}";
    }
    if (args[2] == "START") {
      if (args.size() != 5) {
        throw std::invalid_argument(
            "GRIPPER GRASP START soft|standard minimum_travel");
      }
      startGripperGrasp(client_id, args[3], number(args[4]));
      return "{\"ok\":true,\"gripper\":" + gripperTaskJson() + "}";
    }
    if (args[2] == "STOP") {
      if (args.size() != 3) throw std::invalid_argument("GRIPPER GRASP STOP");
      {
        std::lock_guard<std::mutex> lock(gripper_mutex_);
        if (gripper_owner_.has_value() && *gripper_owner_ != client_id) {
          throw std::logic_error("another client owns the native J7 grasp task");
        }
      }
      stopGripperGrasp("STOPPED");
      return "{\"ok\":true,\"gripper\":" + gripperTaskJson() + "}";
    }
    throw std::invalid_argument(
        "GRIPPER GRASP START soft|standard minimum_travel|STATUS|STOP");
  }
  if (method == "ARM_PATH") {
    if (args.size() < 2) {
      throw std::invalid_argument("ARM_PATH START period velocity count points|STATUS|STOP");
    }
    if (args[1] == "STATUS") {
      if (args.size() != 2) throw std::invalid_argument("ARM_PATH STATUS");
      if (arm_path_owner_ == client_id) runtime_.heartbeat();
      reapArmPath();
      return "{\"ok\":true,\"path\":" + armPathTaskJson() + "}";
    }
    if (args[1] == "STOP") {
      if (args.size() != 2) throw std::invalid_argument("ARM_PATH STOP");
      {
        std::lock_guard<std::mutex> lock(arm_path_mutex_);
        if (arm_path_owner_.has_value() && *arm_path_owner_ != client_id) {
          throw std::logic_error("another client owns the native arm path");
        }
      }
      if (arm_path_owner_ == client_id) runtime_.heartbeat();
      stopArmPath();
      return "{\"ok\":true,\"path\":" + armPathTaskJson() + "}";
    }
    if (args[1] != "START" || args.size() < 7) {
      throw std::invalid_argument("ARM_PATH START period velocity count points");
    }
    const auto period_s = number(args[2]);
    const auto velocity_limit = number(args[3]);
    const auto count = static_cast<std::size_t>(std::stoul(args[4]));
    if (count < 2 || count > 800 || args[4] != std::to_string(count) ||
        args.size() != count + 5) {
      throw std::invalid_argument("ARM_PATH point count does not match payload");
    }
    std::vector<std::vector<double>> points;
    points.reserve(count);
    for (std::size_t index = 0; index < count; ++index) {
      auto point = commaNumbers(args[index + 5]);
      if (point.size() != 6) {
        throw std::invalid_argument("ARM_PATH point must contain six comma-separated joints");
      }
      points.push_back(std::move(point));
    }
    startArmPath(
        client_id, std::move(points), period_s, velocity_limit);
    return "{\"ok\":true,\"path\":" + armPathTaskJson() + "}";
  }
  if (runtime_.state() == RuntimeState::protective_hold &&
      method != "EXIT" && method != "RELEASE") {
    throw std::logic_error("protective hold is active; use EXIT home or EXIT disable");
  }
  if (method == "DEMO") {
    if (args.size() < 2) {
      throw std::invalid_argument("DEMO STATUS|START|STOP");
    }
    if (args[1] == "STATUS") {
      if (args.size() != 2) {
        throw std::invalid_argument("DEMO STATUS");
      }
      return "{\"ok\":true,\"task\":" + taskJson() + "}";
    }
    if (args[1] == "STOP") {
      if (args.size() != 3 || (args[2] != "disable" && args[2] != "home")) {
        throw std::invalid_argument("DEMO STOP disable|home");
      }
      if (task_kind_ == "idle") return snapshotJson(false);
      claimControl(client_id);
      if (args[2] == "home") {
        const auto active = runtime_.activeMotorIds();
        std::vector<std::uint8_t> ids;
        std::vector<double> homes;
        const auto feedback = runtime_.feedbackSnapshot();
        for (const auto id : active) {
          ids.push_back(id);
          if (id == 7) {
            const auto found = feedback.find(id);
            if (found == feedback.end()) {
              throw std::logic_error(
                  "gripper feedback unavailable for safe home");
            }
            homes.push_back(found->second.motion.position);
          } else {
            homes.push_back(0.0);
          }
        }
        ReturnHomeOptions options;
        options.motor_ids = ids;
        options.home_positions = homes;
        options.velocity_limits_rad_s.assign(
            ids.size(), kDefaultSafeHomeVelocityLimitRadS);
        options.update_rate_hz = witDeploymentProfile().control_rate_hz;
        options.disable_after = true;
        const auto result = ControlledExitExecutor(runtime_).returnHome(options);
        if (!result.accepted) {
          runtime_.deactivateAll();
          throw std::runtime_error("demo safe-home acceptance failed");
        }
      }
      stopDemoTask(
          args[2] == "home" ? "stopped_for_safe_home" : "stopped_disabled");
      return snapshotJson(false);
    }
    if (args[1] != "START" || args.size() < 3) {
      throw std::invalid_argument("DEMO START GRAVITY mode joints csv");
    }
    if (args[2] != "GRAVITY" || args.size() != 6) {
      throw std::invalid_argument(
          "DEMO START GRAVITY free|damped|velocity_lock joints csv");
    }
    ensureNoDemoTask("demo start");
    if (runtime_.state() != RuntimeState::ready ||
        !runtime_.activeMotorIds().empty()) {
      throw std::logic_error(
          "gravity mode requires the whole arm to be disabled");
    }
    const auto& mode = args[3];
    if (mode != "free" && mode != "damped" && mode != "velocity_lock") {
      throw std::invalid_argument("unsupported gravity mode");
    }
    std::vector<std::uint8_t> selected;
    std::istringstream joint_input(args[4]);
    std::string joint;
    while (std::getline(joint_input, joint, ',')) {
      const auto id = motorId(joint);
      if (id > 6 ||
          std::find(selected.begin(), selected.end(), id) != selected.end()) {
        throw std::invalid_argument("gravity joints must be unique J1..J6");
      }
      selected.push_back(id);
    }
    if (selected.empty()) {
      throw std::invalid_argument("select at least one gravity joint");
    }
    if (args[5] != "0" && args[5] != "1") {
      throw std::invalid_argument("gravity csv flag must be 0 or 1");
    }
    if (!demo_hooks_.start_gravity) {
      throw std::logic_error(
          "this witd build has no persistent gravity controller");
    }
    claimControl(client_id);
    try {
      task_csv_enabled_ = args[5] == "1";
      task_csv_path_.clear();
      if (task_csv_enabled_) {
        const auto root = std::filesystem::path(witDeploymentProfile().log_root);
        std::filesystem::create_directories(root);
        const auto stamp = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::system_clock::now().time_since_epoch()).count();
        task_csv_path_ =
            (root / ("gravity-demo-" + std::to_string(stamp) + ".csv")).string();
        task_csv_.open(task_csv_path_, std::ios::out | std::ios::trunc);
        if (!task_csv_) {
          throw std::runtime_error("cannot create gravity CSV log");
        }
        task_csv_ << "elapsed_s";
        for (int id = 1; id <= 6; ++id) {
          task_csv_ << ",j" << id << "_position_rad,j" << id
                    << "_velocity_rad_s,j" << id << "_torque_nm";
        }
        task_csv_ << '\n';
      }
      demo_hooks_.start_gravity(mode, selected);
      task_kind_ = "gravity";
      task_mode_ = mode;
      task_motor_ids_ = selected;
      task_started_ = RuntimeCore::Clock::now();
      task_result_ = "running";
      task_error_.clear();
      return snapshotJson(true);
    } catch (...) {
      // The product hook may fail after preparing or partially enabling the
      // arm.  A failed START must never leave that intermediate state active.
      try {
        if (demo_hooks_.stop_gravity) {
          demo_hooks_.stop_gravity();
        } else {
          runtime_.deactivateAll();
        }
      } catch (...) {
        // Preserve the original startup error returned to the caller.  The
        // runtime will retain its own fault state if disabling also failed.
      }
      if (task_csv_.is_open()) task_csv_.close();
      task_csv_enabled_ = false;
      task_csv_path_.clear();
      control_owner_.reset();
      throw;
    }
  }
  if (method == "MOVE_ARM_POSVEL") {
    ensureNoDemoTask("arm motion");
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
          velocity_limits[index] <= 0.0 ||
          velocity_limits[index] >
              profile(motor_id).safety_limits.command_velocity_max_rad_s) {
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
    }
    runtime_.sendArmPositionVelocity(command, velocity_limits);
    runtime_.heartbeat();
    for (std::size_t index = 0; index < 6; ++index) {
      sessions_.at(static_cast<std::uint8_t>(index + 1)).target_position =
          command[index];
    }
    return "{\"ok\":true}";
  }
  if (method == "MOVE_ARM_MIT") {
    ensureNoDemoTask("arm motion");
    claimControl(client_id);
    if (args.size() != 19) {
      throw std::invalid_argument(
          "MOVE_ARM_MIT q1..q6 kp1..kp6 kd1..kd6");
    }
    const auto active = runtime_.activeMotorIds();
    std::vector<wit::core::JointCommand> commands;
    std::vector<wit::core::MotionLimits> limits;
    commands.reserve(6);
    limits.reserve(6);
    for (std::size_t index = 0; index < 6; ++index) {
      const auto motor_id = static_cast<std::uint8_t>(index + 1);
      const auto& session = sessions_.at(motor_id);
      if (session.mode != "mit" ||
          std::find(active.begin(), active.end(), motor_id) == active.end()) {
        throw std::logic_error("arm motor is not active in MIT mode");
      }
      wit::core::JointCommand command;
      command.motor_id = motor_id;
      command.mode = wit::core::ControlMode::mit;
      command.position = number(args[index + 1]);
      command.kp = number(args[index + 7]);
      command.kd = number(args[index + 13]);
      if (command.position < session.software_min ||
          command.position > session.software_max) {
        throw std::invalid_argument("MIT arm target exceeds software limits");
      }
      commands.push_back(command);
      limits.push_back(profile(motor_id).wire_limits);
    }
    runtime_.sendMitGroup(commands, limits);
    for (const auto& command : commands) {
      sessions_.at(command.motor_id).target_position = command.position;
    }
    return "{\"ok\":true}";
  }
  if (method == "FOLLOW_MIT") {
    ensureNoDemoTask("MIT follower motion");
    claimControl(client_id);
    // One complete seven-axis frame: q[7], dq[7], kp[7], kd[7]. Gravity
    // feed-forward for J1..J6 is calculated inside witd from the active model.
    if (args.size() != 29) {
      throw std::invalid_argument("FOLLOW_MIT q1..q7 dq1..dq7 kp1..kp7 kd1..kd7");
    }
    const auto active = runtime_.activeMotorIds();
    std::vector<double> arm_position(6, 0.0);
    std::vector<double> arm_velocity(6, 0.0);
    std::vector<wit::core::JointCommand> commands;
    std::vector<wit::core::MotionLimits> limits;
    commands.reserve(7);
    limits.reserve(7);
    for (std::size_t index = 0; index < 7; ++index) {
      const auto motor_id = static_cast<std::uint8_t>(index + 1);
      const auto& session = sessions_.at(motor_id);
      if (session.mode != "mit" ||
          std::find(active.begin(), active.end(), motor_id) == active.end()) {
        throw std::logic_error("follower motor is not active in MIT mode");
      }
      wit::core::JointCommand command;
      command.motor_id = motor_id;
      command.mode = wit::core::ControlMode::mit;
      command.position = number(args[index + 1]);
      command.velocity = number(args[index + 8]);
      command.kp = number(args[index + 15]);
      command.kd = number(args[index + 22]);
      if (command.position < session.software_min ||
          command.position > session.software_max) {
        throw std::invalid_argument("MIT follower target exceeds software limits");
      }
      if (index < 6) {
        arm_position[index] = command.position;
        arm_velocity[index] = command.velocity;
      }
      commands.push_back(command);
      limits.push_back(profile(motor_id).wire_limits);
    }
    if (arm_mit_feedforward_) {
      const auto torque = arm_mit_feedforward_(arm_position, arm_velocity);
      if (torque.size() != 6 ||
          !std::all_of(torque.begin(), torque.end(), [](double value) {
            return std::isfinite(value);
          })) {
        throw std::logic_error("MIT feed-forward returned invalid output");
      }
      for (std::size_t index = 0; index < 6; ++index) {
        commands[index].torque_ff = torque[index];
      }
    }
    runtime_.sendMitGroup(commands, limits);
    for (const auto& command : commands) {
      sessions_.at(command.motor_id).target_position = command.position;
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
    if (task_kind_ != "idle") stopDemoTask("released");
    runtime_.deactivateAll();
    control_owner_.reset();
    return snapshotJson(false);
  }
  if (method == "EXIT")
  {
    if (task_kind_ != "idle") stopDemoTask("stopped");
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
    ensureNoDemoTask("arm hold");
    claimControl(client_id);
    if (args.size() < 2 || args.size() > 3) {
      throw std::invalid_argument("HOLD velocity_limit [pos_vel|mit]");
    }
    if (runtime_.state() != RuntimeState::ready) throw std::logic_error("arm hold requires all motors disabled");
    const auto velocity_limit = number(args[1]);
    if (velocity_limit <= 0.0) {
      throw std::invalid_argument("HOLD velocity limit must be positive");
    }
    const auto mode = args.size() == 3 ? args[2] : "pos_vel";
    if (mode != "pos_vel" && mode != "mit") {
      throw std::invalid_argument("HOLD mode must be pos_vel or mit");
    }
    const std::vector<std::uint8_t> ids{1, 2, 3, 4, 5, 6, 7};
    if (mode == "pos_vel") {
      for (const auto id : ids) {
        if (velocity_limit >
                profile(id).safety_limits.command_velocity_max_rad_s) {
          throw std::invalid_argument(
              "HOLD velocity limit exceeds the product command limit");
        }
      }
    }
    // Read the complete group before enabling any motor.  Never reuse an old
    // browser target or a cached sample from a previous process/session.
    observed_ = runtime_.probeDisabledFeedback(ids, std::chrono::milliseconds(500));
    for (const auto id : ids) {
      const auto position = observed_.at(id).motion.position;
      sessions_.at(id).mode = mode;
      sessions_.at(id).target_position = position;
      if (mode == "pos_vel") {
        runtime_.sendPositionVelocity(id, position, velocity_limit);
      } else {
        wit::core::JointCommand command;
        command.motor_id = id;
        command.mode = wit::core::ControlMode::mit;
        command.position = position;
        command.kp = 2.0;
        command.kd = 1.0;
        runtime_.sendMit(id, command, profile(id).wire_limits);
      }
    }
    auto order = witArmEnableOrder();
    order.push_back(7);
    runtime_.activate(
        order, mode == "pos_vel" ? CommandLossPolicy::hold_position
                                 : CommandLossPolicy::disable);
    return snapshotJson(true);
  }
  if (args.size() < 2) throw std::invalid_argument("RPC method requires a motor ID");
  const auto id = motorId(args[1]);
  auto& session = sessions_.at(id);
  if (method == "PREPARE") {
    ensureNoDemoTask("motor prepare");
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
      ensureNoDemoTask("motor enable");
      claimControl(client_id);
      ensureScanned(id);
      if (session.mode.empty()) throw std::logic_error("prepare a control mode before enable");
      const auto position = observed_.at(id).motion.position;
      const auto velocity_limit = args.size() > 3 ? number(args[3]) : 0.2;
      if (session.mode == "pos_vel" &&
          velocity_limit > profile(id).safety_limits.command_velocity_max_rad_s) {
        throw std::invalid_argument("enable velocity exceeds the product command limit");
      }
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
    ensureNoDemoTask("motor motion");
    claimControl(client_id);
    if (args.size() != 9) throw std::invalid_argument("MOVE id mode position velocity velocity_limit kp kd torque");
    const auto& mode = args[2];
    if (mode != session.mode) throw std::logic_error("requested mode was not prepared");
    const auto position = number(args[3]);
    if (mode != "velocity" && (position < session.software_min || position > session.software_max))
      throw std::invalid_argument("target is outside software limits");
    if (mode == "pos_vel") {
      const auto velocity_limit = number(args[5]);
      if (velocity_limit <= 0.0 ||
          velocity_limit >
              profile(id).safety_limits.command_velocity_max_rad_s) {
        throw std::invalid_argument(
            "POS_VEL velocity limit exceeds the product command limit");
      }
      runtime_.sendPositionVelocity(id, position, velocity_limit);
    } else if (mode == "velocity") {
      const auto velocity = number(args[4]);
      if (std::abs(velocity) >
          profile(id).safety_limits.command_velocity_max_rad_s) {
        throw std::invalid_argument(
            "velocity command exceeds the product command limit");
      }
      runtime_.sendVelocity(id, velocity);
    }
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
  bool owns_gripper;
  {
    std::lock_guard<std::mutex> gripper_lock(gripper_mutex_);
    owns_gripper = gripper_owner_ == client_id;
  }
  // A monitor disconnect must not block the RPC mutex waiting for another
  // client's grasp. Only its owner may stop and reap the worker here.
  if (owns_gripper) {
    try {
      stopGripperGrasp("STOPPED");
    } catch (...) {}
  }
  if (!control_owner_.has_value() || *control_owner_ != client_id) return;
  try {
    stopArmPath();
    if (task_kind_ != "idle") {
      stopDemoTask("client_disconnected");
    } else if (!runtime_.tryProtectiveHold()) {
      runtime_.deactivateAll();
    }
  } catch (...) {}
  control_owner_.reset();
}

}  // namespace wit::runtime

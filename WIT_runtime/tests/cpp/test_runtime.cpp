#include "wit/core/vendors/dm/motor_client.hpp"
#include "wit/core/backend/shadow_motor_backend.hpp"
#include "wit/control/kinematics/cartesian_endpoint_trim.hpp"
#include "wit/runtime/runtime.hpp"
#include "wit/runtime/controlled_exit.hpp"
#include "wit/runtime/wit_profile.hpp"
#include "wit/runtime/witd_service.hpp"

#include <algorithm>
#include <cassert>
#include <chrono>
#include <cmath>
#include <cstring>
#include <cstdint>
#include <memory>
#include <mutex>
#include <deque>
#include <map>
#include <optional>
#include <set>
#include <sstream>
#include <stdexcept>
#include <thread>
#include <vector>

#include "profile_expectations.hpp"

namespace {

std::uint32_t floatToUInt(
    double value, double low, double high, int bits) {
  value = std::max(low, std::min(high, value));
  return static_cast<std::uint32_t>(
      (value - low) * ((1U << bits) - 1U) / (high - low));
}

wit::core::CanFrame feedbackFrame(
    std::uint8_t motor_id, std::uint8_t status, double position,
    const wit::core::MotionLimits& limits,
    std::uint8_t mos_temperature = 35,
    std::uint8_t motor_temperature = 33,
    double velocity = 0.0) {
  const auto p = floatToUInt(
      position, -limits.position_max, limits.position_max, 16);
  const auto v = floatToUInt(
      velocity, -limits.velocity_max, limits.velocity_max, 12);
  const auto t = floatToUInt(
      0.0, -limits.torque_max, limits.torque_max, 12);
  return wit::core::CanFrame{
      0,
      {static_cast<std::uint8_t>((status << 4U) | motor_id),
       static_cast<std::uint8_t>((p >> 8U) & 0xFF),
       static_cast<std::uint8_t>(p & 0xFF),
       static_cast<std::uint8_t>((v >> 4U) & 0xFF),
       static_cast<std::uint8_t>(((v & 0x0F) << 4U) | ((t >> 8U) & 0x0F)),
       static_cast<std::uint8_t>(t & 0xFF), mos_temperature,
       motor_temperature},
      false};
}

class ConstantGravity final : public wit::control::IGravityModel {
 public:
  std::size_t degreesOfFreedom() const noexcept override { return 8; }
  std::vector<double> gravity(const std::vector<double>& position) override {
    assert(position.size() == 8);
    return {0.0, -1.0, -7.0, -2.0, 0.0, 0.0, 0.0, 0.0};
  }
};

// Models the HighTorque shared CAN-port command batch. A flush containing
// more than one control mode across enabled motors is a hard failure.
class ModeExclusiveBackend final : public wit::core::IMotorBackend {
 public:
  bool isOpen() const noexcept override { return open_; }
  wit::core::MotorBackendCapabilities capabilities() const override {
    return {"mode-exclusive-mock", "shared-packet", "none",
            true, true, true, false, true, true, true, true};
  }
  std::optional<wit::core::HardwareVersionInfo> hardwareVersionInfo() const override {
    return wit::core::HardwareVersionInfo{"4.6.0", {{1, 4, 14, 1}}};
  }
  void setAllZeros(const std::vector<std::uint8_t>& ids) override {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!enabled_.empty() || ids.size() != 7) {
      throw std::logic_error("mock refused invalid broadcast zero");
    }
    ++zero_count;
    for (const auto id : ids) positions_.at(id) = id == 7 ? readback : 0.0;
  }
  std::size_t zero_count{};
  double readback{};
  void openGripper() {
    std::lock_guard<std::mutex> lock(mutex_);
    positions_.at(7) = 0.5;
  }
  std::atomic<double> velocity{};
  std::atomic_bool omit_last_idle_sample{};
  void configureMotor(
      std::uint8_t motor_id, std::uint16_t,
      const wit::core::MotionLimits& limits) override {
    std::lock_guard<std::mutex> lock(mutex_);
    limits_[motor_id] = limits;
    positions_[motor_id] = 0.0;
  }
  void enable(std::uint8_t motor_id) override {
    std::lock_guard<std::mutex> lock(mutex_);
    enabled_.insert(motor_id);
  }
  void disable(std::uint8_t motor_id) override {
    std::lock_guard<std::mutex> lock(mutex_);
    enabled_.erase(motor_id);
  }
  void clearError(std::uint8_t) override {}
  void setZero(std::uint8_t) override {}
  void storeParameters(std::uint8_t) override {}
  void sendMit(
      std::uint8_t motor_id, const wit::core::JointCommand& command,
      const wit::core::MotionLimits&) override {
    stage(motor_id, command);
  }
  void sendPositionVelocity(
      std::uint8_t motor_id,
      const wit::core::JointCommand& command) override {
    stage(motor_id, command);
  }
  void sendVelocity(
      std::uint8_t motor_id,
      const wit::core::JointCommand& command) override {
    stage(motor_id, command);
  }
  void flushCommands() override {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!enabled_.empty()) {
      std::set<wit::core::ControlMode> modes;
      for (const auto motor_id : enabled_) {
        const auto found = staged_.find(motor_id);
        if (found == staged_.end()) {
          throw std::logic_error("mock shared packet is missing a motor command");
        }
        modes.insert(found->second.mode);
      }
      if (modes.size() != 1) {
        ++mixed_mode_cycles_;
        throw std::logic_error("mock detected MIT/POS_VEL mode mixing");
      }
      if (*modes.begin() == wit::core::ControlMode::mit) {
        ++mit_cycles_;
      } else if (*modes.begin() ==
                 wit::core::ControlMode::position_velocity) {
        ++posvel_cycles_;
      }
    }
    staged_.clear();
    enqueueFeedbackLocked();
  }
  void requestFeedback() override {
    std::lock_guard<std::mutex> lock(mutex_);
    enqueueFeedbackLocked();
    if (omit_last_idle_sample && !feedback_.empty()) feedback_.pop_back();
  }
  std::optional<wit::core::MotionFeedback> receiveFeedback(
      std::chrono::milliseconds) override {
    std::lock_guard<std::mutex> lock(mutex_);
    if (feedback_.empty()) return std::nullopt;
    auto result = feedback_.front();
    feedback_.pop_front();
    return result;
  }
  void close() noexcept override {
    std::lock_guard<std::mutex> lock(mutex_);
    open_ = false;
  }
  std::size_t mixedModeCycles() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return mixed_mode_cycles_;
  }
  std::size_t mitCycles() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return mit_cycles_;
  }
  std::size_t posvelCycles() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return posvel_cycles_;
  }

 private:
  void stage(
      std::uint8_t motor_id, const wit::core::JointCommand& command) {
    std::lock_guard<std::mutex> lock(mutex_);
    staged_[motor_id] = command;
  }
  void enqueueFeedbackLocked() {
    feedback_.clear();
    for (const auto& [motor_id, limits] : limits_) {
      (void)limits;
      feedback_.push_back(wit::core::MotionFeedback{
          motor_id,
          static_cast<std::uint8_t>(enabled_.count(motor_id) ? 1 : 0),
          positions_[motor_id], velocity, 0.0, 35.0, 33.0, 0.0});
    }
  }

  mutable std::mutex mutex_;
  bool open_{true};
  std::map<std::uint8_t, wit::core::MotionLimits> limits_;
  std::map<std::uint8_t, double> positions_;
  std::set<std::uint8_t> enabled_;
  std::map<std::uint8_t, wit::core::JointCommand> staged_;
  std::deque<wit::core::MotionFeedback> feedback_;
  std::size_t mixed_mode_cycles_{};
  std::size_t mit_cycles_{};
  std::size_t posvel_cycles_{};
};

class FakeTransport final : public wit::core::ICanTransport {
 public:
  explicit FakeTransport(bool auto_reply = false)
      : auto_reply(auto_reply) {}
  bool isOpen() const noexcept override { return open; }
  void send(const wit::core::CanFrame& frame) override {
    std::lock_guard<std::mutex> lock(mutex);
    frames.push_back(frame);
    if (!auto_reply || drop_replies || frame.arbitration_id == 0 ||
        frame.data.size() != 8) {
      return;
    }
    const auto motor_id = static_cast<std::uint8_t>(
        frame.arbitration_id >= 0x100U && frame.arbitration_id <= 0x1FFU
            ? frame.arbitration_id - 0x100U
            : frame.arbitration_id);
    if (frame.data.back() == 0xFC &&
        std::all_of(frame.data.begin(), frame.data.end() - 1,
                    [](std::uint8_t value) { return value == 0xFF; })) {
      enabled[motor_id] = true;
    } else if (frame.data.back() == 0xFD &&
               std::all_of(frame.data.begin(), frame.data.end() - 1,
                           [](std::uint8_t value) { return value == 0xFF; })) {
      enabled[motor_id] = false;
    }
    const auto limits = motion_limits.find(motor_id);
    if (limits != motion_limits.end()) {
      auto velocity = velocities[motor_id];
      auto& sequence = velocity_sequences[motor_id];
      if (!sequence.empty()) {
        velocity = sequence.front();
        sequence.pop_front();
      }
      replies.push_back(feedbackFrame(
          motor_id,
          forced_status.count(motor_id) ? forced_status[motor_id]
                                        : (enabled[motor_id] ? 1 : 0),
          positions[motor_id], limits->second, mos_temperature,
          motor_temperature, velocity));
    }
  }
  std::optional<wit::core::CanFrame> receive(
      std::chrono::milliseconds) override {
    std::lock_guard<std::mutex> lock(mutex);
    if (replies.empty()) {
      return std::nullopt;
    }
    auto frame = replies.front();
    replies.pop_front();
    return frame;
  }
  void close() noexcept override { open = false; }

  std::vector<wit::core::CanFrame> snapshot() const {
    std::lock_guard<std::mutex> lock(mutex);
    return frames;
  }

  void dropFutureReplies() {
    std::lock_guard<std::mutex> lock(mutex);
    drop_replies = true;
    replies.clear();
  }

  bool open{true};
  bool auto_reply{false};
  bool drop_replies{false};
  std::uint8_t mos_temperature{35};
  std::uint8_t motor_temperature{33};
  mutable std::mutex mutex;
  std::vector<wit::core::CanFrame> frames;
  std::deque<wit::core::CanFrame> replies;
  std::map<std::uint8_t, bool> enabled;
  std::map<std::uint8_t, std::uint8_t> forced_status;
  std::map<std::uint8_t, double> positions;
  std::map<std::uint8_t, double> velocities;
  std::map<std::uint8_t, std::deque<double>> velocity_sequences;
  std::map<std::uint8_t, wit::core::MotionLimits> motion_limits;
};

wit::core::JointCommand mitCommand(std::uint8_t motor_id, double position) {
  return wit::core::JointCommand{
      motor_id, wit::core::ControlMode::mit, position, 0.0, 2.0, 1.0, -0.5};
}

double float32LittleEndian(
    const wit::core::CanFrame& frame, std::size_t offset) {
  assert(frame.data.size() >= offset + sizeof(float));
  const std::uint32_t raw =
      static_cast<std::uint32_t>(frame.data[offset]) |
      (static_cast<std::uint32_t>(frame.data[offset + 1]) << 8U) |
      (static_cast<std::uint32_t>(frame.data[offset + 2]) << 16U) |
      (static_cast<std::uint32_t>(frame.data[offset + 3]) << 24U);
  float value{};
  std::memcpy(&value, &raw, sizeof(value));
  return value;
}

void testFullArmProtectiveHold(bool disconnect) {
  using namespace wit;
  using namespace std::chrono_literals;
  const auto require = [](bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
  };

  auto transport = std::make_unique<FakeTransport>(true);
  auto* bus = transport.get();
  runtime::RuntimeCore arm(
      {true, 80ms, 200.0, 50ms, 100ms, 64},
      std::make_unique<core::DmMotorClient>(std::move(transport)));
  const double measured_position = disconnect ? 0.0 : 0.20;
  const core::MotionLimits limits{12.5, 10.0, 28.0};
  for (std::uint8_t id = 1; id <= 7; ++id) {
    bus->motion_limits[id] = limits;
    bus->positions[id] = id == 4 ? measured_position : 0.0;
    arm.configureJoint(id, 0x10 + id, limits, {-2.0, 2.0, 3.0, 70.0, 60.0, 0.02});
  }
  arm.start();
  runtime::WitdService service(arm);
  require(service.handle(1, "HELLO").find("shutdown_idle") == std::string::npos &&
              service.handle(1, "SHUTDOWN_IDLE bogus").find("\"ok\":false") !=
                  std::string::npos,
          "standalone runtime allowed shutdown by a Web client");
  require(service.handle(1, "HELLO").find("zero_all") == std::string::npos &&
              service.handle(1, "ZERO_ALL").find("does not support") !=
                  std::string::npos &&
              service.handle(1, "HARDWARE_INFO").find("unavailable") !=
                  std::string::npos,
          "DM backend exposed unsupported broadcast zero or firmware");
  require(service.handle(1, "HOLD 0.5").find("\"ok\":true") != std::string::npos,
          "full-arm POS_VEL activation failed");
  const auto waitForState = [&arm, &service](runtime::RuntimeState state) {
    const auto deadline = runtime::RuntimeCore::Clock::now() + 400ms;
    while (arm.state() != state && runtime::RuntimeCore::Clock::now() < deadline) {
      // A second client polling state must not keep the motion lease alive.
      service.handle(2, "SNAPSHOT");
      std::this_thread::sleep_for(2ms);
    }
    return arm.state() == state;
  };
  const auto enabled_deadline = runtime::RuntimeCore::Clock::now() + 250ms;
  while (runtime::RuntimeCore::Clock::now() < enabled_deadline) {
    const auto feedback = arm.feedbackSnapshot();
    if (feedback.size() == 7 &&
        std::all_of(feedback.begin(), feedback.end(), [](const auto& entry) {
          return entry.second.motion.status_code == 1;
        })) {
      break;
    }
    service.handle(1, "SNAPSHOT");
    std::this_thread::sleep_for(2ms);
  }

  constexpr auto move = "MOVE_ARM_POSVEL 0 0 0 0.4 0 0 0.5 0.5 0.5 0.5 0.5 0.5";
  require(service.handle(1, move).find("\"ok\":true") != std::string::npos,
          "failed to set a moving target before protective hold");
  if (disconnect) service.clientDisconnected(1);
  require(waitForState(runtime::RuntimeState::protective_hold),
          "controller loss with healthy feedback did not hold the arm");
  require(service.handle(1, move).find("protective hold") != std::string::npos,
          "a trajectory command resumed a protective hold");
  if (!disconnect) service.clientDisconnected(1);

  // Run past another complete watchdog interval without a controlling client.
  std::this_thread::sleep_for(100ms);
  const auto frames = bus->snapshot();
  const auto stop = [](const core::CanFrame& frame) {
    return frame.data.size() == 8 && frame.data.back() == 0xFD &&
           std::all_of(frame.data.begin(), frame.data.end() - 1,
                       [](std::uint8_t value) { return value == 0xFF; });
  };
  const auto j4 = std::find_if(frames.rbegin(), frames.rend(), [](const auto& frame) {
    return frame.arbitration_id == 0x104;
  });
  require(j4 != frames.rend() &&
          std::abs(float32LittleEndian(*j4, 0) - measured_position) < 0.001,
          "protective hold is retaining a stale trajectory target");
  require(arm.activeMotorIds().size() == 7 &&
          std::none_of(frames.begin(), frames.end(), stop),
          "protective hold disabled an axis");
  require(service.handle(3, move).find("protective hold") != std::string::npos,
          "a different client can send motion while protection is latched");

  const auto home = service.handle(2, "EXIT home 1");
  require(home.find("\"completed\":true") != std::string::npos,
          "an operator could not request home from protective hold");
  if (disconnect) {
    require(home.find("\"accepted\":true") != std::string::npos &&
            arm.state() == runtime::RuntimeState::ready && arm.activeMotorIds().empty(),
            "a verified return home did not disable the arm");
    return;
  }
  require(home.find("\"accepted\":false") != std::string::npos &&
          arm.state() == runtime::RuntimeState::protective_hold && arm.activeMotorIds().size() == 7,
          "an unverified return home did not fall back to protective hold");

  bus->dropFutureReplies();
  require(waitForState(runtime::RuntimeState::fault) && arm.activeMotorIds().empty() &&
          arm.fault().find("feedback became stale") != std::string::npos,
          "protective hold masked an actual motor feedback fault");
  const auto fault_frames = bus->snapshot();
  require(std::count_if(fault_frames.begin(), fault_frames.end(), stop) == 7,
          "motor feedback loss did not disable every active axis");
}

void testStreamedTrackingStep(const wit::runtime::PosVelCompensationProfile& profile) {
  const auto settlingTime = [&profile](double maximum_step) {
    wit::control::CartesianEndpointTrim tracking(
        {profile.continuous_tracking_gain, maximum_step,
         profile.continuous_tracking_maximum_total_rad, 0.0007});
    tracking.reset(1);
    constexpr double load_error = 0.12;
    constexpr double goal_tolerance = 0.025;
    for (int sample = 0; sample < 1000; ++sample) {
      const auto residual = load_error - tracking.trim().front();
      if (residual <= goal_tolerance) {
        return sample / profile.continuous_tracking_rate_hz;
      }
      tracking.updateJointTracking({1.0}, {1.0 - residual}, {0.0}, {2.0});
    }
    throw std::runtime_error("bounded tracking did not settle under a simulated constant load");
  };
  const auto regular_time = settlingTime(profile.continuous_tracking_maximum_step_rad);
  const auto streamed_time = settlingTime(profile.continuous_tracking_streamed_maximum_step_rad);
  if (streamed_time > regular_time * 0.51) {
    throw std::runtime_error("streamed compensation does not converge faster on large errors");
  }

  for (const auto maximum_step : {profile.continuous_tracking_maximum_step_rad,
                                  profile.continuous_tracking_streamed_maximum_step_rad}) {
    wit::control::CartesianEndpointTrim tracking(
        {profile.continuous_tracking_gain, maximum_step,
         profile.continuous_tracking_maximum_total_rad, 0.0007});
    tracking.updateJointTracking({1.0}, {0.995}, {0.0}, {2.0});
    if (std::abs(tracking.trim().front() - 0.00005) > 1.0e-12) {
      throw std::runtime_error("streamed step limit changed the small-error correction");
    }
  }
}

void testAtomicMitFollowerFrame() {
  using namespace wit;
  using namespace std::chrono_literals;
  const auto require = [](bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
  };
  const auto ok = [](const std::string& response) {
    return response.find("\"ok\":true") != std::string::npos;
  };

  auto backend = std::make_unique<ModeExclusiveBackend>();
  auto* bus = backend.get();
  runtime::RuntimeConfig config;
  config.hardware_enabled = true;
  config.watchdog_timeout = 100ms;
  config.control_rate_hz = 200.0;
  config.feedback_timeout = 80ms;
  config.feedback_startup_grace = 80ms;
  config.idle_feedback_interval = 5ms;
  runtime::RuntimeCore arm(config, std::move(backend));
  const core::MotionLimits limits{12.5, 10.0, 10.0};
  const runtime::JointSafetyLimit safety{
      -4.0, 4.0, 3.0, 70.0, 60.0, 0.02};
  for (std::uint8_t id = 1; id <= 7; ++id) {
    arm.configureJoint(id, static_cast<std::uint16_t>(0x10U + id),
                       limits, safety);
  }
  arm.start();
  runtime::WitdService service(
      arm, "mit-follower", {}, {},
      [](const std::vector<double>& q, const std::vector<double>& dq) {
        if (q.size() != 6 || dq.size() != 6) {
          throw std::runtime_error("bad MIT feed-forward layout");
        }
        return std::vector<double>{0.0, -1.0, -2.0, -0.5, 0.0, 0.0};
      });
  require(service.handle(9, "HELLO").find("follow_mit_v2") !=
              std::string::npos,
          "witd did not advertise the atomic MIT follower feature");
  require(ok(service.handle(1, "HOLD 0.2 mit")),
          "full-arm MIT activation failed");
  const bool dm = runtime::witDeploymentProfile().transport_type ==
                  "dm_usb2can_serial";
  const std::string frame = std::string("FOLLOW_MIT ") +
      (dm ? "0 -0.1 -0.2 -0.1 0 0 0.3 " : "0 0.1 0.2 -0.1 0 0 0.3 ") +
      "0 0.2 0.2 0 0 0 0 "
      "40 60 100 18 15 15 15 "
      "3 4 5 2 0.2 0.2 0.2";
  require(ok(service.handle(1, frame)),
          "atomic MIT follower frame was rejected");
  const auto deadline = runtime::RuntimeCore::Clock::now() + 80ms;
  while (bus->mitCycles() < 3 &&
         runtime::RuntimeCore::Clock::now() < deadline) {
    service.handle(1, "SNAPSHOT");
    std::this_thread::sleep_for(3ms);
  }
  require(bus->mitCycles() >= 3 && bus->mixedModeCycles() == 0,
          "atomic MIT follower did not produce clean MIT cycles");
  require(service.handle(1, "FOLLOW_MIT 0").find("q1..q7") !=
              std::string::npos,
          "malformed MIT follower frame was not rejected");
  service.clientDisconnected(1);
  require(arm.state() == runtime::RuntimeState::ready &&
              arm.activeMotorIds().empty(),
          "MIT follower disconnect did not fail closed");
  arm.shutdown();
}

void testNativeWebTasks() {
  using namespace wit;
  using namespace std::chrono_literals;
  const auto require = [](bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
  };
  const auto ok = [](const std::string& response) {
    return response.find("\"ok\":true") != std::string::npos;
  };
  auto backend = std::make_unique<ModeExclusiveBackend>();
  auto* bus = backend.get();
  auto shadow = std::make_unique<ModeExclusiveBackend>();
  auto* simulator = shadow.get();
  runtime::RuntimeCore arm({true, 250ms, 200.0, 80ms, 80ms, 64, 3, 5ms},
      std::make_unique<core::ShadowMotorBackend>(
          std::move(backend), std::move(shadow), ""));
  for (std::uint8_t id = 1; id <= 7; ++id) {
    arm.configureJoint(id, id, {12.5, 10.0, 10.0},
                       {-4.0, 4.0, 3.0, 70.0, 60.0, 0.02});
  }
  arm.start();
  std::atomic_bool stopping{false};
  const std::string token(64, 'a');
  const auto shutdown = "SHUTDOWN_IDLE " + token;
  {
    runtime::WitdService monitor(
        arm, "monitor", {}, {}, {}, {true, "", &stopping});
    const auto hello = monitor.handle(1, "HELLO");
    require(hello.find("\"read_only\":true") != std::string::npos &&
                hello.find("\"features\":[]") != std::string::npos &&
                !ok(monitor.handle(1, shutdown)) &&
                !ok(monitor.handle(1, "HOLD 0.5")) &&
                ok(monitor.handle(1, "TELEMETRY")) && !stopping.load(),
            "read-only monitor accepted or advertised control");
  }
  runtime::WitdService service(
      arm, "web", {}, {}, {}, {false, token, &stopping});
  const auto hello = service.handle(1, "HELLO");
  const auto product = runtime::witDeploymentProfile().transport_type ==
      "dm_usb2can_serial" ? "DM_REBOT_V1" : "WIT_REBOT_HT_V1";
  require(hello.find(std::string("\"product\":\"") + product + "\"") != std::string::npos,
          "HELLO did not report the selected product");
  for (auto feature : {"arm_path", "hardware_info", "zero_all", "follow_mit_v2",
                       "shutdown_idle"}) {
    require(hello.find(feature) != std::string::npos, "missing Web RPC capability");
  }
  require(hello.find(token) == std::string::npos &&
              !ok(service.handle(2, "SHUTDOWN_IDLE invalid")) &&
              !ok(service.handle(2, "SHUTDOWN_IDLE")) && !stopping.load(),
          "idle shutdown exposed or failed to check the launch token");
  require(service.handle(1, "HARDWARE_INFO").find("\"version\":\"4.14.1\"") !=
              std::string::npos, "firmware information missing");
  bus->velocity = 0.08;
  require(!ok(service.handle(1, "ZERO_ALL")) && bus->zero_count == 0,
          "broadcast zero accepted moving motors");
  bus->velocity = 0.0;
  bus->readback = 0.006;
  require(!ok(service.handle(1, "ZERO_ALL")) && bus->zero_count == 1,
          "broadcast zero accepted an out-of-tolerance readback");
  bus->readback = 0.0;
  require(ok(service.handle(1, "ZERO_ALL")) && bus->zero_count == 2 &&
              simulator->zero_count == 0,
          "stationary all-motor zero failed while disabled");
  constexpr auto valid =
      "ARM_PATH START 0.1 0.5 3 0,0,0,0,0,0 0.01,0,0,0,0,0 0.02,0,0,0,0,0";
  require(!ok(service.handle(1, valid)), "path accepted without hold");
  require(ok(service.handle(1, "HOLD 0.5")), "path activation failed");
  require(!ok(service.handle(2, shutdown)) && !stopping.load(),
          "shutdown accepted with an active arm");
  require(!ok(service.handle(1, "ZERO_ALL")) && bus->zero_count == 2,
          "broadcast zero accepted active drives");
  const auto ready = runtime::RuntimeCore::Clock::now() + 150ms;
  while (bus->posvelCycles() < 3 && runtime::RuntimeCore::Clock::now() < ready) {
    std::this_thread::sleep_for(2ms);
  }
  for (const auto request : {
        "ARM_PATH START 0.1 0.5 2 0,0,0,0,0,0 0.3,0,0,0,0,0",
        "ARM_PATH START 0.1 0.5 2 0.2,0,0,0,0,0 0.21,0,0,0,0,0",
        "ARM_PATH START 0.1 100 2 0,0,0,0,0,0 0,0,0,0,0,0",
        "ARM_PATH START 0.1 0.5 2 0,0,0,0,0,0 0,0,0,0,0,0x",
        "ARM_PATH START 0.1 0.5 2 0,0,0,0,0,0 0,0,0,0,0,nan",
        "ARM_PATH START 0.1 0.5 2 0,0,0,0,0,0 0,0,0,0,0,0,",
        "ARM_PATH START 0.1 0.5 2 0,0,0,0,0,0 0,0,0,0,0",
        "MOVE 7 pos_vel 0.2 0 100 0 0 0"}) {
    require(!ok(service.handle(1, request)), "invalid motion accepted");
  }
  require(!ok(service.handle(2, valid)), "non-owner started the path");
  const auto native_path = service.handle(
      1,
      "ARM_PATH START 0.02 0.5 3 "
      "0,0,0,0,0,0 0.01,0,0,0,0,0 0.02,0,0,0,0,0");
  require(native_path.find("\"result\":\"running\"") != std::string::npos,
          "native arm path did not start");
  auto native_status = std::string{};
  const auto native_deadline = runtime::RuntimeCore::Clock::now() + 300ms;
  do {
    std::this_thread::sleep_for(2ms);
    native_status = service.handle(1, "ARM_PATH STATUS");
  } while (native_status.find("\"active\":true") != std::string::npos &&
           runtime::RuntimeCore::Clock::now() < native_deadline);
  require(native_status.find("\"result\":\"done\"") != std::string::npos,
          "native arm path did not complete");

  const auto stoppable_path = service.handle(
      1,
      "ARM_PATH START 0.1 0.5 3 "
      "0.02,0,0,0,0,0 0.03,0,0,0,0,0 0.04,0,0,0,0,0");
  require(stoppable_path.find("\"result\":\"running\"") != std::string::npos,
          "stoppable native arm path did not start");
  require(!ok(service.handle(2, "ARM_PATH STOP")) &&
              !ok(service.handle(1, "LIMIT 1 -0.5 0.5")) &&
              !ok(service.handle(1, "MOVE_ARM_POSVEL 0 0 0 0 0 0 0.2 0.2 0.2 0.2 0.2 0.2")),
          "concurrent motion or non-owner path stop accepted");
  const auto stopped_path = service.handle(1, "ARM_PATH STOP");
  require(stopped_path.find("\"result\":\"stopped\"") != std::string::npos,
          "native arm path did not stop into measured hold");
  require(arm.state() == runtime::RuntimeState::active,
          "stopping native arm path disabled the arm");

  require(ok(service.handle(1, valid)), "path restart after stop failed");
  service.clientDisconnected(2);
  require(service.handle(1, "ARM_PATH STATUS").find("\"active\":true") !=
              std::string::npos, "monitor disconnect stopped the owner");
  service.clientDisconnected(1);
  require(arm.state() == runtime::RuntimeState::protective_hold &&
              arm.activeMotorIds().size() == 7,
          "disconnect during a path did not latch a protective hold");
  require(!ok(service.handle(2, shutdown)) && !stopping.load(),
          "shutdown accepted while holding the arm after a disconnect");
  require(!ok(service.handle(2, valid)), "path bypassed the protective hold");
  require(ok(service.handle(2, "EXIT disable")), "failed to leave protective hold");

  const auto initial_cycles = bus->posvelCycles();
  require(ok(service.handle(3, "HOLD 0.5")), "path watchdog setup failed");
  const auto deadline = runtime::RuntimeCore::Clock::now() + 150ms;
  while (bus->posvelCycles() < initial_cycles + 3 &&
         runtime::RuntimeCore::Clock::now() < deadline) {
    std::this_thread::sleep_for(2ms);
  }
  require(ok(service.handle(
      3, "ARM_PATH START 0.2 0.5 4 "
         "0,0,0,0,0,0 0.01,0,0,0,0,0 0.02,0,0,0,0,0 0.03,0,0,0,0,0")),
      "watchdog path did not start");
  const auto expires = runtime::RuntimeCore::Clock::now() + 500ms;
  while (arm.state() == runtime::RuntimeState::active &&
         runtime::RuntimeCore::Clock::now() < expires) {
    service.handle(2, "ARM_PATH STATUS");
    std::this_thread::sleep_for(5ms);
  }
  require(arm.state() == runtime::RuntimeState::protective_hold,
          "worker or monitor bypassed the motion-lease watchdog");
  service.clientDisconnected(3);
  require(ok(service.handle(2, "EXIT disable")), "watchdog cleanup failed");

  bus->openGripper();
  const auto before_grasp = bus->posvelCycles();
  require(ok(service.handle(5, "HOLD 0.5")), "gripper hold failed");
  const auto grasp_ready = runtime::RuntimeCore::Clock::now() + 150ms;
  while (bus->posvelCycles() < before_grasp + 3 &&
         runtime::RuntimeCore::Clock::now() < grasp_ready) {
    std::this_thread::sleep_for(2ms);
  }
  require(ok(service.handle(5, "GRIPPER GRASP START soft 0.01")),
          "gripper disconnect test setup failed");
  require(ok(service.handle(6, "TELEMETRY")), "gripper monitor failed");
  service.clientDisconnected(6);
  require(service.handle(5, "GRIPPER GRASP STATUS").find("\"active\":true") !=
              std::string::npos &&
              !ok(service.handle(7, "GRIPPER GRASP STOP")),
          "monitor disconnect blocked the worker or cleared gripper ownership");
  service.clientDisconnected(5);
  require(service.handle(7, "GRIPPER GRASP STATUS").find(
              "\"grasp_result\":\"STOPPED\"") != std::string::npos &&
              arm.state() == runtime::RuntimeState::protective_hold,
          "owner disconnect failed to stop grasp and hold the arm");
  require(ok(service.handle(7, "EXIT disable")), "gripper cleanup failed");

  require(ok(service.handle(2, "PREPARE 1 pos_vel")) &&
              !ok(service.handle(4, shutdown)) && !stopping.load(),
          "idle shutdown ignored a control lease");
  service.clientDisconnected(2);
  bus->omit_last_idle_sample = true;
  std::this_thread::sleep_for(20ms);
  require(!ok(service.handle(4, shutdown)) && !stopping.load(),
          "idle shutdown accepted incomplete feedback");
  bus->omit_last_idle_sample = false;
  require(ok(service.handle(4, shutdown)) && stopping.load() &&
              !ok(service.handle(3, "HOLD 0.5")) && arm.activeMotorIds().empty(),
          "idle shutdown did not prevent later activation");
  arm.shutdown();
}

void testGravityStopRestoresPosVel() {
  using namespace wit;
  using namespace std::chrono_literals;
  const auto require = [](bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
  };
  const auto ok = [](const std::string& response) {
    return response.find("\"ok\":true") != std::string::npos;
  };

  auto backend = std::make_unique<ModeExclusiveBackend>();
  auto* bus = backend.get();
  runtime::RuntimeConfig config;
  config.hardware_enabled = true;
  config.watchdog_timeout = 250ms;
  config.control_rate_hz = 200.0;
  config.feedback_timeout = 80ms;
  config.feedback_startup_grace = 80ms;
  config.idle_feedback_interval = 5ms;
  runtime::RuntimeCore arm(config, std::move(backend));
  const core::MotionLimits limits{12.5, 10.0, 10.0};
  const runtime::JointSafetyLimit safety{
      -4.0, 4.0, 3.0, 70.0, 60.0, 0.02};
  for (std::uint8_t id = 1; id <= 7; ++id) {
    arm.configureJoint(id, static_cast<std::uint16_t>(0x10U + id),
                       limits, safety);
  }
  arm.start();

  const auto startGravity = [&arm]() {
    control::GravityClosedLoopConfig gravity;
    gravity.kp = std::vector<double>(6, 2.0);
    gravity.kd = std::vector<double>(6, 1.0);
    gravity.target_scales = {0.02, 0.90, 0.90, 0.80, 0.50, 0.80};
    gravity.torque_limits = {6.0, 9.0, 9.0, 3.0, 3.0, 3.0};
    arm.attachGravityController(
        std::make_unique<control::GravityClosedLoopController>(
            gravity, std::make_unique<ConstantGravity>()),
        {1, 2, 3, 4, 5, 6});
    arm.prepareGravityControl(200ms, {7});
    arm.activate({3, 4, 5, 6, 2, 1, 7});
  };
  runtime::WitdService::DemoHooks hooks;
  hooks.start_gravity = [&startGravity](const std::string&, const auto&) {
    startGravity();
  };
  hooks.stop_gravity = [&arm] { arm.stopGravityControl(); };
  runtime::WitdService service(arm, "gravity-posvel-regression", {}, hooks);

  require(ok(service.handle(
              1, "DEMO START GRAVITY damped 1,2,3,4,5,6 0")),
          "gravity demo did not start");
  const auto gravity_deadline = runtime::RuntimeCore::Clock::now() + 150ms;
  while (bus->mitCycles() < 3 &&
         runtime::RuntimeCore::Clock::now() < gravity_deadline) {
    service.handle(1, "SNAPSHOT");
    std::this_thread::sleep_for(3ms);
  }
  require(arm.state() == runtime::RuntimeState::active &&
              bus->mitCycles() >= 3 && bus->mixedModeCycles() == 0,
          "gravity control did not run clean MIT cycles");

  const auto stopped = service.handle(1, "DEMO STOP disable");
  require(ok(stopped) &&
              stopped.find("\"result\":\"stopped_disabled\"") !=
                  std::string::npos,
          "gravity demo did not report a disabled stop");
  require(arm.state() == runtime::RuntimeState::ready &&
              arm.activeMotorIds().empty() &&
              !arm.gravityControlSnapshot().has_value(),
          "gravity stop left runtime control state active");
  const auto disabled_feedback_deadline =
      runtime::RuntimeCore::Clock::now() + 150ms;
  while (runtime::RuntimeCore::Clock::now() < disabled_feedback_deadline) {
    const auto feedback = arm.feedbackSnapshot();
    if (feedback.size() == 7 &&
        std::all_of(feedback.begin(), feedback.end(), [](const auto& entry) {
          return entry.second.motion.status_code == 0;
        })) {
      break;
    }
    std::this_thread::sleep_for(3ms);
  }
  const auto disabled_feedback = arm.feedbackSnapshot();
  require(disabled_feedback.size() == 7 &&
              std::all_of(
                  disabled_feedback.begin(), disabled_feedback.end(),
                  [](const auto& entry) {
                    return entry.second.motion.status_code == 0;
                  }),
          "gravity stop did not preserve refreshed disabled feedback");

  require(ok(service.handle(2, "HOLD 0.5")),
          "manual POS_VEL enable failed after gravity stop");
  require(service.handle(
              2, "MOVE_ARM_POSVEL 0 0 0 0 0 0 100 100 100 100 100 100")
              .find("exceeds limits") != std::string::npos,
          "service accepted a POS_VEL speed above the product limit");
  // J2/J3 have opposite operating ranges on DM and Panthera-HT.
  const bool dm = runtime::witDeploymentProfile().transport_type ==
                  "dm_usb2can_serial";
  const auto move = dm
      ? "MOVE_ARM_POSVEL 0 -0.1 -0.1 0.1 0 0 0.5 0.5 0.5 0.5 0.5 0.5"
      : "MOVE_ARM_POSVEL 0 0.1 0.1 0.1 0 0 0.5 0.5 0.5 0.5 0.5 0.5";
  const auto posvel_before = bus->posvelCycles();
  for (int cycle = 0; cycle < 12; ++cycle) {
    const auto response = service.handle(2, move);
    if (!ok(response)) {
      std::ostringstream detail;
      detail << "streamed POS_VEL failed after gravity stop: " << response
             << "; state=" << runtime::toString(arm.state())
             << "; fault=" << arm.fault() << "; active=";
      for (const auto id : arm.activeMotorIds()) detail << static_cast<int>(id) << ',';
      throw std::runtime_error(
          detail.str());
    }
    std::this_thread::sleep_for(6ms);
  }
  require(arm.state() == runtime::RuntimeState::active &&
              bus->posvelCycles() >= posvel_before + 5 &&
              bus->mixedModeCycles() == 0,
          "MIT commands leaked into post-gravity POS_VEL cycles");
  require(ok(service.handle(2, "EXIT disable")),
          "post-gravity POS_VEL session did not disable");

  // MIT must use the same atomic disabled-feedback handoff as POS_VEL.  The
  // old Web path enabled one joint at a time and could reuse a stale sample
  // for the remaining joints after a process restart.
  const auto mit_before_hold = bus->mitCycles();
  require(ok(service.handle(3, "HOLD 0.5 mit")),
          "atomic full-arm MIT hold failed");
  const auto mit_hold_deadline =
      runtime::RuntimeCore::Clock::now() + 150ms;
  while (bus->mitCycles() < mit_before_hold + 3 &&
         runtime::RuntimeCore::Clock::now() < mit_hold_deadline) {
    service.handle(3, "SNAPSHOT");
    std::this_thread::sleep_for(3ms);
  }
  require(arm.state() == runtime::RuntimeState::active &&
              arm.activeMotorIds().size() == 7 &&
              bus->mitCycles() >= mit_before_hold + 3 &&
              bus->mixedModeCycles() == 0,
          "atomic MIT hold did not activate one coherent motor group");
  require(ok(service.handle(3, "EXIT disable")),
          "atomic MIT hold did not disable cleanly");

  const auto mit_before_restart = bus->mitCycles();
  require(ok(service.handle(
              3, "DEMO START GRAVITY free 1,2,3,4,5,6 0")),
          "gravity could not restart after POS_VEL");
  const auto restart_deadline = runtime::RuntimeCore::Clock::now() + 150ms;
  while (bus->mitCycles() < mit_before_restart + 3 &&
         runtime::RuntimeCore::Clock::now() < restart_deadline) {
    service.handle(3, "SNAPSHOT");
    std::this_thread::sleep_for(3ms);
  }
  require(bus->mitCycles() >= mit_before_restart + 3 &&
              bus->mixedModeCycles() == 0,
          "restarted gravity did not run clean MIT cycles");
  service.clientDisconnected(3);
  require(arm.state() == runtime::RuntimeState::ready &&
              arm.activeMotorIds().empty() &&
              !arm.gravityControlSnapshot().has_value(),
          "gravity client disconnect did not clear runtime gravity state");

  runtime::WitdService::DemoHooks failing_hooks;
  failing_hooks.start_gravity = [&startGravity](const std::string&, const auto&) {
    startGravity();
    throw std::runtime_error("injected failure after gravity activation");
  };
  failing_hooks.stop_gravity = [&arm] { arm.stopGravityControl(); };
  runtime::WitdService failing_service(
      arm, "gravity-start-failure", {}, std::move(failing_hooks));
  require(failing_service
                  .handle(4, "DEMO START GRAVITY damped 1,2,3,4,5,6 0")
                  .find("injected failure") != std::string::npos,
          "injected gravity startup failure was not reported");
  require(arm.state() == runtime::RuntimeState::ready &&
              arm.activeMotorIds().empty() &&
              !arm.gravityControlSnapshot().has_value() &&
              bus->mixedModeCycles() == 0,
          "gravity startup failure did not atomically clean up");
  arm.shutdown();
}

}  // namespace

int main() {
  using namespace wit;

  testGravityStopRestoresPosVel();
  testAtomicMitFollowerFrame();
  testNativeWebTasks();
  testFullArmProtectiveHold(false);
  testFullArmProtectiveHold(true);

  const auto profiles = runtime::witAllJointProfiles();
  assert(profiles.size() == 7);
  assert(std::all_of(profiles.begin(), profiles.end(), [](const auto& profile) {
    return profile.safety_limits.command_velocity_max_rad_s > 0.0 &&
           profile.safety_limits.command_velocity_max_rad_s <=
               profile.wire_limits.velocity_max;
  }));
  checkActiveProfile();
  const auto deployment = runtime::witDeploymentProfile();
  const bool dm_profile = deployment.transport_type == "dm_usb2can_serial";
  if (dm_profile)
  {
    assert(profiles[0].motor_model == "J4340P");
    assert(profiles[2].motor_model == "J4340P");
    assert(profiles[3].motor_model == "J4310");
    assert(profiles[6].motor_model == "J4310");
    assert(deployment.vendor_config.empty());
    assert(deployment.device == "/dev/ttyACM0");
    assert(deployment.baud == 921600);
    assert(deployment.control_rate_hz == 200.0);
    assert(std::abs(profiles[0].wire_limits.torque_max - 28.0) < 1e-12);
    assert(std::abs(profiles[3].wire_limits.torque_max - 10.0) < 1e-12);
  }
  else
  {
    assert(deployment.transport_type == "high_torque_sdk_serial");
    assert(!deployment.vendor_config.empty());
    assert(deployment.device == "/dev/ttyACM");
    assert(deployment.baud == 4000000);
    assert(deployment.control_rate_hz == 200.0);
    assert(profiles[0].motor_model == "5047_36_2");
    assert(profiles[1].motor_model == "6056_36");
    assert(profiles[6].motor_model == "3536_32");
    assert(profiles[0].feedback_id == 1);
    assert(profiles[6].feedback_id == 7);
  }
  assert(runtime::witMitTrajectoryProfile().pd_execution ==
         control::JointPdExecution::drive_side);
  const auto& production_posvel = runtime::witPosVelCompensationProfile();
  assert(production_posvel.continuous_tracking_enabled == !dm_profile);
  if (!dm_profile) {
    testStreamedTrackingStep(production_posvel);
    assert(production_posvel.continuous_tracking_motor_ids ==
           std::vector<std::uint8_t>({1, 2, 3, 4, 5, 6}));
    assert(production_posvel.continuous_tracking_rate_hz == 200.0);
    assert(production_posvel.continuous_tracking_gain == 0.01);
    assert(production_posvel.continuous_tracking_maximum_step_rad == 0.0001);
    assert(production_posvel.continuous_tracking_maximum_total_rad == 0.1);
    assert(production_posvel.continuous_tracking_deadbands_rad ==
           std::vector<double>({0.0007, 0.0005, 0.0007,
                                0.0007, 0.0005, 0.0007}));
    assert(production_posvel.continuous_tracking_velocity_gate_rad_s == 0.05);
    assert(production_posvel.adaptive_trajectory_timing_enabled);
    assert(production_posvel.adaptive_trajectory_full_speed_error_rad == 0.006);
    assert(production_posvel.adaptive_trajectory_minimum_speed_error_rad == 0.020);
    assert(production_posvel.adaptive_trajectory_minimum_scale == 0.30);
    assert(production_posvel.adaptive_trajectory_scale_slew_per_s == 1.5);
    assert(production_posvel.adaptive_trajectory_start_fraction == 0.65);
    assert(production_posvel.adaptive_trajectory_maximum_window_rad == 0.20);
  }

  runtime::RuntimeCore gated({false, std::chrono::milliseconds(150), 200.0});
  gated.start();
  assert(gated.loopRunning());
  bool rejected = false;
  try {
    gated.activate({4});
  } catch (const std::logic_error&) {
    rejected = true;
  }
  assert(rejected);
  gated.shutdown();

  auto fake = std::make_unique<FakeTransport>();
  auto* fake_view = fake.get();
  auto client = std::make_unique<core::DmMotorClient>(std::move(fake));
  runtime::RuntimeCore active(
      {true, std::chrono::milliseconds(200), 200.0}, std::move(client));
  active.start();
  const core::MotionLimits limits{12.5, 30.0, 10.0};
  const runtime::JointSafetyLimit generic_safety{
      -3.0, 3.0, 3.0, 70.0, 60.0, 0.02};
  active.configureJoint(3, 0x13, limits, generic_safety);
  active.configureJoint(4, 0x14, limits, generic_safety);

  bool missing_preload_rejected = false;
  try {
    active.activate({3, 4});
  } catch (const std::logic_error&) {
    missing_preload_rejected = true;
  }
  assert(missing_preload_rejected);

  active.sendMit(3, mitCommand(3, -0.3), limits);
  active.sendMit(4, mitCommand(4, 0.2), limits);
  active.activate({3, 4});
  assert(active.state() == runtime::RuntimeState::active);
  assert(fake_view->snapshot().size() == 4);  // two preloads + two enables
  std::this_thread::sleep_for(std::chrono::milliseconds(35));
  const auto live_frames = fake_view->snapshot();
  assert(live_frames.size() >= 12);  // 4 startup + at least four 200 Hz cycles
  const auto live_metrics = active.loopMetrics();
  assert(live_metrics.target_rate_hz == 200.0);
  assert(live_metrics.cycles >= 4);
  assert(live_metrics.callback_failures == 0);
  active.shutdown();
  const auto stopped_frames = fake_view->snapshot();
  assert(stopped_frames[stopped_frames.size() - 2].arbitration_id == 4);
  assert(stopped_frames[stopped_frames.size() - 1].arbitration_id == 3);

  auto pos_vel_fake = std::make_unique<FakeTransport>(true);
  auto* pos_vel_view = pos_vel_fake.get();
  pos_vel_view->motion_limits[4] = limits;
  pos_vel_view->positions[4] = 0.1;
  auto pos_vel_client =
      std::make_unique<core::DmMotorClient>(std::move(pos_vel_fake));
  runtime::RuntimeCore pos_vel_runtime(
      {true, std::chrono::milliseconds(100), 200.0,
       std::chrono::milliseconds(30), std::chrono::milliseconds(30), 64},
      std::move(pos_vel_client));
  pos_vel_runtime.configureJoint(
      4, 0x14, limits, {-1.571, 1.571, 3.0, 70.0, 60.0, 0.02});
  pos_vel_runtime.configurePositionVelocityCompensation(
      4, {-0.01, 0.02, 0.05});
  pos_vel_runtime.start();
  const auto pos_vel_probe = pos_vel_runtime.probeDisabledFeedback({4});
  assert(pos_vel_probe.at(4).motion.status_code == 0);
  bool rejected_unsupported_torque_limit = false;
  try {
    pos_vel_runtime.sendPositionVelocity(4, 0.1, 0.05, 0.25);
  } catch (const std::invalid_argument&) {
    rejected_unsupported_torque_limit = true;
  }
  if (!rejected_unsupported_torque_limit) {
    throw std::runtime_error("a backend without POS_VEL torque limits accepted one");
  }
  pos_vel_runtime.sendPositionVelocity(4, 0.1, 0.05);
  pos_vel_runtime.activate({4});
  const auto pos_vel_deadline = std::chrono::steady_clock::now() +
                                std::chrono::milliseconds(40);
  while (std::chrono::steady_clock::now() < pos_vel_deadline) {
    pos_vel_runtime.heartbeat();
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  assert(pos_vel_runtime.state() == runtime::RuntimeState::active);
  const auto pos_vel_frames = pos_vel_view->snapshot();
  assert(std::any_of(pos_vel_frames.begin(), pos_vel_frames.end(),
                     [](const core::CanFrame& frame) {
                       return frame.arbitration_id == 0x104;
                     }));
  const auto compensated_command = std::find_if(
      pos_vel_frames.rbegin(), pos_vel_frames.rend(),
      [](const core::CanFrame& frame) {
        return frame.arbitration_id == 0x104;
      });
  assert(compensated_command != pos_vel_frames.rend());
  assert(std::abs(
      float32LittleEndian(*compensated_command, 0) - 0.09) < 1e-6);
  runtime::ReturnHomeOptions return_options;
  return_options.motor_ids = {4};
  return_options.home_positions = {0.1};
  return_options.velocity_limits_rad_s = {1.0};
  return_options.minimum_duration_s = 0.02;
  return_options.settle_duration_s = 0.0;
  return_options.acceptance_rad = 0.01;
  const auto return_result =
      runtime::ControlledExitExecutor(pos_vel_runtime)
          .returnHome(return_options);
  assert(return_result.completed);
  assert(return_result.accepted);
  assert(pos_vel_runtime.state() == runtime::RuntimeState::ready);
  pos_vel_runtime.shutdown();

  // The runtime API remains entirely in model coordinates.  Calibration is
  // applied once at the hardware boundary in both directions.
  auto calibrated_fake = std::make_unique<FakeTransport>(true);
  auto* calibrated_view = calibrated_fake.get();
  calibrated_view->motion_limits[4] = limits;
  calibrated_view->positions[4] = 0.25;  // raw motor radians
  auto calibrated_client =
      std::make_unique<core::DmMotorClient>(std::move(calibrated_fake));
  runtime::RuntimeCore calibrated_runtime(
      {true, std::chrono::milliseconds(100), 200.0,
       std::chrono::milliseconds(30), std::chrono::milliseconds(30), 64},
      std::move(calibrated_client));
  calibrated_runtime.configureJoint(
      4, 0x14, limits, {-1.0, 1.0, 3.0, 70.0, 60.0, 0.02},
      {-1, 0.20});
  calibrated_runtime.start();
  const auto calibrated_probe =
      calibrated_runtime.probeDisabledFeedback({4});
  assert(std::abs(
      calibrated_probe.at(4).motion.position - (-0.05)) < 0.001);
  calibrated_runtime.sendPositionVelocity(4, -0.10, 0.20);
  calibrated_runtime.activate({4});
  const auto calibrated_deadline = std::chrono::steady_clock::now() +
                                   std::chrono::milliseconds(20);
  while (std::chrono::steady_clock::now() < calibrated_deadline) {
    calibrated_runtime.heartbeat();
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  const auto calibrated_frames = calibrated_view->snapshot();
  const auto calibrated_command = std::find_if(
      calibrated_frames.rbegin(), calibrated_frames.rend(),
      [](const core::CanFrame& frame) {
        return frame.arbitration_id == 0x104;
      });
  assert(calibrated_command != calibrated_frames.rend());
  assert(std::abs(float32LittleEndian(*calibrated_command, 0) - 0.30) < 1e-6);
  assert(std::abs(float32LittleEndian(*calibrated_command, 4) - 0.20) < 1e-6);
  calibrated_runtime.deactivateAll();
  calibrated_runtime.shutdown();

  auto service_fake = std::make_unique<FakeTransport>(true);
  auto* service_view = service_fake.get();
  service_view->motion_limits[4] = limits;
  service_view->positions[4] = 0.15;
  auto service_client =
      std::make_unique<core::DmMotorClient>(std::move(service_fake));
  runtime::RuntimeCore service_runtime(
      {true, std::chrono::milliseconds(100), 200.0,
       std::chrono::milliseconds(30), std::chrono::milliseconds(30), 64},
      std::move(service_client));
  service_runtime.configureJoint(
      4, 0x14, limits, {-1.571, 1.571, 3.0, 70.0, 60.0, 0.02});
  service_runtime.start();
  std::vector<std::string> gravity_modes;
  std::vector<std::vector<std::uint8_t>> gravity_motor_sets;
  std::size_t gravity_stop_count = 0;
  runtime::WitdService::DemoHooks demo_hooks;
  demo_hooks.start_gravity = [&](const std::string& mode,
                                 const std::vector<std::uint8_t>& ids) {
    gravity_modes.push_back(mode);
    gravity_motor_sets.push_back(ids);
  };
  demo_hooks.stop_gravity = [&] { ++gravity_stop_count; };
  runtime::WitdService service(
      service_runtime, "mock", {}, std::move(demo_hooks));
  assert(service.handle(1, "SCAN 4 4 100").find("\"ok\":true") !=
         std::string::npos);
  assert(service.handle(1, "PREPARE 4 pos_vel").find("\"ok\":true") !=
         std::string::npos);
  assert(service.handle(1, "COMMAND 4 enable 0.2").find("\"ok\":true") !=
         std::string::npos);
  assert(service_runtime.state() == runtime::RuntimeState::active);
  assert(service.handle(2, "MOVE 4 pos_vel 0.2 0 0.2 0 0 0")
             .find("another local client") != std::string::npos);
  const auto reported = service.handle(2, "TELEMETRY");
  assert(reported.find("\"motor_id\":4") != std::string::npos);
  assert(reported.find("\"feedback_age_ms\":") != std::string::npos);
  service.clientDisconnected(2);
  assert(service_runtime.state() == runtime::RuntimeState::active);
  assert(service.handle(1, "EXIT disable").find("\"ok\":true") !=
         std::string::npos);
  assert(service_runtime.state() == runtime::RuntimeState::ready);
  assert(service.handle(2, "DEMO STATUS").find("\"kind\":\"idle\"") !=
         std::string::npos);
  const auto gripper_status = service.handle(2, "GRIPPER GRASP STATUS");
  assert(gripper_status.find("\"ok\":true") != std::string::npos);
  assert(gripper_status.find("\"grasp_result\":\"idle\"") !=
         std::string::npos);
  assert(service.handle(2, "DEMO STOP disable").find("\"ok\":true") !=
         std::string::npos);

  for (const auto* mode : {"free", "damped", "velocity_lock"}) {
    const auto started = service.handle(
        1, std::string("DEMO START GRAVITY ") + mode + " 2,4 0");
    assert(started.find("\"kind\":\"gravity\"") != std::string::npos);
    assert(started.find(std::string("\"mode\":\"") + mode + "\"") !=
           std::string::npos);
    assert(service.handle(1,
        "MOVE_ARM_POSVEL 0 0 0 0 0 0 0.5 0.5 0.5 0.5 0.5 0.5")
        .find("conflicts with active demo") != std::string::npos);
    assert(service.handle(1, "DEMO STOP disable").find("\"ok\":true") !=
           std::string::npos);
  }
  assert((gravity_modes ==
          std::vector<std::string>{"free", "damped", "velocity_lock"}));
  for (const auto& ids : gravity_motor_sets) {
    assert((ids == std::vector<std::uint8_t>{2, 4}));
  }
  assert(gravity_stop_count == 3);

  assert(service.handle(1, "DEMO START GRAVITY damped 4 0")
             .find("\"active\":true") != std::string::npos);
  service.clientDisconnected(1);
  assert(gravity_stop_count == 4);
  assert(service.handle(2, "DEMO STATUS").find("\"kind\":\"idle\"") !=
         std::string::npos);

  runtime::WitdService::DemoHooks failing_demo_hooks;
  failing_demo_hooks.start_gravity = [](const std::string&, const auto&) {
    throw std::runtime_error("mock gravity startup failure");
  };
  runtime::WitdService failing_service(
      service_runtime, "mock-failure", {}, std::move(failing_demo_hooks));
  assert(failing_service.handle(3, "DEMO START GRAVITY damped 1,2,3,4,5,6 0")
             .find("mock gravity startup failure") != std::string::npos);
  assert(service_runtime.state() == runtime::RuntimeState::ready);
  assert(service_runtime.activeMotorIds().empty());
  assert(failing_service.handle(3, "DEMO STATUS").find("\"kind\":\"idle\"") !=
         std::string::npos);
  service.clientDisconnected(1);
  service_runtime.shutdown();

  // A disabled session accepts passive feedback and never sends motion.
  auto idle_fake = std::make_unique<FakeTransport>();
  auto* idle_view = idle_fake.get();
  idle_view->replies.push_back(feedbackFrame(4, 0, 0.2, limits));
  runtime::RuntimeConfig idle_config;
  idle_config.hardware_enabled = true;
  idle_config.idle_feedback_interval = std::chrono::milliseconds(100);
  runtime::RuntimeCore idle_runtime(
      idle_config, std::make_unique<core::DmMotorClient>(std::move(idle_fake)));
  idle_runtime.configureJoint(4, 0x14, limits, generic_safety);
  idle_runtime.start();
  const auto idle_deadline = std::chrono::steady_clock::now() +
                             std::chrono::milliseconds(250);
  while (idle_runtime.feedbackSnapshot().empty() &&
         std::chrono::steady_clock::now() < idle_deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  runtime::WitdService idle_service(idle_runtime);
  const auto idle_snapshot = idle_service.handle(2, "TELEMETRY");
  if (idle_snapshot.find("\"state\":\"ready\"") == std::string::npos ||
      idle_snapshot.find("\"status_code\":0") == std::string::npos ||
      idle_snapshot.find("\"enabled_hint\":true") != std::string::npos ||
      !idle_view->snapshot().empty()) {
    throw std::runtime_error("idle monitoring must read without enabling or sending motion");
  }
  idle_runtime.shutdown();

  auto watchdog_fake = std::make_unique<FakeTransport>();
  auto* watchdog_view = watchdog_fake.get();
  auto watchdog_client =
      std::make_unique<core::DmMotorClient>(std::move(watchdog_fake));
  runtime::RuntimeCore watched(
      {true, std::chrono::milliseconds(20), 200.0},
      std::move(watchdog_client));
  watched.start();
  watched.configureJoint(4, 0x14, limits, generic_safety);
  watched.sendMit(4, mitCommand(4, 0.1), limits);
  watched.activate({4});
  watched.beginControlledTransition();
  assert(watched.state() == runtime::RuntimeState::transitioning);
  const auto deadline = std::chrono::steady_clock::now() +
                        std::chrono::milliseconds(250);
  runtime::WitdService watch_view(watched);
  while (watched.state() != runtime::RuntimeState::fault &&
         std::chrono::steady_clock::now() < deadline) {
    if (watch_view.handle(2, "TELEMETRY").find("\"ok\":true") ==
        std::string::npos) {
      throw std::runtime_error("passive telemetry request failed");
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  if (watched.state() != runtime::RuntimeState::fault ||
      watched.fault() != "command watchdog expired") {
    throw std::runtime_error("telemetry must not prevent watchdog expiry");
  }
  const auto watchdog_frames = watchdog_view->snapshot();
  assert(watchdog_frames[watchdog_frames.size() - 1].arbitration_id == 4);
  watched.shutdown();

  auto closed_fake = std::make_unique<FakeTransport>(true);
  auto* closed_view = closed_fake.get();
  const std::vector<core::MotionLimits> wire_limits{
      {12.566370964, 10.0, 28.0}, {12.5, 10.0, 28.0},
      {12.5, 10.0, 28.0}, {12.5, 30.0, 10.0},
      {12.566370964, 30.0, 10.0}, {12.566370964, 30.0, 10.0}};
  const std::vector<runtime::JointSafetyLimit> joint_safety{
      {-2.618, 2.618, 3.0, 70.0, 60.0, 0.02},
      {-3.840, 0.0, 3.0, 70.0, 60.0, 0.02},
      {-3.840, 0.0, 3.0, 70.0, 60.0, 0.02},
      {-1.571, 1.571, 3.0, 70.0, 60.0, 0.02},
      {-1.571, 1.571, 3.0, 70.0, 60.0, 0.02},
      {-3.142, 3.142, 3.0, 70.0, 60.0, 0.02}};
  for (std::uint8_t motor_id = 1; motor_id <= 6; ++motor_id) {
    closed_view->motion_limits[motor_id] = wire_limits[motor_id - 1];
    closed_view->positions[motor_id] =
        motor_id == 2 || motor_id == 3 ? -0.5 : 0.0;
  }
  const core::MotionLimits gripper_limits{12.5, 10.0, 5.0};
  const runtime::JointSafetyLimit gripper_safety{
      0.0, 2.0, 3.0, 70.0, 60.0, 0.02};
  closed_view->motion_limits[7] = gripper_limits;
  closed_view->positions[7] = 0.4;
  auto closed_client =
      std::make_unique<core::DmMotorClient>(std::move(closed_fake));
  runtime::RuntimeCore closed_runtime(
      {true, std::chrono::milliseconds(100), 200.0,
       std::chrono::milliseconds(30), std::chrono::milliseconds(30), 64},
      std::move(closed_client));
  for (std::uint8_t motor_id = 1; motor_id <= 6; ++motor_id) {
    closed_runtime.configureJoint(
        motor_id, static_cast<std::uint16_t>(0x10U + motor_id),
        wire_limits[motor_id - 1], joint_safety[motor_id - 1]);
  }
  closed_runtime.configureJoint(7, 0x17, gripper_limits, gripper_safety);
  control::GravityClosedLoopConfig gravity_config;
  gravity_config.kp = std::vector<double>(6, 2.0);
  gravity_config.kd = std::vector<double>(6, 1.0);
  gravity_config.target_scales = {0.02, 0.90, 0.90, 0.80, 0.50, 0.80};
  gravity_config.torque_limits = {6.0, 9.0, 9.0, 3.0, 3.0, 3.0};
  closed_runtime.attachGravityController(
      std::make_unique<control::GravityClosedLoopController>(
          gravity_config, std::make_unique<ConstantGravity>()),
      {1, 2, 3, 4, 5, 6});
  closed_runtime.start();
  const auto prepared = closed_runtime.prepareGravityControl(
      std::chrono::milliseconds(250), {7});
  assert(prepared.size() == 7);
  assert(std::abs(prepared.at(7).motion.position - 0.4) < 0.002);
  for (const auto& [motor_id, sample] : prepared) {
    (void)motor_id;
    assert(sample.motion.status_code == 0);
  }
  closed_runtime.activate({3, 4, 5, 6, 2, 1, 7});
  const auto closed_deadline = std::chrono::steady_clock::now() +
                               std::chrono::milliseconds(60);
  while (std::chrono::steady_clock::now() < closed_deadline) {
    closed_runtime.heartbeat();
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  assert(closed_runtime.state() == runtime::RuntimeState::active);
  assert(closed_runtime.feedbackSnapshot().size() == 7);
  closed_runtime.beginControlledTransition();
  assert(closed_runtime.state() == runtime::RuntimeState::transitioning);
  for (std::uint8_t motor_id = 1; motor_id <= 7; ++motor_id) {
    closed_runtime.sendPositionVelocity(
        motor_id, motor_id == 7 ? 0.4 : 0.0, 0.2);
  }
  const auto transition_deadline = std::chrono::steady_clock::now() +
                                   std::chrono::milliseconds(30);
  while (std::chrono::steady_clock::now() < transition_deadline) {
    closed_runtime.heartbeat();
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  assert(closed_runtime.state() == runtime::RuntimeState::transitioning);
  const auto transition_frames = closed_view->snapshot();
  assert(std::any_of(
      transition_frames.begin(), transition_frames.end(),
      [](const core::CanFrame& frame) {
        return frame.arbitration_id >= 0x101 &&
               frame.arbitration_id <= 0x106;
      }));
  closed_runtime.deactivateAll();
  assert(closed_runtime.state() == runtime::RuntimeState::ready);
  closed_runtime.shutdown();

  auto stale_fake = std::make_unique<FakeTransport>(true);
  auto* stale_view = stale_fake.get();
  stale_view->motion_limits[4] = wire_limits[3];
  stale_view->positions[4] = 0.0;
  auto stale_client =
      std::make_unique<core::DmMotorClient>(std::move(stale_fake));
  runtime::RuntimeCore stale_runtime(
      {true, std::chrono::milliseconds(100), 200.0,
       std::chrono::milliseconds(20), std::chrono::milliseconds(20), 64},
      std::move(stale_client));
  stale_runtime.configureJoint(4, 0x14, wire_limits[3], joint_safety[3]);
  stale_runtime.start();
  const auto stale_prepared = stale_runtime.probeDisabledFeedback({4});
  assert(stale_prepared.at(4).motion.status_code == 0);
  stale_runtime.sendMit(4, mitCommand(4, 0.0), wire_limits[3]);
  stale_runtime.activate({4});
  const auto enabled_deadline = std::chrono::steady_clock::now() +
                                std::chrono::milliseconds(100);
  while ((stale_runtime.feedbackSnapshot().count(4) == 0 ||
          stale_runtime.feedbackSnapshot().at(4).motion.status_code != 1) &&
         std::chrono::steady_clock::now() < enabled_deadline) {
    stale_runtime.heartbeat();
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  assert(stale_runtime.feedbackSnapshot().at(4).motion.status_code == 1);
  stale_view->dropFutureReplies();
  const auto stale_deadline = std::chrono::steady_clock::now() +
                              std::chrono::milliseconds(250);
  while (stale_runtime.state() != runtime::RuntimeState::fault &&
         std::chrono::steady_clock::now() < stale_deadline) {
    stale_runtime.heartbeat();
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  assert(stale_runtime.state() == runtime::RuntimeState::fault);
  assert(stale_runtime.fault().find("J4") != std::string::npos);
  assert(stale_runtime.fault().find("feedback") != std::string::npos);
  const auto stale_frames = stale_view->snapshot();
  assert(stale_frames.back().data.back() == 0xFD);
  stale_runtime.shutdown();

  // The vendor velocity estimator may emit one isolated quantized spike.
  // It must not stop an otherwise stationary arm, while three consecutive
  // reported overspeed samples still fail closed. A large position-derived
  // overspeed remains immediate in RuntimeCore.
  auto speed_fake = std::make_unique<FakeTransport>(true);
  auto* speed_view = speed_fake.get();
  speed_view->motion_limits[4] = wire_limits[3];
  speed_view->positions[4] = 0.0;
  auto speed_client =
      std::make_unique<core::DmMotorClient>(std::move(speed_fake));
  runtime::RuntimeCore speed_runtime(
      {true, std::chrono::milliseconds(100), 100.0,
       std::chrono::milliseconds(40), std::chrono::milliseconds(20), 64, 3},
      std::move(speed_client));
  speed_runtime.configureJoint(
      4, 0x14, wire_limits[3], {-1.0, 1.0, 0.15, 70.0, 60.0, 0.02});
  speed_runtime.start();
  const auto speed_prepared = speed_runtime.probeDisabledFeedback({4});
  assert(speed_prepared.at(4).motion.status_code == 0);
  speed_view->velocity_sequences[4] = {0.30, 0.0};
  speed_runtime.sendMit(4, mitCommand(4, 0.0), wire_limits[3]);
  speed_runtime.activate({4});
  const auto isolated_spike_deadline = std::chrono::steady_clock::now() +
      std::chrono::milliseconds(80);
  while (std::chrono::steady_clock::now() < isolated_spike_deadline) {
    speed_runtime.heartbeat();
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  assert(speed_runtime.state() == runtime::RuntimeState::active);
  speed_view->velocities[4] = 0.30;
  const auto confirmed_speed_deadline = std::chrono::steady_clock::now() +
      std::chrono::milliseconds(250);
  while (speed_runtime.state() != runtime::RuntimeState::fault &&
         std::chrono::steady_clock::now() < confirmed_speed_deadline) {
    speed_runtime.heartbeat();
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  assert(speed_runtime.state() == runtime::RuntimeState::fault);
  assert(speed_runtime.fault().find("hard-speed") != std::string::npos);
  assert(speed_runtime.fault().find("reported_count=3/3") !=
         std::string::npos);
  speed_runtime.shutdown();

  // A large encoder displacement above twice the limit is not debounced.
  auto derived_speed_fake = std::make_unique<FakeTransport>(true);
  auto* derived_speed_view = derived_speed_fake.get();
  derived_speed_view->motion_limits[4] = wire_limits[3];
  derived_speed_view->positions[4] = 0.0;
  auto derived_speed_client =
      std::make_unique<core::DmMotorClient>(std::move(derived_speed_fake));
  runtime::RuntimeCore derived_speed_runtime(
      {true, std::chrono::milliseconds(100), 200.0,
       std::chrono::milliseconds(40), std::chrono::milliseconds(20), 64, 3},
      std::move(derived_speed_client));
  derived_speed_runtime.configureJoint(
      4, 0x14, wire_limits[3], {-1.0, 1.0, 0.15, 70.0, 60.0, 0.02});
  derived_speed_runtime.start();
  const auto derived_prepared =
      derived_speed_runtime.probeDisabledFeedback({4});
  assert(derived_prepared.at(4).motion.status_code == 0);
  derived_speed_runtime.sendMit(4, mitCommand(4, 0.0), wire_limits[3]);
  derived_speed_runtime.activate({4});
  const auto first_active_feedback_deadline =
      std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
  while ((derived_speed_runtime.feedbackSnapshot().count(4) == 0 ||
          derived_speed_runtime.feedbackSnapshot().at(4).motion.status_code != 1) &&
         std::chrono::steady_clock::now() < first_active_feedback_deadline) {
    derived_speed_runtime.heartbeat();
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  assert(derived_speed_runtime.state() == runtime::RuntimeState::active);

  // At 200 Hz a single encoder quantum can produce a near-threshold position
  // derivative. It must be rejected as quantisation noise when it is not
  // persistent and is less than twice the configured hard-speed limit.
  derived_speed_view->positions[4] = 0.0008;
  const auto quantised_step_deadline =
      std::chrono::steady_clock::now() + std::chrono::milliseconds(30);
  while (std::chrono::steady_clock::now() < quantised_step_deadline) {
    derived_speed_runtime.heartbeat();
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  assert(derived_speed_runtime.state() == runtime::RuntimeState::active);

  derived_speed_view->positions[4] = 0.01;
  const auto derived_speed_deadline = std::chrono::steady_clock::now() +
      std::chrono::milliseconds(100);
  while (derived_speed_runtime.state() != runtime::RuntimeState::fault &&
         std::chrono::steady_clock::now() < derived_speed_deadline) {
    derived_speed_runtime.heartbeat();
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  assert(derived_speed_runtime.state() == runtime::RuntimeState::fault);
  assert(derived_speed_runtime.fault().find("hard-speed") !=
         std::string::npos);
  assert(derived_speed_runtime.fault().find("reported_count=0/3") !=
         std::string::npos);
  derived_speed_runtime.shutdown();

  auto hot_fake = std::make_unique<FakeTransport>(true);
  auto* hot_view = hot_fake.get();
  hot_view->motion_limits[4] = wire_limits[3];
  hot_view->positions[4] = 0.0;
  auto hot_client =
      std::make_unique<core::DmMotorClient>(std::move(hot_fake));
  runtime::RuntimeCore hot_runtime(
      {true, std::chrono::milliseconds(100), 200.0,
       std::chrono::milliseconds(30), std::chrono::milliseconds(30), 64},
      std::move(hot_client));
  hot_runtime.configureJoint(4, 0x14, wire_limits[3], joint_safety[3]);
  hot_runtime.start();
  const auto hot_prepared = hot_runtime.probeDisabledFeedback({4});
  assert(hot_prepared.at(4).motion.status_code == 0);
  hot_runtime.sendMit(4, mitCommand(4, 0.0), wire_limits[3]);
  hot_runtime.activate({4});
  hot_view->mos_temperature = 80;
  const auto hot_deadline = std::chrono::steady_clock::now() +
                            std::chrono::milliseconds(250);
  while (hot_runtime.state() != runtime::RuntimeState::fault &&
         std::chrono::steady_clock::now() < hot_deadline) {
    hot_runtime.heartbeat();
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  assert(hot_runtime.state() == runtime::RuntimeState::fault);
  assert(hot_runtime.fault().find("temperature") != std::string::npos);
  const auto hot_frames = hot_view->snapshot();
  assert(hot_frames.back().data.back() == 0xFD);
  hot_runtime.shutdown();
  return 0;
}

#include "wit/core/vendors/high_torque/motor_client.hpp"

#include <hardware/canport.hpp>
#include <hardware/motor.hpp>
#include <hardware/robot.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <limits>
#include <map>
#include <set>
#include <stdexcept>
#include <thread>
#include <utility>

namespace wit::core {
namespace {

constexpr auto kFeedbackPollInterval = std::chrono::microseconds(200);

void validateLimits(const MotionLimits& limits)
{
  if (!std::isfinite(limits.position_max) || limits.position_max <= 0.0 ||
      !std::isfinite(limits.velocity_max) || limits.velocity_max <= 0.0 ||
      !std::isfinite(limits.torque_max) || limits.torque_max <= 0.0)
  {
    throw std::invalid_argument("HighTorque motor limits must be positive");
  }
}

std::unique_ptr<hightorque_robot::robot> openRobot(
    const std::string& config_path)
{
  if (config_path.empty())
  {
    throw std::invalid_argument(
        "HighTorque backend requires an official SDK config path");
  }
  // The upstream SDK treats a relative config path as a path relative to its
  // own parent directory. Passing "configs/vendors/.../file.yaml" therefore
  // makes it prepend that parent twice. Normalize at our adapter boundary so
  // every WIT entry point behaves the same regardless of the working folder.
  const auto absolute_path =
      std::filesystem::absolute(config_path).lexically_normal();
  if (!std::filesystem::is_regular_file(absolute_path))
  {
    throw std::invalid_argument(
        "HighTorque SDK config does not exist: " + absolute_path.string());
  }
  return std::make_unique<hightorque_robot::robot>(absolute_path.string());
}

}  // namespace

struct HighTorqueMotorClient::Impl
{
  struct PendingCommand
  {
    JointCommand command;
    MotionLimits limits;
  };

  explicit Impl(std::string config_path)
      : robot(openRobot(config_path))
  {
    for (auto* item : robot->Motors)
    {
      if (item == nullptr)
      {
        continue;
      }
      const auto id = item->get_motor_id();
      if (id < 1 || id > std::numeric_limits<std::uint8_t>::max())
      {
        throw std::runtime_error("HighTorque SDK returned an invalid motor id");
      }
      const auto motor_id = static_cast<std::uint8_t>(id);
      if (!motors.emplace(motor_id, item).second)
      {
        throw std::runtime_error(
            "HighTorque SDK config contains a duplicate motor id");
      }
    }
    if (motors.empty())
    {
      throw std::runtime_error(
          "HighTorque SDK config did not create any motors");
    }

    // The official SDK stores an all-zero version until the asynchronous
    // reply has arrived.  A busy USB serial link can miss the constructor's
    // first query, which previously leaked the placeholder as "v0.0.0" to
    // WITD and the Web UI.  Retry once while the adapter is still disabled.
    const auto version_missing = std::any_of(
        motors.begin(), motors.end(), [](const auto& entry) {
          const auto* version = entry.second == nullptr
              ? nullptr : entry.second->get_version();
          return version == nullptr || version->major == 0;
        });
    if (version_missing)
    {
      robot->check_motor_connection_version();
    }
  }

  motor& requireMotor(std::uint8_t motor_id) const
  {
    const auto found = motors.find(motor_id);
    if (found == motors.end() || found->second == nullptr)
    {
      throw std::out_of_range(
          "HighTorque SDK config has no motor J" +
          std::to_string(static_cast<int>(motor_id)));
    }
    return *found->second;
  }

  canport& requireCanPort(motor& item) const
  {
    const auto board_id = item.get_motor_belong_canboard();
    const auto port_id = item.get_motor_belong_canport();
    const auto found = std::find_if(
        robot->CANPorts.begin(), robot->CANPorts.end(),
        [board_id, port_id](canport* port) {
          return port != nullptr && port->get_canboard_id() == board_id &&
              port->get_canport_id() == port_id;
        });
    if (found == robot->CANPorts.end())
    {
      throw std::runtime_error(
          "HighTorque SDK could not resolve the motor CAN port");
    }
    return **found;
  }

  void markStaged(int repeats = 1)
  {
    command_staged = true;
    flush_repeats = std::max(flush_repeats, repeats);
  }

  void collectFreshFeedback()
  {
    for (const auto& [motor_id, item] : motors)
    {
      if (limits.find(motor_id) == limits.end())
      {
        continue;
      }
      auto* state = item->get_current_motor_state();
      if (state == nullptr)
      {
        continue;
      }

      // The official SDK updates this cache from its serial receive thread
      // and exposes it by pointer. Read it twice and accept only a stable
      // sequence number/timestamp so WIT does not combine fields from two
      // different state2 packets.
      const auto first = *state;
      std::atomic_signal_fence(std::memory_order_seq_cst);
      const auto snapshot = *state;
      if (first.num != snapshot.num || first.time != snapshot.time ||
          !std::isfinite(snapshot.time) || snapshot.time <= 0.0 ||
          !std::isfinite(snapshot.position) ||
          !std::isfinite(snapshot.velocity) ||
          !std::isfinite(snapshot.torque))
      {
        continue;
      }
      // SDK time has only millisecond resolution, so it cannot be the sole
      // discriminator at 200 Hz. Conversely, accepting only the unsynchronised
      // SDK counter can discard a real packet if that field is observed late.
      // A packet is old only when both SDK fields are unchanged.
      const auto last = last_feedback_token.find(motor_id);
      if (last != last_feedback_token.end() &&
          snapshot.num == last->second.first &&
          snapshot.time == last->second.second)
      {
        continue;
      }
      last_feedback_token[motor_id] = {snapshot.num, snapshot.time};

      // Runtime timeout checks require a monotonic timestamp. Do not forward
      // the SDK wall-clock value because an NTP adjustment could otherwise
      // create a false stale-feedback fault.
      const auto arrival_time_s = std::chrono::duration<double>(
          std::chrono::steady_clock::now().time_since_epoch()).count();

      // Runtime uses 0/1 as disabled/enabled and >=8 as a fault. A vendor
      // motion mode is >=0x80; consulting it as well as WIT's requested state
      // makes a disabled-state probe fail closed if a motor was left running
      // by a previous process.
      const bool vendor_motion_mode = snapshot.mode >= MODE_POSITION;
      const auto status = snapshot.fault == 0
          ? static_cast<std::uint8_t>(
                enabled.count(motor_id) != 0 || vendor_motion_mode ? 1 : 0)
          : static_cast<std::uint8_t>(0x08 | (snapshot.fault & 0x07));
      const auto unavailable = std::numeric_limits<double>::quiet_NaN();
      pending_feedback.push_back(MotionFeedback{
          motor_id,
          status,
          static_cast<double>(snapshot.position),
          static_cast<double>(snapshot.velocity),
          static_cast<double>(snapshot.torque),
          unavailable,
          unavailable,
          arrival_time_s});
    }
  }

  std::unique_ptr<hightorque_robot::robot> robot;
  std::map<std::uint8_t, motor*> motors;
  std::map<std::uint8_t, MotionLimits> limits;
  std::map<std::uint8_t, PendingCommand> latest_commands;
  std::map<std::uint8_t, std::pair<int, double>> last_feedback_token;
  std::deque<MotionFeedback> pending_feedback;
  std::set<std::uint8_t> enabled;
  bool open{true};
  bool control_dirty{false};
  bool command_staged{false};
  int flush_repeats{1};
};

HighTorqueMotorClient::HighTorqueMotorClient(std::string vendor_config_path)
    : impl_(std::make_unique<Impl>(std::move(vendor_config_path)))
{
}

HighTorqueMotorClient::~HighTorqueMotorClient()
{
  close();
}

bool HighTorqueMotorClient::isOpen() const noexcept
{
  return impl_ != nullptr && impl_->open;
}

MotorBackendCapabilities HighTorqueMotorClient::capabilities() const
{
  return MotorBackendCapabilities{
      "high_torque",
      "panthera_ht_sdk_serial",
      "official_high_torque_sdk",
      true,
      true,
      true,
      true,
      false,
      true};
}

std::optional<HardwareVersionInfo>
HighTorqueMotorClient::hardwareVersionInfo() const
{
  if (!impl_ || !impl_->robot)
  {
    return std::nullopt;
  }
  HardwareVersionInfo info;
  // This adapter is built against the pinned Panthera-HT SDK 4.6.0. Motor
  // firmware values are the live versions cached by that SDK at startup.
  info.sdk_version = "4.6.0";
  for (const auto& [motor_id, item] : impl_->motors)
  {
    if (item == nullptr)
    {
      continue;
    }
    const auto* version = item->get_version();
    if (version == nullptr || version->major == 0)
    {
      continue;
    }
    info.motors.push_back(MotorFirmwareVersion{
        motor_id, version->major, version->minor, version->patch});
  }
  return info;
}

void HighTorqueMotorClient::configureMotor(
    std::uint8_t motor_id,
    std::uint16_t feedback_id,
    const MotionLimits& limits)
{
  validateLimits(limits);
  (void)impl_->requireMotor(motor_id);
  // The official state2 packet reports the motor CAN ID directly and does
  // not expose an independent feedback arbitration ID.
  if (feedback_id != motor_id)
  {
    throw std::invalid_argument(
        "HighTorque feedback ID must equal its configured motor ID");
  }
  impl_->limits[motor_id] = limits;
}

void HighTorqueMotorClient::enable(std::uint8_t motor_id)
{
  (void)impl_->requireMotor(motor_id);
  // Panthera motors do not expose the DM-style enable magic frame.  The
  // first flushed control packet starts control, so this method only updates
  // the vendor-neutral state used to interpret feedback.
  impl_->enabled.insert(motor_id);
}

void HighTorqueMotorClient::disable(std::uint8_t motor_id)
{
  auto& item = impl_->requireMotor(motor_id);
  item.stop();
  impl_->enabled.erase(motor_id);
  impl_->markStaged(3);
}

void HighTorqueMotorClient::clearError(std::uint8_t motor_id)
{
  auto& item = impl_->requireMotor(motor_id);
  item.reset();
  impl_->markStaged(3);
}

void HighTorqueMotorClient::setZero(std::uint8_t motor_id)
{
  auto& item = impl_->requireMotor(motor_id);
  auto& port = impl_->requireCanPort(item);
  // Follow the vendor's documented single-motor zeroing sequence: reset the
  // shared CAN port first, while every drive is disabled, then address the
  // selected motor with MODE_RESET_ZERO.
  impl_->robot->set_reset();
  if (port.set_reset_zero(item.get_motor_id()) != 0)
  {
    throw std::runtime_error("HighTorque motor zero command was not acknowledged");
  }
  impl_->last_feedback_token.erase(motor_id);
}

void HighTorqueMotorClient::setAllZeros(
    const std::vector<std::uint8_t>& motor_ids)
{
  std::set<std::uint8_t> requested(motor_ids.begin(), motor_ids.end());
  std::set<std::uint8_t> configured;
  for (const auto& [motor_id, item] : impl_->motors)
  {
    (void)item;
    configured.insert(motor_id);
  }
  if (requested != configured)
  {
    throw std::invalid_argument(
        "HighTorque all-motor zero requires every configured motor exactly once");
  }

  // The official SDK performs the broadcast reset, zero, persist and recovery
  // sequence.  Restrict this operation to the complete configured motor set.
  impl_->robot->set_reset_zero();
  for (const auto motor_id : motor_ids)
  {
    impl_->last_feedback_token.erase(motor_id);
  }
}

void HighTorqueMotorClient::storeParameters(std::uint8_t motor_id)
{
  auto& item = impl_->requireMotor(motor_id);
  auto& port = impl_->requireCanPort(item);
  if (port.set_conf_write(item.get_motor_id()) != 0)
  {
    throw std::runtime_error(
        "HighTorque motor parameter save was not acknowledged");
  }
}

void HighTorqueMotorClient::sendMit(
    std::uint8_t motor_id,
    const JointCommand& command,
    const MotionLimits& limits)
{
  validateLimits(limits);
  (void)impl_->requireMotor(motor_id);
  impl_->latest_commands[motor_id] = Impl::PendingCommand{command, limits};
  impl_->control_dirty = true;
}

void HighTorqueMotorClient::sendPositionVelocity(
    std::uint8_t motor_id, const JointCommand& command)
{
  (void)impl_->requireMotor(motor_id);
  const auto configured = impl_->limits.find(motor_id);
  if (configured == impl_->limits.end())
  {
    throw std::logic_error(
        "HighTorque POS_VEL command requires configured motor limits");
  }
  auto limits = configured->second;
  if (command.posvel_torque_limit_nm)
  {
    const double requested = *command.posvel_torque_limit_nm;
    if (!std::isfinite(requested) || requested <= 0.0 || requested > limits.torque_max)
    {
      throw std::invalid_argument("HighTorque POS_VEL torque limit is outside the configured range");
    }
    // The SDK sends this maximum torque with the position and velocity.
    limits.torque_max = requested;
  }
  impl_->latest_commands[motor_id] = Impl::PendingCommand{command, limits};
  impl_->control_dirty = true;
}

void HighTorqueMotorClient::sendVelocity(
    std::uint8_t motor_id, const JointCommand& command)
{
  (void)impl_->requireMotor(motor_id);
  const auto configured = impl_->limits.find(motor_id);
  if (configured == impl_->limits.end())
  {
    throw std::logic_error(
        "HighTorque velocity command requires configured motor limits");
  }
  impl_->latest_commands[motor_id] =
      Impl::PendingCommand{command, configured->second};
  impl_->control_dirty = true;
}

void HighTorqueMotorClient::flushCommands()
{
  if (impl_->command_staged)
  {
    for (int count = 0; count < impl_->flush_repeats; ++count)
    {
      impl_->robot->motor_send_cmd();
    }
    impl_->command_staged = false;
    impl_->flush_repeats = 1;
    return;
  }

  if (!impl_->control_dirty)
  {
    return;
  }
  if (impl_->enabled.empty())
  {
    // Runtime stages a neutral MIT command when probing disabled drives.
    // Request fresh status on the relevant CAN ports without sending motion.
    std::set<canport*> ports;
    for (const auto& [motor_id, pending] : impl_->latest_commands)
    {
      (void)pending;
      ports.insert(&impl_->requireCanPort(impl_->requireMotor(motor_id)));
    }
    impl_->latest_commands.clear();
    impl_->control_dirty = false;
    for (auto* port : ports)
    {
      port->send_get_motor_state_cmd2();
    }
    return;
  }

  std::optional<ControlMode> group_mode;
  for (const auto motor_id : impl_->enabled)
  {
    const auto pending = impl_->latest_commands.find(motor_id);
    if (pending == impl_->latest_commands.end())
    {
      throw std::logic_error(
          "HighTorque flush is missing a command for an enabled motor");
    }
    if (!group_mode.has_value())
    {
      group_mode = pending->second.command.mode;
    }
    else if (*group_mode != pending->second.command.mode)
    {
      throw std::logic_error(
          "HighTorque SDK cannot mix control modes in one CAN-port packet");
    }
  }

  for (const auto motor_id : impl_->enabled)
  {
    auto& item = impl_->requireMotor(motor_id);
    const auto& pending = impl_->latest_commands.at(motor_id);
    const auto& command = pending.command;
    switch (command.mode)
    {
      case ControlMode::mit:
        item.pos_vel_tqe_kp_kd(
            static_cast<float>(command.position),
            static_cast<float>(command.velocity),
            static_cast<float>(command.torque_ff),
            static_cast<float>(command.kp),
            static_cast<float>(command.kd));
        break;
      case ControlMode::position_velocity:
        item.pos_vel_MAXtqe(
            static_cast<float>(command.position),
            static_cast<float>(command.velocity),
            static_cast<float>(pending.limits.torque_max));
        break;
      case ControlMode::velocity:
        item.velocity(static_cast<float>(command.velocity));
        break;
      case ControlMode::disabled:
        throw std::logic_error(
            "HighTorque disabled command cannot enter a control batch");
    }
  }
  impl_->robot->motor_send_cmd();
  impl_->control_dirty = false;
}

void HighTorqueMotorClient::requestFeedback()
{
  if (!isOpen())
  {
    return;
  }
  // A Panthera control packet already produces motor feedback.  Sending an
  // additional all-motor state request in every active control cycle creates
  // two back-to-back CAN transactions.  The C++ loop reaches the following
  // control packet before the higher-ID J5/J6 replies have arrived, which can
  // starve those axes while J1-J3 still look healthy.  This is also how the
  // vendor's motor_run and standalone gravity examples operate: query only
  // when no control packet is being sent, otherwise consume control feedback.
  if (impl_->enabled.empty())
  {
    // Use the status-only packet directly. The SDK's generic state helper
    // can fall back to a zero-velocity command on older firmware.
    for (auto* port : impl_->robot->CANPorts)
    {
      if (port != nullptr) port->send_get_motor_state_cmd2();
    }
  }
}

std::optional<MotionFeedback> HighTorqueMotorClient::receiveFeedback(
    std::chrono::milliseconds timeout)
{
  if (!isOpen())
  {
    return std::nullopt;
  }
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  do
  {
    impl_->collectFreshFeedback();
    if (!impl_->pending_feedback.empty())
    {
      auto result = impl_->pending_feedback.front();
      impl_->pending_feedback.pop_front();
      return result;
    }
    if (timeout.count() <= 0)
    {
      break;
    }
    std::this_thread::sleep_for(kFeedbackPollInterval);
  } while (std::chrono::steady_clock::now() < deadline);
  return std::nullopt;
}

void HighTorqueMotorClient::close() noexcept
{
  if (impl_ == nullptr || !impl_->open)
  {
    return;
  }
  try
  {
    impl_->robot->set_stop();
  }
  catch (...)
  {
    // Destructors and emergency cleanup must never mask the original error.
  }
  impl_->enabled.clear();
  impl_->open = false;
}

}  // namespace wit::core

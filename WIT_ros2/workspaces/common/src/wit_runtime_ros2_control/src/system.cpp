#include "wit_runtime_ros2_control/system.hpp"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"

namespace wit_runtime_ros2_control
{
namespace
{
constexpr char kLogger[] = "wit_runtime_ros2_control";
constexpr std::size_t kMaximumResponseBytes = 1024 * 1024;

bool has_interface(
  const std::vector<hardware_interface::InterfaceInfo> & interfaces,
  const std::string & name)
{
  return std::any_of(
    interfaces.begin(), interfaces.end(),
    [&name](const auto & interface) {return interface.name == name;});
}
}  // namespace

RuntimeSystem::~RuntimeSystem()
{
  close_runtime();
}

hardware_interface::CallbackReturn RuntimeSystem::on_init(
  const hardware_interface::HardwareInfo & info)
{
  activated_ = false;
  if (hardware_interface::SystemInterface::on_init(info) !=
    hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  try {
    const auto host = info_.hardware_parameters.find("host");
    if (host != info_.hardware_parameters.end()) {
      host_ = host->second;
    }
    const auto port = info_.hardware_parameters.find("port");
    if (port != info_.hardware_parameters.end()) {
      port_ = std::stoi(port->second);
    }
    const auto velocity = info_.hardware_parameters.find("velocity_limit");
    if (velocity != info_.hardware_parameters.end()) {
      velocity_limit_ = std::stod(velocity->second);
    }
    const auto gripper_velocity = info_.hardware_parameters.find("gripper_velocity_limit");
    if (gripper_velocity != info_.hardware_parameters.end()) {
      gripper_velocity_limit_ = std::stod(gripper_velocity->second);
    }
    const auto safe_home_velocity =
      info_.hardware_parameters.find("safe_home_velocity_limit");
    if (safe_home_velocity != info_.hardware_parameters.end()) {
      safe_home_velocity_limit_ = std::stod(safe_home_velocity->second);
    }
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger(kLogger), "Invalid runtime parameters: %s", error.what());
    return hardware_interface::CallbackReturn::ERROR;
  }

  if ((host_ != "127.0.0.1" && host_ != "localhost") ||
    port_ <= 0 || port_ > 65535 ||
    !std::isfinite(velocity_limit_) || velocity_limit_ <= 0.0 ||
    !std::isfinite(gripper_velocity_limit_) || gripper_velocity_limit_ <= 0.0 ||
    !std::isfinite(safe_home_velocity_limit_) || safe_home_velocity_limit_ < 0.05 ||
    safe_home_velocity_limit_ > 1.0 ||
    info_.joints.empty() || info_.joints.size() > 7)
  {
    RCLCPP_ERROR(
      rclcpp::get_logger(kLogger),
      "WIT runtime requires loopback, valid velocity limits, and 1..7 configured joints");
    return hardware_interface::CallbackReturn::ERROR;
  }

  const std::size_t joint_count = info_.joints.size();
  motor_ids_.reserve(joint_count);
  position_scales_.reserve(joint_count);
  position_offsets_.reserve(joint_count);
  joint_velocity_limits_.reserve(joint_count);
  effort_scales_.reserve(joint_count);
  for (std::size_t index = 0; index < info_.joints.size(); ++index) {
    const auto & joint = info_.joints[index];
    if (!has_interface(joint.command_interfaces, hardware_interface::HW_IF_POSITION) ||
      !has_interface(joint.state_interfaces, hardware_interface::HW_IF_POSITION) ||
      !has_interface(joint.state_interfaces, hardware_interface::HW_IF_VELOCITY))
    {
      RCLCPP_ERROR(
        rclcpp::get_logger(kLogger),
        "Joint '%s' must expose position command and position/velocity state",
        joint.name.c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }
    try {
      const auto read_parameter = [&joint](const std::string & name, const std::string & fallback) {
          const auto value = joint.parameters.find(name);
          return value == joint.parameters.end() ? fallback : value->second;
        };
      const int motor_id = std::stoi(
        read_parameter("motor_id", std::to_string(index + 1)));
      const double scale = std::stod(read_parameter("position_scale", "1.0"));
      const double offset = std::stod(read_parameter("position_offset", "0.0"));
      const double joint_velocity = std::stod(
        read_parameter("motor_velocity_limit", std::to_string(velocity_limit_)));
      const double effort_scale = std::stod(read_parameter("effort_scale", "1.0"));
      if (motor_id < 1 || motor_id > 7 || !std::isfinite(scale) || std::abs(scale) < 1e-12 ||
        !std::isfinite(offset) || !std::isfinite(joint_velocity) || joint_velocity <= 0.0 ||
        !std::isfinite(effort_scale))
      {
        throw std::invalid_argument("invalid motor mapping");
      }
      if (std::find(motor_ids_.begin(), motor_ids_.end(), motor_id) != motor_ids_.end()) {
        throw std::invalid_argument("duplicate motor_id");
      }
      motor_ids_.push_back(motor_id);
      position_scales_.push_back(scale);
      position_offsets_.push_back(offset);
      joint_velocity_limits_.push_back(joint_velocity);
      effort_scales_.push_back(effort_scale);
    } catch (const std::exception & error) {
      RCLCPP_ERROR(
        rclcpp::get_logger(kLogger), "Invalid mapping for joint '%s': %s",
        joint.name.c_str(), error.what());
      return hardware_interface::CallbackReturn::ERROR;
    }
  }

  const auto nan = std::numeric_limits<double>::quiet_NaN();
  command_positions_.assign(joint_count, nan);
  last_sent_positions_.assign(joint_count, nan);
  state_positions_.assign(joint_count, 0.0);
  state_velocities_.assign(joint_count, 0.0);
  state_efforts_.assign(joint_count, 0.0);
  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> RuntimeSystem::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> interfaces;
  interfaces.reserve(info_.joints.size() * 3);
  for (std::size_t index = 0; index < info_.joints.size(); ++index) {
    const auto & joint = info_.joints[index];
    interfaces.emplace_back(joint.name, hardware_interface::HW_IF_POSITION, &state_positions_[index]);
    interfaces.emplace_back(joint.name, hardware_interface::HW_IF_VELOCITY, &state_velocities_[index]);
    if (has_interface(joint.state_interfaces, hardware_interface::HW_IF_EFFORT)) {
      interfaces.emplace_back(joint.name, hardware_interface::HW_IF_EFFORT, &state_efforts_[index]);
    }
  }
  return interfaces;
}

std::vector<hardware_interface::CommandInterface> RuntimeSystem::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> interfaces;
  interfaces.reserve(info_.joints.size());
  for (std::size_t index = 0; index < info_.joints.size(); ++index) {
    interfaces.emplace_back(
      info_.joints[index].name, hardware_interface::HW_IF_POSITION,
      &command_positions_[index]);
  }
  return interfaces;
}

hardware_interface::CallbackReturn RuntimeSystem::on_activate(
  const rclcpp_lifecycle::State &)
{
  if (socket_fd_ < 0 && (!connect_runtime() || !validate_handshake())) {
    close_runtime();
    return hardware_interface::CallbackReturn::ERROR;
  }

  std::string response;
  std::ostringstream hold;
  // Current WIT_RPC/1 HOLD takes one velocity and atomically owns J1..J7.
  hold << std::setprecision(12) << "HOLD " << velocity_limit_;
  if (!request(hold.str(), response) || !update_state(response)) {
    activated_ = false;
    close_runtime();
    return hardware_interface::CallbackReturn::ERROR;
  }
  std::copy(state_positions_.begin(), state_positions_.end(), command_positions_.begin());
  std::copy(state_positions_.begin(), state_positions_.end(), last_sent_positions_.begin());
  activated_ = true;
  RCLCPP_INFO(
    rclcpp::get_logger(kLogger),
    "Explicit enable acquired the witd arm and gripper lease at %s:%d",
    host_.c_str(), port_);
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn RuntimeSystem::on_configure(
  const rclcpp_lifecycle::State &)
{
  activated_ = false;
  // Configuring a ROS/Web session is read-only.  HOLD is reserved for the
  // explicit inactive -> active transition initiated by the Web enable action.
  if (!connect_runtime() || !validate_handshake()) {
    close_runtime();
    return hardware_interface::CallbackReturn::ERROR;
  }
  std::string response;
  if (!request("SNAPSHOT", response) || !update_state(response)) {
    close_runtime();
    return hardware_interface::CallbackReturn::ERROR;
  }
  std::copy(state_positions_.begin(), state_positions_.end(), command_positions_.begin());
  std::copy(state_positions_.begin(), state_positions_.end(), last_sent_positions_.begin());
  RCLCPP_INFO(
    rclcpp::get_logger(kLogger), "Read-only witd feedback session configured at %s:%d",
    host_.c_str(), port_);
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn RuntimeSystem::on_deactivate(
  const rclcpp_lifecycle::State &)
{
  // Close the write gate before relinquishing control.  Returning to a named
  // pose is a separate, explicitly confirmed Web operation; ordinary disable
  // must not move the robot.
  activated_ = false;
  if (socket_fd_ < 0 && (!connect_runtime() || !validate_handshake())) {
    close_runtime();
    RCLCPP_ERROR(
      rclcpp::get_logger(kLogger),
      "Cannot reconnect to witd for explicit motor disable");
    return hardware_interface::CallbackReturn::ERROR;
  }
  std::string response;
  const bool disabled = request("EXIT disable", response, true);
  if (!disabled) {
    RCLCPP_ERROR(
      rclcpp::get_logger(kLogger),
      "Explicit motor disable failed; retaining the read-only session for diagnosis");
  } else {
    RCLCPP_INFO(
      rclcpp::get_logger(kLogger),
      "Motors disabled; read-only feedback session remains configured");
  }
  return disabled ? hardware_interface::CallbackReturn::SUCCESS :
         hardware_interface::CallbackReturn::ERROR;
}

hardware_interface::CallbackReturn RuntimeSystem::on_cleanup(
  const rclcpp_lifecycle::State &)
{
  activated_ = false;
  close_runtime();
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type RuntimeSystem::read(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  // Inactive hardware remains a passive observer.  A temporary telemetry
  // timeout must not make a later explicit Web enable impossible.
  if (socket_fd_ < 0 && !activated_) {
    if (!connect_runtime() || !validate_handshake()) {
      close_runtime();
      return hardware_interface::return_type::OK;
    }
  }
  std::string response;
  if (!request("SNAPSHOT", response) || !update_state(response)) {
    close_runtime();
    if (!activated_) {
      RCLCPP_WARN(
        rclcpp::get_logger(kLogger),
        "Inactive witd telemetry timed out; retaining the last frame and retrying");
      return hardware_interface::return_type::OK;
    }
    return hardware_interface::return_type::ERROR;
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type RuntimeSystem::write(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  // controller_manager may still call write() while the component is inactive.
  // Never send a motion command until on_activate() has acquired the witd lease.
  if (!activated_) {
    return hardware_interface::return_type::OK;
  }

  for (std::size_t index = 0; index < info_.joints.size(); ++index) {
    if (!std::isfinite(command_positions_[index])) {
      command_positions_[index] = state_positions_[index];
    }
  }

  // J1..J6 are sent as one atomic streamed sample. witd owns the shared,
  // profile-generated gravity feed-forward and tracking compensation; ROS2
  // contributes only the nominal MoveIt trajectory.
  if (info_.joints.size() >= 6 &&
      std::equal(motor_ids_.begin(), motor_ids_.begin() + 6,
        std::array<int, 6>{1, 2, 3, 4, 5, 6}.begin())) {
    if (!send_arm_positions()) {
      close_runtime();
      return hardware_interface::return_type::ERROR;
    }
    for (std::size_t index = 0; index < 6; ++index) {
      last_sent_positions_[index] = command_positions_[index];
    }
  } else {
    RCLCPP_ERROR(
      rclcpp::get_logger(kLogger),
      "RuntimeSystem requires J1..J6 in canonical motor order");
    close_runtime();
    return hardware_interface::return_type::ERROR;
  }

  // J7 remains an independent gripper command and is not part of arm gravity
  // or tracking compensation.
  for (std::size_t index = 6; index < info_.joints.size(); ++index) {
    if (!std::isfinite(last_sent_positions_[index]) ||
      std::abs(command_positions_[index] - last_sent_positions_[index]) > 1e-9) {
      if (!send_position(index, command_positions_[index])) {
        close_runtime();
        return hardware_interface::return_type::ERROR;
      }
      last_sent_positions_[index] = command_positions_[index];
    }
  }
  return hardware_interface::return_type::OK;
}

bool RuntimeSystem::connect_runtime()
{
  close_runtime();
  socket_fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
  if (socket_fd_ < 0) {
    return false;
  }
  timeval timeout{};
  timeout.tv_sec = 1;
  ::setsockopt(socket_fd_, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
  ::setsockopt(socket_fd_, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout));

  sockaddr_in address{};
  address.sin_family = AF_INET;
  address.sin_port = htons(static_cast<std::uint16_t>(port_));
  if (::inet_pton(AF_INET, "127.0.0.1", &address.sin_addr) != 1 ||
    ::connect(socket_fd_, reinterpret_cast<sockaddr *>(&address), sizeof(address)) != 0)
  {
    RCLCPP_ERROR(
      rclcpp::get_logger(kLogger), "Cannot connect to witd at %s:%d: %s",
      host_.c_str(), port_, std::strerror(errno));
    close_runtime();
    return false;
  }
  return true;
}

void RuntimeSystem::close_runtime()
{
  if (socket_fd_ >= 0) {
    ::shutdown(socket_fd_, SHUT_RDWR);
    ::close(socket_fd_);
    socket_fd_ = -1;
  }
  receive_buffer_.clear();
}

bool RuntimeSystem::request(
  const std::string & command, std::string & response, bool log_error)
{
  if (socket_fd_ < 0) {
    return false;
  }
  const std::string message = command + "\n";
  std::size_t sent = 0;
  while (sent < message.size()) {
    const auto result = ::send(socket_fd_, message.data() + sent, message.size() - sent, 0);
    if (result <= 0) {
      if (log_error) {
        RCLCPP_ERROR(rclcpp::get_logger(kLogger), "witd send failed: %s", std::strerror(errno));
      }
      return false;
    }
    sent += static_cast<std::size_t>(result);
  }

  while (true) {
    const auto newline = receive_buffer_.find('\n');
    if (newline != std::string::npos) {
      response = receive_buffer_.substr(0, newline);
      receive_buffer_.erase(0, newline + 1);
      break;
    }
    char buffer[4096];
    const auto received = ::recv(socket_fd_, buffer, sizeof(buffer), 0);
    if (received <= 0) {
      if (log_error) {
        RCLCPP_ERROR(rclcpp::get_logger(kLogger), "witd receive failed: %s", std::strerror(errno));
      }
      return false;
    }
    receive_buffer_.append(buffer, static_cast<std::size_t>(received));
    if (receive_buffer_.size() > kMaximumResponseBytes) {
      if (log_error) {
        RCLCPP_ERROR(rclcpp::get_logger(kLogger), "witd response exceeds size limit");
      }
      return false;
    }
  }
  if (!response_ok(response)) {
    if (log_error) {
      RCLCPP_ERROR(rclcpp::get_logger(kLogger), "witd rejected '%s': %s", command.c_str(), response.c_str());
    }
    return false;
  }
  return true;
}

bool RuntimeSystem::validate_handshake()
{
  std::string response;
  std::string protocol;
  return request("HELLO", response) &&
         parse_string(response, "protocol", protocol) &&
         protocol == "WIT_RPC/1";
}

bool RuntimeSystem::update_state(const std::string & response)
{
  for (std::size_t index = 0; index < info_.joints.size(); ++index) {
    const std::string marker = "\"motor_id\":" + std::to_string(motor_ids_[index]);
    const auto begin = response.find(marker);
    const auto end = begin == std::string::npos ? std::string::npos : response.find('}', begin);
    if (begin == std::string::npos || end == std::string::npos) {
      RCLCPP_ERROR(rclcpp::get_logger(kLogger), "witd response has no state for motor %d", motor_ids_[index]);
      return false;
    }
    const std::string object = response.substr(begin, end - begin);
    double position = 0.0;
    double velocity = 0.0;
    double torque = 0.0;
    if (!parse_number(object, "position", position) ||
      !parse_number(object, "velocity", velocity) ||
      !parse_number(object, "torque", torque))
    {
      RCLCPP_ERROR(rclcpp::get_logger(kLogger), "Invalid state for motor %d", motor_ids_[index]);
      return false;
    }
    state_positions_[index] =
      (position - position_offsets_[index]) * position_scales_[index];
    state_velocities_[index] = velocity * position_scales_[index];
    state_efforts_[index] = torque * effort_scales_[index];
  }
  return true;
}

bool RuntimeSystem::send_position(std::size_t joint_index, double position)
{
  const double motor_position =
    position / position_scales_[joint_index] + position_offsets_[joint_index];
  std::ostringstream command;
  command << std::setprecision(17)
          << "MOVE " << motor_ids_[joint_index] << " pos_vel " << motor_position
          << " 0 " << joint_velocity_limits_[joint_index] << " 0 0 0";
  std::string response;
  return request(command.str(), response);
}

bool RuntimeSystem::send_arm_positions()
{
  std::ostringstream command;
  command << std::setprecision(17) << "MOVE_ARM_POSVEL";
  for (std::size_t index = 0; index < 6; ++index) {
    const double motor_position =
      command_positions_[index] / position_scales_[index] + position_offsets_[index];
    command << ' ' << motor_position;
  }
  for (std::size_t index = 0; index < 6; ++index) {
    command << ' ' << joint_velocity_limits_[index];
  }
  std::string response;
  return request(command.str(), response);
}

bool RuntimeSystem::response_ok(const std::string & response)
{
  return response.find("\"ok\":true") != std::string::npos ||
         response.find("\"ok\": true") != std::string::npos;
}

bool RuntimeSystem::parse_string(
  const std::string & json, const std::string & key, std::string & value)
{
  const auto key_position = json.find("\"" + key + "\"");
  const auto colon = key_position == std::string::npos ? std::string::npos : json.find(':', key_position);
  const auto begin = colon == std::string::npos ? std::string::npos : json.find('"', colon + 1);
  const auto end = begin == std::string::npos ? std::string::npos : json.find('"', begin + 1);
  if (begin == std::string::npos || end == std::string::npos) {
    return false;
  }
  value = json.substr(begin + 1, end - begin - 1);
  return true;
}

bool RuntimeSystem::parse_number(
  const std::string & json, const std::string & key, double & value)
{
  const auto key_position = json.find("\"" + key + "\"");
  const auto colon = key_position == std::string::npos ? std::string::npos : json.find(':', key_position);
  if (colon == std::string::npos) {
    return false;
  }
  try {
    std::size_t parsed = 0;
    value = std::stod(json.substr(colon + 1), &parsed);
    return parsed > 0 && std::isfinite(value);
  } catch (const std::exception &) {
    return false;
  }
}

}  // namespace wit_runtime_ros2_control

PLUGINLIB_EXPORT_CLASS(
  wit_runtime_ros2_control::RuntimeSystem,
  hardware_interface::SystemInterface)

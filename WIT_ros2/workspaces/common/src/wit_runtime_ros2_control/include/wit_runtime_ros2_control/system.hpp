#ifndef WIT_RUNTIME_ROS2_CONTROL__SYSTEM_HPP_
#define WIT_RUNTIME_ROS2_CONTROL__SYSTEM_HPP_

#include <cstddef>
#include <string>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp_lifecycle/state.hpp"

namespace wit_runtime_ros2_control
{

class RuntimeSystem final : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(RuntimeSystem)

  ~RuntimeSystem() override;

  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareInfo & info) override;
  hardware_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_cleanup(
    const rclcpp_lifecycle::State & previous_state) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  bool connect_runtime();
  void close_runtime();
  bool request(const std::string & command, std::string & response, bool log_error = true);
  bool validate_handshake();
  bool update_state(const std::string & response);
  bool send_arm_positions();
  bool send_position(std::size_t joint_index, double position);
  static bool response_ok(const std::string & response);
  static bool parse_string(
    const std::string & json, const std::string & key, std::string & value);
  static bool parse_number(
    const std::string & json, const std::string & key, double & value);

  std::string host_{"127.0.0.1"};
  int port_{8765};
  int socket_fd_{-1};
  double velocity_limit_{0.5};
  double gripper_velocity_limit_{1.0};
  double safe_home_velocity_limit_{0.3};
  std::string receive_buffer_;
  bool activated_{false};

  std::vector<int> motor_ids_;
  std::vector<double> position_scales_;
  std::vector<double> position_offsets_;
  std::vector<double> joint_velocity_limits_;
  std::vector<double> effort_scales_;
  std::vector<double> command_positions_;
  std::vector<double> last_sent_positions_;
  std::vector<double> state_positions_;
  std::vector<double> state_velocities_;
  std::vector<double> state_efforts_;

};

}  // namespace wit_runtime_ros2_control

#endif  // WIT_RUNTIME_ROS2_CONTROL__SYSTEM_HPP_

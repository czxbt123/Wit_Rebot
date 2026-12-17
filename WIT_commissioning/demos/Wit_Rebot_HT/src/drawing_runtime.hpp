#pragma once

#include <controller_manager_msgs/srv/list_controllers.hpp>
#include <controller_manager_msgs/srv/list_hardware_components.hpp>
#include <controller_manager_msgs/srv/set_hardware_component_state.hpp>
#include <controller_manager_msgs/srv/switch_controller.hpp>
#include <rclcpp/rclcpp.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <future>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>

namespace wit_rebot_ht_shape_drawing
{

// Also guard direct "ros2 run" invocations. ROS resolves duplicate parameter
// assignments before creating the node, so check ambiguity before rclcpp::init.
inline void validateDrawingArguments(int argc, char ** argv)
{
  if (argc == 1) {return;}
  if (std::string_view(argv[1]) != "--ros-args") {
    throw std::invalid_argument("直接运行绘图程序请使用 --ros-args -p drawing_mode:=preview|simulation|real");
  }
  bool mode_seen = false;
  for (int i = 2; i < argc; ++i) {
    const std::string_view flag(argv[i]);
    if (flag == "--" && i + 1 == argc) {break;}
    if (++i == argc) {throw std::invalid_argument("绘图参数缺少值");}
    const std::string_view value(argv[i]);
    if (flag == "--log-level" && !value.starts_with("-")) {continue;}
    const auto separator = value.find(":=");
    const auto key = value.substr(0, separator);
    if ((flag != "-p" && flag != "--param") || separator == std::string_view::npos ||
      key.empty() || key.find(':') != std::string_view::npos || key == "direct_ht")
    {
      throw std::invalid_argument("绘图仅接受 -p 参数名:=值 和 --log-level，禁用 direct_ht 和重映射");
    }
    if (key == "drawing_mode") {
      const auto mode = value.substr(separator + 2);
      if (mode_seen || (mode != "preview" && mode != "simulation" && mode != "real")) {
        throw std::invalid_argument("drawing_mode 只能指定一次，可选 preview、simulation 或 real");
      }
      mode_seen = true;
    }
  }
}

inline constexpr std::array drawing_controller_names{"arm_controller", "gripper_controller"};
inline constexpr std::string_view drawing_controller_type =
  "joint_trajectory_controller/JointTrajectoryController";

inline auto drawingControllerSwitch(bool enable)
{
  auto request = std::make_shared<controller_manager_msgs::srv::SwitchController::Request>();
  auto & names = enable ? request->activate_controllers : request->deactivate_controllers;
  names.assign(drawing_controller_names.begin(), drawing_controller_names.end());
  request->strictness = request->STRICT;
  request->activate_asap = false;  // Wait for both sets of interfaces before starting either.
  request->timeout.sec = 10;
  return request;
}

inline std::string drawingControllerStatus(
  const controller_manager_msgs::srv::ListControllers::Response & controllers)
{
  std::string result;
  for (const auto * name : drawing_controller_names) {
    if (!result.empty()) {result += "，";}
    result += name;
    result += "=";
    bool found = false;
    for (const auto & c : controllers.controller) {
      if (c.name != name) {continue;}
      if (found) {result += "/重复项 ";}
      found = true;
      result += c.state;
      if (c.type != drawing_controller_type) {result += "（类型 " + c.type + "）";}
    }
    if (!found) {result += "缺失";}
  }
  return result;
}

// RuntimeSystem validates the witd HELLO product, backend and read-only flag
// on configuration and activation. Bind the selected ros2_control component
// across planning, operator confirmation and shutdown.
class DrawingSession
{
public:
  bool ownsLifecycle() const {return !name_.empty() && name_ != "FakeSystem";}
  const std::string & name() const {return name_;}

  void verify(
    std::string_view mode, bool activated,
    const controller_manager_msgs::srv::ListHardwareComponents::Response & hardware,
    const controller_manager_msgs::srv::ListControllers::Response & controllers)
  {
    if (hardware.component.size() != 1) {
      throw std::runtime_error("需要独立的 HT 控制组件，拒绝混合会话");
    }
    const auto & component = hardware.component.front();
    const bool mock = component.name == "FakeSystem" &&
      component.class_type == "mock_components/GenericSystem";
    const bool runtime = component.class_type == "wit_runtime_ros2_control/RuntimeSystem";
    const bool simulated = runtime && component.name == "WitRebotHTSimulationSystem";
    const bool real = runtime && component.name == "WitRebotHTRuntimeSystem";
    if (!((mode == "real" && real) || (mode == "simulation" && (mock || simulated)))) {
      throw std::runtime_error("绘图模式与控制组件不匹配，请核对 --sim 或 --real 和 ROS 2 会话");
    }
    if (!name_.empty() && component.name != name_) {
      throw std::runtime_error("预演后控制组件已切换，请重新规划");
    }
    const std::string state = mock || activated ? "active" : "inactive";
    if (component.state.label != state) {
      const auto status = drawingControllerStatus(controllers);
      if (real && component.state.label == "unconfigured") {
        throw std::runtime_error("HT 组件未配置（unconfigured），请检查 witd 故障与实时反馈。"
          "勿依据旧姿态执行回零或强制切换。详见 WIT_ros2/docs/EXAMPLES_ZH.md。" + status);
      }
      if (!activated && real && component.state.label == "active") {
        throw std::runtime_error("HT 实机组件仍为 active，拒绝接管。请保留原控制服务，"
          "先确认无故障、反馈正常且无其他任务，再检查原会话回零路径。"
          "参见 WIT_ros2/docs/EXAMPLES_ZH.md。" + status);
      }
      throw std::runtime_error("需要状态为 " + state + " 的 " + component.name +
        "，当前为 " + component.state.label + "，拒绝接管其他会话。" + status);
    }
    const auto & list = controllers.controller;
    for (const auto * name : drawing_controller_names) {
      const auto named = [name](const auto & c) {return c.name == name;};
      const auto it = std::find_if(list.begin(), list.end(), named);
      if (it == list.end() || it->state != state || it->type != drawing_controller_type ||
        std::count_if(list.begin(), list.end(), named) != 1)
      {
        throw std::runtime_error("绘图需要两个状态为 " + state +
          " 的 JointTrajectoryController。" + drawingControllerStatus(controllers));
      }
    }
    name_ = component.name;
  }

private:
  std::string name_;
};

// A separate thread spins the executor. No transition is retried on timeout.
class DrawingRuntime
{
  using Hardware = controller_manager_msgs::srv::ListHardwareComponents;
  using Controllers = controller_manager_msgs::srv::ListControllers;
  using SetState = controller_manager_msgs::srv::SetHardwareComponentState;
  using Switch = controller_manager_msgs::srv::SwitchController;

public:
  explicit DrawingRuntime(const rclcpp::Node::SharedPtr & node)
  : node_(node)
  {
    // Only startup overrides can select a backend. Runtime parameter updates
    // must not turn a preview into motion while the operator inspects RViz.
    const auto & params = node_->get_node_parameters_interface()->get_parameter_overrides();
    if (params.contains("direct_ht")) {
      throw std::invalid_argument("direct_ht 已停用，请显式选择绘图模式");
    }
    const auto it = params.find("drawing_mode");
    if (it != params.end()) {mode_ = it->second.get<std::string>();}
    if (!previewOnly() && !isReal() && mode_ != "simulation") {
      throw std::invalid_argument("不支持的绘图模式");
    }
    RCLCPP_INFO(node_->get_logger(), "WIT_DRAWING_MODE_V2  %s", mode_.c_str());
  }

  bool previewOnly() const {return mode_ == "preview";}
  bool isReal() const {return mode_ == "real";}

  bool ownsLifecycle() const {return session_.ownsLifecycle();}

  void checkBeforePlanning()
  {
    if (!previewOnly()) {
      checkSession(false);
      RCLCPP_INFO(node_->get_logger(), "绘图控制组件 %s", session_.name().c_str());
    }
  }

  void activate()
  {
    if (previewOnly()) {throw std::logic_error("仅预演模式禁止执行");}
    if (session_.name().empty()) {throw std::logic_error("规划前未确认控制组件");}
    checkSession(false);
    if (ownsLifecycle()) {
      // Even a timed-out activation may have acquired a real control lease.
      transition_started_ = true;
      setComponent(true);
      switchControllers(true);
      checkSession(true);
    }
  }

  // Called only after successful motion and independently verified home feedback.
  void finish()
  {
    if (!ownsLifecycle()) {return;}
    if (!transition_started_) {throw std::logic_error("拒绝接管其他控制会话");}
    checkSession(true);
    switchControllers(false);
    setComponent(false);
    checkSession(false);
    transition_started_ = false;
  }

  void onFailure() const noexcept
  {
    if (!transition_started_) {return;}
    const auto log = node_->get_logger();
    if (isReal()) {
      RCLCPP_ERROR(log, "实机流程中断，电机可能仍使能。未追加回零或失能命令。"
        "请保留控制服务，先确认机械臂有可靠支撑，再检查控制器状态并受控处理。");
    } else {
      RCLCPP_ERROR(log, "仿真流程中断，请核对仿真控制器状态，未追加回零或失能命令。");
    }
    if (!rclcpp::ok()) {return;}
    try {
      const auto hardware = call<Hardware>({}, std::chrono::milliseconds(400));
      const auto controllers = call<Controllers>({}, std::chrono::milliseconds(400));
      for (const auto & hw : hardware->component) {
        RCLCPP_ERROR(log, "硬件组件 %s 当前状态 %s", hw.name.c_str(), hw.state.label.c_str());
      }
      RCLCPP_ERROR(log, "%s", drawingControllerStatus(*controllers).c_str());
    } catch (...) {
      RCLCPP_ERROR(log, "无法确认控制器状态，请检查原 ROS 2 和 witd 进程。");
    }
  }

private:
  template<class Service>
  typename Service::Response::SharedPtr call(
    typename Service::Request::SharedPtr request = {},
    std::chrono::milliseconds timeout = std::chrono::seconds(3)) const
  {
    const std::string name = std::string("/controller_manager/") + serviceName<Service>();
    auto client = node_->create_client<Service>(name);
    if (!client->wait_for_service(timeout)) {throw std::runtime_error(name + " 不可用");}
    if (!request) {request = std::make_shared<typename Service::Request>();}
    auto result = client->async_send_request(request);
    if (result.wait_for(timeout) != std::future_status::ready) {
      throw std::runtime_error(name + " 超时，请检查控制器状态");
    }
    return result.get();
  }

  template<class Service>
  static constexpr const char * serviceName()
  {
    if constexpr (std::is_same_v<Service, Hardware>) {return "list_hardware_components";}
    if constexpr (std::is_same_v<Service, Controllers>) {return "list_controllers";}
    if constexpr (std::is_same_v<Service, SetState>) {return "set_hardware_component_state";}
    if constexpr (std::is_same_v<Service, Switch>) {return "switch_controller";}
  }

  void checkSession(bool active)
  {
    const auto hardware = call<Hardware>();
    const auto controllers = call<Controllers>();
    const auto nodes = node_->get_node_names();
    for (const auto * name : {"/controller_manager", "/move_group"}) {
      if (std::count(nodes.begin(), nodes.end(), name) != 1) {
        throw std::runtime_error(std::string("需要唯一的 ") + name + "，请检查 ROS_DOMAIN_ID");
      }
    }
    session_.verify(mode_, active, *hardware, *controllers);
  }

  void setComponent(bool enable) const
  {
    auto request = std::make_shared<SetState::Request>();
    request->name = session_.name();
    auto & target = request->target_state;
    target.id = enable ? target.PRIMARY_STATE_ACTIVE : target.PRIMARY_STATE_INACTIVE;
    target.label = enable ? "active" : "inactive";
    const auto result = call<SetState>(request, std::chrono::seconds(15));
    if (!result->ok || result->state.id != target.id) {
      throw std::runtime_error("HT 组件状态切换失败");
    }
  }

  void switchControllers(bool enable) const
  {
    if (!call<Switch>(drawingControllerSwitch(enable), std::chrono::seconds(15))->ok) {
      throw std::runtime_error("arm_controller 和 gripper_controller 成组切换失败，请检查电机使能状态");
    }
  }

  rclcpp::Node::SharedPtr node_;
  std::string mode_{"preview"};
  DrawingSession session_;
  bool transition_started_{false};
};

}  // namespace wit_rebot_ht_shape_drawing

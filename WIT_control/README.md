# WIT control

此模块保存与具体硬件无关的控制律：重力补偿、自由拖动、关节控制、
位姿控制和轨迹跟踪。禁止导入串口、FastAPI 或 ROS2。

`wit_control_cpp` 提供无硬件依赖、无模型实现依赖的 PD、重力前馈和重力闭环。
重力模型与运动学只通过 `interfaces/` 抽象；C++ Pinocchio 具体实现位于
`WIT_pinocchio`，以独立的 `WIT::pinocchio` CMake 目标提供。

目录边界：

- `include/wit/control/interfaces/`：模型无关的重力与运动学接口；
- `include/wit/control/gravity/`、`src_cpp/gravity/`：重力控制算法；
- `motion/`：后续关节/笛卡尔轨迹跟踪控制器；
- `transition/`：minimum-jerk、return-home、controlled-stop 等过渡算法。

`transition/MinimumJerkTransition` 已用于运动学轨迹和重力补偿受控回零。
该目录不放 runtime 状态机、串口或 ROS 消息。实际使能、命令仲裁、Watchdog、
安全退出和硬件生命周期仍由 `WIT_runtime/witd` 负责。

原有 `wit/control/*.hpp` 保留为兼容头；新代码使用上述分层路径。

审核后的控制参数来自根目录 `configs/controllers/`。本包的 `platform/` 只选择
实现，不复制机器人型号、串口路径或控制参数。

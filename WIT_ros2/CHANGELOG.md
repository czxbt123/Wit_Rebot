# WIT_ros2 修改记录

## 2026-12-17 · 绘图同时管理手臂与夹爪控制器

绘图原来只激活 `arm_controller`，张开的 J7 没有闭合指令。HT 实机和纯仿真在确认时用一次
`STRICT` 请求启用手臂与夹爪控制器，回零复核后成组停用。Mock 复用已激活的两个控制器。
任一控制器缺失、重复、类型或状态不符都拒绝执行。同步更新[绘图及中断处理](docs/EXAMPLES_ZH.md#ht-drawing-recovery)。

复现使用 `python -m pytest -q WIT_ros2/tests WIT_runtime/tests/python/test_active_setup.py` 和
`ctest --test-dir WIT_ros2/workspaces/Wit_Rebot_HT/build/wit_rebot_ht_moveit_commander -R '^drawing_' --output-on-failure`。
覆盖开度变化、无效反馈、控制器错配和旧版本拒绝。无窗口 MuJoCo 完成三种绘图，超大爱心规划不完整时未执行。
一次在失能后放置较久的仿真中，起始姿态已偏离零位，MoveIt 报自碰撞，未执行闭爪或进场。重新启动独立仿真后复测通过。
Mock 验证预演、取消及闭爪顺序。未验证实机、影子模式、Gazebo 或 Isaac。

## 2026-12-17 · 绘图中断与通信故障分开处理

HT 绘图中断后 ROS 组件仍可能保持 active，新进程不能接管。若底层反馈超时导致组件变成 unconfigured，
控制器名称旁的 active 也不能证明电机可用。更新[中断和故障处理](docs/EXAMPLES_ZH.md#ht-drawing-recovery)，
纠正关闭服务会自动回零的描述。补充首次拒绝、到位复核、时间戳去重、无效数据和会话状态测试。
无窗口仿真退出时，执行器可能被外部关闭或在发布时丢失上下文。两个发布器处理外部关闭，仿真发布器在上下文仍有效时继续抛出发布异常。

`python -m pytest -q WIT_ros2/tests WIT_runtime/tests/python/test_active_setup.py` 验证入口、到位复核和会话安全。
按[绘图教程](docs/EXAMPLES_ZH.md)运行无窗口 MuJoCo，文字与爱心连续完成。退出回调额外用四种模拟异常路径验证。
实机仅查看日志和状态，未启停任何实机组件，未更改通信超时。

## 2026-12-17 · 区分预演、纯仿真和实机绘图

过去 Mock 与实机复用同一条确认路径，仿真和实机组件同名，仅凭名称无法识别实际连接的后端。
HT 纯仿真改用 `WitRebotHTSimulationSystem`，实机和影子模式保留 `WitRebotHTRuntimeSystem`。
公共桥接在连接、重连及使能前校验 `HELLO` 中的产品、后端、协议和只读状态。保留 DM 的原协议握手。
绘图规划前绑定会话，确认后复核，拒绝模式混用、旧二进制和已被接管的会话。修复状态发布进程退出时重复关闭 ROS 的问题。

- `python -m pytest -q WIT_ros2/tests WIT_runtime/tests/python/test_active_setup.py` 通过 81 项，含配置破损、错配、取消及拒绝路径检查。
- `ctest --test-dir WIT_ros2/workspaces/common/build/wit_runtime_ros2_control -R runtime_identity --output-on-failure` 通过。
- 按[示例](docs/EXAMPLES_ZH.md)启动无界面 Mock 和 MuJoCo，已验证启动、规划及模拟执行。Gazebo、Isaac 仅核对配置，未运行实机、影子模式或 RViz 界面。

## 2026-12-17

13 号写字此前没有独立终端实机入口。运行 `python WIT_ros2/run.py runtime --drawing`
后用 13 号 `--real`，兼容 12 号原有的 `--heart`。共用绘图流程的拒绝路径检查和
ROS 2 测试 45 项通过。隔离域模拟反馈验证 WIT 全部笔画及回零失能，未驱动实机。

HT 画心原先依赖 Web 使能，Conda 下关节发布器还可能误用 Python 3.11 导致 RViz 缺少反馈。
启动器改用系统 Python，新增 `python WIT_ros2/run.py runtime --heart`，读取活动配置中的
抓取自由运动关节限速。配合 12 号 `--real` 使用，命令见 docs/EXAMPLES_ZH.md。
ROS 2 测试 45 项通过。隔离域中以模拟 RPC 反馈验证发布器、控制器激活、五段执行和回零失能，
执行约 15.0 秒。未连接实机，未验证 RViz 图形显示。

12 号爱心示例原先可能在后段规划失败前下发运动。补充整条轨迹预演与确认说明，
增加源码边界回归，检查路径完整性、起点偏移、取消和确认后复用计划。
运行 `python -m pytest -q WIT_ros2/tests`，45 项通过。Mock 验证见 commissioning 修改记录，未连接实机。

HT 和 DM 的 MoveIt 原先依赖仓库自有的 Pinocchio 插件。为采用 MoveIt 官方求解器，
两套 `arm` 配置改用 `moveit_kinematics` 提供的 KDL，保留完整位姿约束和 50 ms 搜索超时。
安装和环境检查同步切换，旧插件源码保留并用 `COLCON_IGNORE` 排除。原生控制、重力补偿和视觉预检仍用 Pinocchio。

在仓库根目录运行 `python WIT_ros2/run.py build`、`./Wit_Rebot_setup.sh --check ros2`，
再启动 `python WIT_ros2/run.py moveit`。在已加载 ROS 2 的另一终端验证插件及 HT 历史观察位。

```bash
ros2 param get /move_group robot_description_kinematics.arm.kinematics_solver
ros2 service call /check_state_validity moveit_msgs/srv/GetStateValidity \
  "{group_name: arm, robot_state: {is_diff: true, joint_state: {name: [joint1, joint2, joint3, joint4, joint5, joint6], position: [0.021293, 0.735831, 1.031664, -0.78854, -0.006283, 0.0]}}}"
```

两套工作区均构建通过，54 项回归测试通过。Mock 服务确认参数为
`kdl_kinematics_plugin/KDLKinematicsPlugin`。HT 6 组和 DM 3 组 FK→IK→FK 数值回代均通过。
修正腕部模型前，保持姿态沿基座 +Z 规划 12 mm 时，DM 3 组、HT 3 组完成。HT 另 3 组含上述观察位，
启用 D405 的模型在起点和上移 4 mm 处均报告 `link5` 与 `camera_link` 自碰撞。

在 `WIT_description` 修正 J6 法兰归属和 D405 安装面后，重建 `wit_description_ros`，
重新启动 MoveIt Mock 并执行上述查询，观察位返回 `valid: true`。HT 六个姿态及其
12 mm 直线路径全部通过，两个已知碰撞姿态仍被拒绝。未修改 SRDF 碰撞规则，未驱动实机。

## 2026-12-16

注册表遗漏 GraspNet 抓取和入盒，ROS 启动时也可能误切解释器。现在从公共注册表识别 14、16、17、18，只有直接运行绘图 Demo 才切项目解释器。

验证时核对 demo --list、工作区校验与 ROS 资源边界测试。

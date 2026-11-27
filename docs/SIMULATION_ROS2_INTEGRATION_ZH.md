# ROS2、MuJoCo 与 Isaac Sim 集成说明

## 来源与基线

- 当前控制基线：提交 `ee8a62b`，标签 `pinocchio-debug-ready`（“pinocchio调式好版本”）。
- 导入来源：`origin/lyl/mit-simulation`，审计时提交 `4f48c52`。
- 集成分支：`integrate-lyl-mit-simulation`。

没有直接合并整个来源分支。该分支同时包含旧版 runtime、core、Web 和配置改动，整体
合并会覆盖已经完成的 Panthera-HT 控制、标定和安全逻辑。本次只导入三个目标模块及
其必需的 Panthera 仿真 Mesh，并逐项适配当前接口。

## 最终依赖方向

```text
WIT_ros2 ───────────────┐
WIT_mujoco ─────────────┼──> WIT_description（模型与几何唯一来源）
WIT_isaac_sim ──────────┘

WIT_ros2/ros2_control ──WIT_RPC/1──> WIT_runtime/witd ──> WIT_core ──> 硬件

WIT_mujoco   ──> MuJoCo/MJCF（不访问真机）
WIT_isaac_sim──> Isaac Sim/USD/PhysX（不访问真机）
```

禁止反向依赖：runtime、control、core 和 Pinocchio 都不能依赖 ROS2、MuJoCo 或
Isaac Sim。三个上层模块之间也不互相导入。

## 模型统一策略

- 实机、Pinocchio 和 Isaac FK/IK 使用
  `WIT_description/urdf/Panthera_HT_kinematics.urdf`，末端统一为 `tcp_link`。
- ROS/MoveIt 使用 `WIT_description/urdf/ReBot_Arm_Panthera_HT.xacro` 作为规划显示适配：
  六轴原点、轴、限位和惯性与规范模型一致，只额外表达可动双指夹爪。
- MuJoCo 使用独立 MJCF 表达物理属性，但视觉/碰撞 OBJ 只从
  `WIT_description/meshes/panthera_ht_rebot_v1` 读取，不在仿真包复制。
- Isaac USD 是仿真器资产；运动学仍读取规范 URDF，避免从 USD 再维护一套 FK/IK 参数。

## 硬件边界

`wit_runtime_ros2_control` 不包含厂家 SDK，也不打开串口。每个 ros2_control 关节通过
参数声明：

- `motor_id`
- `position_scale`
- `position_offset`
- `motor_velocity_limit`
- 可选 `effort_scale`

Panthera J1～J6 使用 1:1 rad 映射；J7 的 0～2 rad 电机范围映射为左指 0～0.04 m，
右指由 URDF mimic 关系联动。插件只连接本机 `witd`，断开时执行 `EXIT disable`。

## 已完成验证

- ROS2 Python 结构测试：22 项通过（包含 Conda/ROS 构建环境隔离测试）。
- MuJoCo 模型、动作和协议测试：36 项通过。
- Isaac Sim 注册、协议、轨迹和规范 URDF FK/IK 测试：13 项通过。
- `ReBot_Arm_Panthera_HT.xacro` 和 runtime Xacro 均通过 `check_urdf`。
- ROS2 Humble 公共工作区的 `wit_description_ros`、`wit_runtime_ros2_control` 编译通过。
- Panthera 工作区的接口、MoveIt 配置和 17 个 C++ 示例全部编译通过。
- Panthera FakeSystem、双控制器、OMPL/Pilz 与 MoveGroup 已完成无 RViz 启动冒烟测试。

Isaac Sim 完整 GUI/PhysX 启动仍要求本机安装对应版本的 NVIDIA Isaac Sim；离线验证不
把完整模拟器复制进仓库。

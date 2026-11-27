# WIT_ros2 架构说明

## 1. 模块定位

`WIT_ros2` 管理 ROS2 Humble、MoveIt 2、ros2_control 工作区和示例程序。它包含两个产品
工作区以及一个跨产品公共工作区，不保存 MuJoCo/Isaac Sim 模型，也不直接访问串口或 CAN。

## 2. 顶层管理层

```text
WIT_ros2/
├── config/<product_id>.yaml # 产品、ROS 包和 launch 入口登记
├── wit_ros2/
│   ├── registry.py          # 发现 package.xml 并校验登记关系
│   └── cli.py               # list/validate/build/test/run
├── workspaces/common/       # 公共描述安装包和真机 runtime 适配
├── workspaces/panthera_ht_rebot_v1/
├── workspaces/dm_rebot_v1/
└── tests/                   # 目录边界、CLI、注册和硬件边界测试
```

CLI 构建产品时先构建 `common`，再加载其环境并构建产品工作区；运行时自动加载 common 和
产品的 `install/setup.bash`。

## 3. 工作区与 ROS 包

| 工作区 | ROS 包 | 职责 |
|---|---|---|
| `common` | `wit_description_ros` | 安装顶层 `WIT_description` 的规范 URDF/Mesh |
| `common` | `wit_runtime_ros2_control` | 通过本机 `WIT_RPC/1` 连接唯一硬件所有者 `witd` |
| Panthera-HT | `panthera_interfaces` | 消息和服务定义 |
| Panthera-HT | `panthera_moveit_config` | URDF/SRDF、控制器、MoveIt、RViz 和 launch |
| Panthera-HT | `panthera_moveit_commander` | C++ 规划、绘图、轨迹和状态示例 |
| 达妙 | `rebotarm_msgs` | 消息、服务和动作定义 |
| 达妙 | `rebotarm_bringup` | 纯模型显示入口 |
| 达妙 | `rebotarm_moveit_config` | Mock/runtime ros2_control 和 MoveIt 配置 |
| 达妙 | `rebotarm_moveit_demos` | Python MoveIt 示例 |

`panthera_moveit_commander` 的独立可执行示例使用两位数字前缀：
`01_status_...`–`03_status_...` 只查看或记录状态，`04_run_...`–`17_run_...`
会规划、执行或回放运动。`example_support.cpp`、`shape_drawing.cpp` 等共享实现
不是独立脚本，因此不加编号。完整清单见 [ROS2 示例程序运行与验证](EXAMPLES_ZH.md)。

## 4. 四个入口

两个产品登记了相同的入口名称：

| 入口 | 实际 launch | 功能 |
|---|---|---|
| `display` | 产品显示 launch | `robot_state_publisher`、关节滑块和 RViz；不启动 MoveIt |
| `fake` | `demo.launch.py` | MockSystem、控制器、MoveIt、RViz |
| `moveit` | 同一个 `demo.launch.py` | 当前是 `fake` 的别名，行为完全相同 |
| `runtime` | `witd_moveit.launch.py` | MoveIt、ros2_control 和 `WIT_RPC/1` 真机桥接 |

### 4.1 Mock 链路

```text
RViz/示例 → MoveIt move_group → FollowJointTrajectory
          → ros2_control 控制器 → MockSystem
          → /joint_states → robot_state_publisher/RViz
```

这条链路只验证描述、运动学、碰撞、规划和轨迹接口，没有物理动力学和接触。

### 4.2 真机链路

```text
RViz/示例 → MoveIt → 轨迹控制器
          → wit_runtime_ros2_control/RuntimeSystem
          → localhost TCP WIT_RPC/1
          → WIT_runtime/witd → USB/CAN → 电机
```

ROS2 插件只导出位置命令以及位置/速度/可选力矩状态；它不会绕过 `witd` 直接控制硬件。
插件断开或停用时发送 `EXIT disable`，不会自动推断为回零。

## 5. 当前实现限制

- 当前没有 `mujoco` 入口，也没有 `wit_mujoco_ros2_control` 包。MuJoCo 与 ROS2 是独立后端。
- `fake` 和 `moveit` 目前都是 `demo.launch.py`，不是两种硬件模式。
- 公共 `RuntimeSystem` 接受 1～7 个配置关节。每个关节通过 ros2_control 参数声明
  `motor_id`、`position_scale`、`position_offset` 和电机速度上限；不再写死厂商夹爪名称。
  Panthera 的 J7 电机角度通过 `position_scale=0.02` 映射成单指米制开度。
- 力矩/重力/阻抗示例只在位置接口上保持并计算观测量，不等于真实 effort/MIT 控制。

## 6. 资产边界

规范机器人几何和惯性来自 `WIT_description`。产品工作区只保存 ROS2/MoveIt 所需的薄 Xacro、SRDF、
控制器和 RViz 配置；`build/`、`install/`、`log/` 都是可重新生成的构建产物，不是源码。

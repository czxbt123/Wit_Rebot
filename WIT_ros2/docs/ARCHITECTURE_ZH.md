# WIT_ros2 架构说明

## 1. 模块定位

`WIT_ros2` 管理 ROS2 Humble、MoveIt 2、ros2_control 工作区和示例程序。它包含两个产品
工作区以及一个跨产品公共工作区，不保存 MuJoCo/Isaac Sim 模型，也不直接访问串口或 CAN。

## 2. 顶层管理层

```text
WIT_ros2/
├── config/Wit_Rebot_{HT,DM}.yaml # 产品、ROS 包和 launch 入口登记
├── wit_ros2/
│   ├── registry.py          # 发现 package.xml 并校验登记关系
│   └── cli.py               # list/validate/build/test/run
├── workspaces/common/       # 公共描述、Humble 兼容和真机 runtime 适配
├── workspaces/Wit_Rebot_HT/
├── workspaces/Wit_Rebot_DM/
└── tests/                   # 目录边界、CLI、注册和硬件边界测试
```

Gazebo 的 ROS 包源码位于顶层 `WIT_gazebo/ros2_ws`，由本管理器登记为共享
`simulation` overlay。CLI 构建产品时按 `common -> simulation -> product` 的顺序构建；
运行时加载三层 `install/setup.bash`。

## 3. 工作区与 ROS 包

| 工作区 | ROS 包 | 职责 |
|---|---|---|
| `common` | `wit_description_ros` | 安装顶层 `WIT_description` 的规范 URDF/Mesh |
| `common` | `wit_moveit_humble_compat` | 只隔离 Humble `move_group` 的已知退出析构缺陷 |
| `common` | `wit_runtime_ros2_control` | 通过本机 `WIT_RPC/1` 连接唯一硬件所有者 `witd` |
| Wit_Rebot_HT | `wit_rebot_ht_interfaces` | 消息和服务定义 |
| Wit_Rebot_HT | `wit_rebot_ht_moveit_config` | URDF/SRDF、控制器、MoveIt、RViz 和 launch |
| Wit_Rebot_HT | `wit_rebot_ht_moveit_commander` | C++ 规划、绘图和抓取应用 Demo |
| 达妙 | `rebotarm_msgs` | 消息、服务和动作定义 |
| 达妙 | `rebotarm_bringup` | 纯模型显示入口 |
| 达妙 | `rebotarm_moveit_config` | Mock/runtime ros2_control 和 MoveIt 配置 |

`wit_rebot_ht_moveit_commander` 安装 HT 的笛卡尔正弦、画爱心和画文字程序。
通用调试入口读取活动产品配置，DM 和 HT 共用。完整清单见 [ROS2 应用 Demo](EXAMPLES_ZH.md)。

HT 绘图由 `WIT_tasks/drawing` 生成二维笔画、画布方向和轨迹时间倍率，并统计轮廓误差。
`WIT_commissioning` 解析绘图配置和模式，HT commander 构建 MoveIt 客户端，负责规划、预演、执行和订阅关节反馈。
默认预演只发布标记和规划轨迹。执行前绑定控制组件，确认后再次核对。
`--sim` 接受 Mock 或 `WitRebotHTSimulationSystem`，`--real` 使用 `WitRebotHTRuntimeSystem`。
影子模式沿用实机身份。HT 公共桥接在连接或重连时通过 `HELLO` 核对运行端，禁止把纯仿真请求交给实机。

## 4. 四个入口

两个产品共用以下基本入口：

| 入口 | 实际 launch | 功能 |
|---|---|---|
| `display` | 产品显示 launch | `robot_state_publisher`、关节滑块和 RViz；不启动 MoveIt |
| `fake` | `demo.launch.py` | MockSystem、控制器、MoveIt、RViz |
| `moveit` | 同一个 `demo.launch.py` | 当前是 `fake` 的别名，行为完全相同 |
| `runtime` | `witd_moveit.launch.py` | MoveIt、ros2_control 和 `WIT_RPC/1` 真机桥接 |
| `gazebo` | `wit_rebot_ht_moveit_config/gazebo_moveit.launch.py` | Gazebo、仿真电机桥、`witd` 和 MoveIt |
| `mujoco` | `mujoco_moveit.launch.py` | MuJoCo、`witd`、ros2_control和MoveIt |
| `isaac` | `isaac_moveit.launch.py` | Isaac PhysX、`witd`、ros2_control和MoveIt |
| `mujoco_twin` | `mujoco_twin.launch.py` | 实机主反馈与同命令MuJoCo影子对照 |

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
插件只把 J1～J6 轨迹作为原子整臂命令交给 runtime；POS_VEL 重力前馈、连续误差修正和
目标切换过渡继续由 `WIT_control/WIT_runtime` 的产品配置执行。

HT 的运动控制权由 `RuntimeSystem` 通过同一条 RPC 连接获取并持有。Demo 12、13 把 `home`
作为 MoveIt 计划的最后一段，确认回零反馈后依次停用 `arm_controller` 和硬件组件。
插件的 `on_deactivate` 发送 `EXIT disable`，会直接失能。关闭连接、终止进程均不请求回零。
控制连接意外断开时，`witd` 尝试进入保护持位，条件不满足时可能失能。
绘图中断时保留原会话，新 Demo 会拒绝接管已激活的组件。详见[中断处理](EXAMPLES_ZH.md#ht-drawing-recovery)。

MoveIt 2 是通用运动规划层，属于 `WIT_ros2`，不能放入相机驱动目录。`WIT_vision` 可以把
感知结果转换为目标位姿并调用 MoveIt 2，但相机、YOLO、GraspNet 都不能持有 MoveIt 配置、
控制参数或真实电机设备。

HT 与 DM 的 MoveIt 配置包都依赖 `moveit_kinematics`。各自的 `config/kinematics.yaml`
为 `arm` 组指定官方 `kdl_kinematics_plugin/KDLKinematicsPlugin`，求解完整位姿。
原有 `wit_pinocchio_moveit_plugin` 源码保留，`COLCON_IGNORE` 将其排除在默认构建之外。

### 4.3 Commissioning 与 MoveIt 的当前边界

两条路径共用产品模型和 TCP 定义，求解器、初值和约束可能不同。对比时应同时核对末端位姿和关节路径。

| 对比项 | `02_Wit_rebot_kinematics.py` | ROS2 / MoveIt |
|---|---|---|
| 定位 | 调试、标定、人工控制 | 应用规划和机器人系统集成 |
| FK/IK | 顶层 `WIT_pinocchio` | MoveIt 机器人模型与官方 KDL 插件 |
| 模型末端 | `tcp_link` | `tcp_link` |
| 目标输入 | 终端交互输入任意关节或TCP目标 | RViz可设任意目标；当前应用Demo保留预设任务 |
| MoveJ | runtime 的 Ruckig及产品控制参数 | MoveIt关节规划后交给同一runtime |
| MoveL | 连续 Pinocchio IK 的 TCP 直线路径 | `computeCartesianPath` 等接口调用 KDL 求逆解 |
| Jog | commissioning内交互执行 | 暂不复制；需要时由上层接MoveIt Servo |
| POS_VEL | 直接启动现有`witd`任务 | `ros2_control -> WIT_RPC -> witd`，使用同一profile |
| MIT | 直接启动现有`witd`任务 | ROS launch复用同一commissioning任务，不在MoveIt重写MIT |
| 碰撞检查 | 无，面向受控调试现场 | MoveIt规划场景、自碰撞和环境碰撞 |
| 可视化 | MeshCat | RViz |
| 硬件所有权 | `witd` | `witd` |
| 产品参数 | `configs/active.yaml` | 同一active profile；产品不一致时启动前拒绝运行 |

因此不应为了让两列看起来完全一样而在commissioning复制碰撞规划，或在ROS2复制MIT、
重力和轨迹控制器。后续统一的是用户命令入口，底层实现仍按上述职责分层。

### 4.4 统一仿真链路

```text
MoveIt / ROS2 Demo -> wit_runtime_ros2_control -> WIT_RPC -> witd
                                                       -> WIT_SIMULATOR/1
                                                       -> MuJoCo/Gazebo/Isaac
```

Gazebo 内部的 controller manager、机器人描述和关节状态都放在
`/gazebo_backend` 命名空间。HT runtime 的 `/joint_states` 由只读节点 `witd_joint_state_publisher` 发布。
因此切换真实硬件、MuJoCo、Gazebo 或 Isaac 时，上层 MoveIt 和 Demo 不需要改变控制接口。

三种物理后端都由只读 `simulator_state_publisher` 建立第二条遥测连接，统一发布
`/wit/simulation/joint_states`、`/wit/simulation/position_error`与`/diagnostics`。它不持有
控制租约，也不能发送电机命令。影子联调时，`/joint_states`来自实机，仿真故障只会让
诊断降级，不会替换实机反馈或安全判断。

## 5. 当前实现限制

- MuJoCo 和 Isaac 不复制 ROS 包；它们与 Gazebo 一样通过 `witd` 的统一仿真电机接口接入。
- `fake` 和 `moveit` 目前都是 `demo.launch.py`，不是两种硬件模式。
- 公共 `RuntimeSystem` 接受 1～7 个配置关节。每个关节通过 ros2_control 参数声明
  `motor_id`、`position_scale`、`position_offset` 和电机速度上限；不再写死厂商夹爪名称。
  Panthera 的 J7 电机角度通过 `position_scale=0.02` 映射成单指米制开度。
- 重力、摩擦和阻抗控制任务必须由 `WIT_control/WIT_runtime` 提供，不能作为 MoveIt Demo
  在 ROS2 中重复实现。ROS2 后续只负责选择 runtime 控制任务和显示状态。
- Humble 2.5.x 的 `move_group` 在 `rclcpp` 关闭后析构 CallbackGroup 时可能段错误；
  `wit_moveit_humble_compat` 只处理规划进程的退出问题，不改变控制器或实机的退出行为。

## 6. 资产边界

规范机器人几何和惯性来自 `WIT_description`。产品工作区只保存 ROS2/MoveIt 所需的薄 Xacro、SRDF、
控制器和 RViz 配置；`build/`、`install/`、`log/` 都是可重新生成的构建产物，不是源码。

Panthera 的物理 link 均使用规范 collision 几何；`tcp_link` 是固定在真实指尖中心的坐标帧，
不重复添加实体。为了在 RViz 同时显示同一零件的黑色和银色子 mesh，launch 会生成若干固定的
`__wit_rebot_ht_silver_visual` 子 link。它们只承载额外 visual，MoveIt 关于这些子 link 无 collision
的提示不表示父物理 link 缺少碰撞模型。

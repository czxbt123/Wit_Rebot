# WIT ROS2

本目录管理同一套 **WIT reBot 机械臂平台** 的 ROS 2 适配。`Wit_Rebot_DM` 与
`Wit_Rebot_HT` 只区分产品配置和 runtime 后端；ROS 2 不加载厂商 SDK、不打开
串口/CAN，真机统一由 `WIT_runtime/witd` 拥有。

产品专用消息、MoveIt和显示包放在`workspaces/Wit_Rebot_HT/src/` 或 `workspaces/Wit_Rebot_DM/src/`；共享描述安装器和`witd`桥接放在`workspaces/common/src/`。不要提交`build/`、`install/`、`log/`、厂商SDK或嵌套`.git/`。

| 产品标识 | 机械臂平台 | 电机版本 | 工作区 | ROS包数 |
|---|---|---|---|---:|
| `wit_rebot_ht_v1` | Wit_Rebot_HT | 高擎电机 | `workspaces/Wit_Rebot_HT/` | 3 |
| `dm_rebot_v1` | ReBot机械臂 | 达妙电机 | `workspaces/Wit_Rebot_DM/` | 3 |

公共工作区包含四个薄适配包：

- `wit_description_ros`：从顶层`WIT_description`安装唯一模型资产；
- `wit_moveit_humble_compat`：隔离Humble `move_group`的已知退出析构缺陷；
- `wit_pinocchio_moveit_plugin`：把MoveIt运动学接口转给顶层唯一的`WIT_pinocchio`实现；
- `wit_runtime_ros2_control`：把`ros2_control`位置接口适配到本机`WIT_RPC/1`。

## 统一命令

在仓库根目录执行。型号只读取顶层 `configs/active.yaml`，无需再传
`--product`，也不需要手动加载 ROS 或工作区环境：

```bash
python WIT_ros2/run.py doctor
python WIT_ros2/run.py validate
python WIT_ros2/run.py build
python WIT_ros2/run.py display
python WIT_ros2/run.py moveit
python WIT_ros2/run.py runtime
python WIT_ros2/run.py gravity
python WIT_ros2/run.py mit
python WIT_ros2/run.py posvel
python WIT_ros2/run.py mujoco
python WIT_ros2/run.py gazebo
python WIT_ros2/run.py isaac
python WIT_ros2/run.py mujoco-twin
python WIT_ros2/run.py demo --list
```

`mujoco`、`gazebo`和`isaac`均走同一条
`MoveIt -> ros2_control -> WIT_RPC/1 -> witd -> WIT_SIMULATOR/1` 链路，切换物理引擎
不改变上层控制接口。加 `--headless` 可关闭仿真窗口与 RViz。`mujoco-twin` 是实机影子
联调入口：真实反馈仍负责控制和安全，MuJoCo只接收同一电机命令；该命令会使能真实机械臂。

仿真启动后，除标准 `/joint_states` 外还发布：

- `/wit/simulation/joint_states`：物理引擎测得的关节状态；
- `/wit/simulation/position_error`：仿真减主反馈的 J1～J6 位置误差；
- `/diagnostics`：后端连接状态、位置误差 RMS 和最大值。

在独立终端执行 `python WIT_ros2/run.py monitor` 可查看实时电机反馈。
HT 供电后可从失能状态直接开始监测，随后自动跟随 ROS2 或 Python 启动的控制会话。

通用调试入口位于 `WIT_commissioning/demos/`，两种机器人共用。同目录下的
`WIT_commissioning/demos/Wit_Rebot_HT/` 提供 HT 的 MoveIt 应用示例。MoveIt 启动后，从另一终端运行
`python WIT_ros2/run.py demo 10_Wit_rebot_cartesian_sine`。

`run.py` 会自动使用仓库的 `wit-rebot` Python 环境，并在子进程内部依次加载
`/opt/ros/humble/setup.bash`、公共安装空间和活动产品安装空间。环境仅属于启动的
ROS进程，不污染当前终端。

直接调试重力补偿或运动学时不需要ROS，可继续运行：

```bash
python WIT_commissioning/demos/01_Wit_rebot_gravity_compensation.py
python WIT_commissioning/demos/02_Wit_rebot_kinematics.py
```

活动工作区不包含真机SDK，因此构建ROS2不会引入串口或CAN依赖。

只有开发ROS包或排查环境时，才需要手动 `source` 后使用原生 `ros2` 命令。它不是
日常启动步骤。

底层管理CLI仍保留显式产品参数，供CI和开发者使用：

```bash
PYTHONPATH="$PWD/WIT_ros2" python3 -m wit_ros2 list
PYTHONPATH="$PWD/WIT_ros2" python3 -m wit_ros2 validate --product all
```

MoveIt不直接依赖任何物理引擎。Mock、真机、MuJoCo、Gazebo和Isaac都通过对应薄适配
接入`witd`；MuJoCo模型、动作与仿真循环仍由顶层`WIT_mujoco`独立维护。

## 重力补偿与MIT运动学

ROS2不保存第二份重力公式、MIT增益或FK/IK实现。下面的入口直接启动已经
调试过的`WIT_commissioning`适配器，实时控制仍由同一个C++ `witd`完成：

```bash
python WIT_ros2/run.py gravity
python WIT_ros2/run.py gravity free
python WIT_ros2/run.py gravity damped
python WIT_ros2/run.py gravity velocity_lock
python WIT_ros2/run.py mit
python WIT_ros2/run.py posvel
```

这些真机任务与`runtime` MoveIt入口互斥：启动重力补偿或MIT前，先关闭
`witd --serve`、`ros2_control_node`和旧的真机控制终端。退出时仍执行现有
安全回零策略；不要在机械臂悬空运动过程中直接杀死`witd`。

运动学有两个调用入口，但只有一份算法实现：

- commissioning/MIT/重力动力学直接调用顶层`WIT_pinocchio`模型；
- MoveIt规划经公共的`wit_pinocchio_moveit_plugin`薄适配层调用同一模型，MoveIt只负责碰撞检查与规划。

两条入口共用同一URDF、`tcp_link`、Pinocchio IK算法和默认求解参数；调用方传入的种子或
MoveIt碰撞约束不同时，同一末端目标仍可能得到不同但都有效的关节解。

连接真机时先单独启动 `witd --serve`，再运行 `runtime` 入口。正常退出由 ROS2 请求受控回零。命令超时或 RPC 意外断开时，电机反馈有效的整机 POS_VEL 会话进入 `protective_hold`，保持使能并等待显式回零或失能指令。

详细说明：

- [公开教程快速入门](../docs/WIT_REBOT_HT_QUICKSTART_TUTORIAL_ZH.md)
- [目录规范](docs/ARCHITECTURE_ZH.md)
- [构建与运行](docs/BUILD_AND_RUN_ZH.md)
- [示例程序运行、输入与验证](docs/EXAMPLES_ZH.md)
- [分层测试矩阵与当前覆盖范围](docs/TEST_MATRIX_ZH.md)

MuJoCo模型、动作测试和仿真循环由顶层 `WIT_mujoco` 管理，本目录不再保存MuJoCo模型或仿真包。Gazebo后端也不属于本目录。

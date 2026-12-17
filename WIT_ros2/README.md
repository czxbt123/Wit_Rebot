# WIT ROS2

HT 的[画爱心、写字和画 SVG 标志](docs/EXAMPLES_ZH.md)默认仅预演。更新后请重新构建公共桥接和 HT 工作区，重启 MoveIt 后再使用 `--sim` 或 `--real`。

从仓库根目录运行 `./Wit_Rebot_setup.sh ros2`，可加 `--check` 仅检查环境。参见[修改记录](CHANGELOG.md)。

本目录管理同一套 **WIT reBot 机械臂平台** 的 ROS 2 适配。`Wit_Rebot_DM` 与
`Wit_Rebot_HT` 只区分产品配置和 runtime 后端；ROS 2 不加载厂商 SDK、不打开
串口/CAN，真机统一由 `WIT_runtime/witd` 拥有。

产品专用消息、MoveIt和显示包放在`workspaces/Wit_Rebot_HT/src/` 或 `workspaces/Wit_Rebot_DM/src/`；共享描述安装器和`witd`桥接放在`workspaces/common/src/`。不要提交`build/`、`install/`、`log/`、厂商SDK或嵌套`.git/`。

| 产品标识 | 机械臂平台 | 电机版本 | 工作区 | ROS包数 |
|---|---|---|---|---:|
| `wit_rebot_ht_v1` | Wit_Rebot_HT | 高擎电机 | `workspaces/Wit_Rebot_HT/` | 3 |
| `dm_rebot_v1` | ReBot机械臂 | 达妙电机 | `workspaces/Wit_Rebot_DM/` | 3 |

公共工作区默认构建三个适配包。

- `wit_description_ros`：从顶层`WIT_description`安装唯一模型资产；
- `wit_moveit_humble_compat`：隔离Humble `move_group`的已知退出析构缺陷；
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

这些真机任务与 `runtime` MoveIt 入口互斥。切换前，先在原会话完成回零，确认机械臂有可靠支撑且已失能，
再退出原控制终端和服务。若绘图中断，先按[绘图中断处理](docs/EXAMPLES_ZH.md#ht-drawing-recovery)核对状态。

## 运动学求解器

HT 和 DM 的 MoveIt `arm` 组都使用官方 `moveit_kinematics` 包中的 KDL 插件。
两套配置均对 `base_link` 到 `tcp_link` 的位置和姿态求解，默认搜索超时为 0.05 秒。
原生控制台、重力补偿和视觉抓取预检继续使用 Pinocchio。相同末端位姿可能对应不同关节解。

升级后运行 `python WIT_ros2/run.py build`，再重新启动 MoveIt。启动后在已加载 ROS 环境的终端执行
`ros2 param get /move_group robot_description_kinematics.arm.kinematics_solver`，
应返回 `kdl_kinematics_plugin/KDLKinematicsPlugin`。

## HT 实机退出

先启动 `witd --serve`，再运行 `runtime`。Demo 12、13 正常执行时会规划回零，核验六轴反馈后才停用硬件。
**Ctrl+C 不保证回零，手动停用硬件会直接失能。** 若绘图中断后组件仍为 `active`，保留原服务，不要重启或接管。
命令超时或控制连接断开时，整机 POS_VEL 会话仅在反馈等条件满足时才可能进入 `protective_hold`。
请按[原会话恢复流程](docs/EXAMPLES_ZH.md#ht-drawing-recovery)操作。

详细说明：

- [公开教程快速入门](../docs/WIT_REBOT_HT_QUICKSTART_TUTORIAL_ZH.md)
- [目录规范](docs/ARCHITECTURE_ZH.md)
- [构建与运行](docs/BUILD_AND_RUN_ZH.md)
- [示例程序运行、输入与验证](docs/EXAMPLES_ZH.md)
- [分层测试矩阵与当前覆盖范围](docs/TEST_MATRIX_ZH.md)

MuJoCo模型、动作测试和仿真循环由顶层 `WIT_mujoco` 管理，本目录不再保存MuJoCo模型或仿真包。Gazebo后端也不属于本目录。

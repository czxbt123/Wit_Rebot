# Wit_Rebot_HT 快速入门与教程编写基线

> 适用版本：含根目录统一安装脚本的完整发行包
> 推荐系统：Ubuntu 22.04、ROS 2 Humble
> 默认产品：`WIT_REBOT_HT_V1`

本文是公开教程的统一技术基线。日常使用只从仓库根目录执行命令，不需要手工
`source` 多个工作区，也不要直接运行 `build/` 中的临时文件。

## 1. 架构和安全边界

```text
MoveIt / Demo / Web / Vision
              │
       ROS 2 / WIT_RPC/1
              │
     witd（唯一硬件所有者）
       ┌──────┴────────┐
   真实电机       WIT_SIMULATOR/1
                 ├─ MuJoCo
                 ├─ Gazebo
                 └─ Isaac Sim
```

- ROS 2、视觉、仿真和应用层不能直接打开串口或 CAN。
- 实机运行前清空机械臂工作区，准备急停，并先托住机械臂。
- `mujoco-twin` 会使能真实机械臂；它不是纯仿真命令。
- 正常退出会请求受控回零。不要在机械臂悬空时直接杀死 `witd` 或切断控制进程。

## 2. 获取代码和环境检查

按[获取完整源码](WIT_REBOT_HT_GETTING_STARTED_ZH.md#4-获取代码)进入项目根目录。
只用上位机时按该文档安装 Web，无需安装 ROS 2。要用 ROS 2 和 MoveIt 时执行以下命令。

```bash
./Wit_Rebot_setup.sh ros2
./Wit_Rebot_setup.sh --check ros2
python3 WIT_ros2/run.py doctor --target ros2
```

如果还要联调仿真，可用下表任意一行替换第一条安装命令。系统会合并重复依赖。
Isaac Sim 需要额外的驱动和许可，详见 [Isaac Sim 说明](../WIT_isaac_sim/docs/RUN_ZH.md)。

| 联调对象 | 安装命令 | 对应检查 |
|---|---|---|
| MuJoCo | `./Wit_Rebot_setup.sh ros2 mujoco` | `python3 WIT_ros2/run.py doctor --target mujoco` |
| Gazebo | `./Wit_Rebot_setup.sh gazebo` | `python3 WIT_ros2/run.py doctor --target gazebo` |
| Isaac Sim | `./Wit_Rebot_setup.sh ros2 isaac` | `python3 WIT_ros2/run.py doctor --target isaac` |

默认的 `doctor` 会核对所有后端。按需安装时使用 `--target`，便于区分缺失的可选模块。

## 3. 构建和校验

```bash
python3 WIT_ros2/run.py validate
python3 WIT_ros2/run.py build
python3 WIT_ros2/run.py test
```

底层 C++ 的构建方法见 `docs/BUILD_CPP_ZH.md`。ROS 2 命令会在子进程中自动加载
Humble、公共工作区、仿真工作区和 HT 产品工作区。

## 4. 仿真快速启动

三个后端向上层提供相同的 ROS 2 控制接口：

```bash
python3 WIT_ros2/run.py mujoco
python3 WIT_ros2/run.py gazebo
python3 WIT_ros2/run.py isaac
```

服务器测试可添加 `--headless`。启动后可在另一终端检查：

```bash
source /opt/ros/humble/setup.bash
ros2 topic echo /joint_states --once
ros2 topic echo /diagnostics --once
ros2 action list
```

仿真诊断话题：

| 名称 | 类型/作用 |
|---|---|
| `/joint_states` | 上层使用的统一关节反馈 |
| `/wit/simulation/joint_states` | 物理引擎原始关节反馈 |
| `/wit/simulation/position_error` | 仿真反馈减主反馈的位置误差 |
| `/diagnostics` | 后端连接、RMS 和最大位置误差 |

## 5. ROS 2 稳定接口（V1）

公开教程应优先使用标准 ROS 2 接口：

| 接口 | 类型 | 状态 |
|---|---|---|
| `/joint_states` | `sensor_msgs/msg/JointState` | 稳定 |
| `/arm_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` | 稳定 |
| `/gripper_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` | 稳定 |
| MoveIt `move_group` | 标准 MoveIt action/service | 稳定 |
| `wit_rebot_ht_interfaces` | 自定义 msg/srv 定义 | 预留，当前无服务节点 |

`gravity`、`mit`、`posvel` 当前是经过安全检查的启动入口，不应在教程中描述成
尚不存在的通用 ROS service。

## 6. MoveIt 和 Demo

```bash
python3 WIT_ros2/run.py moveit
```

在另一个终端查看和运行已登记 Demo：

```bash
python3 WIT_ros2/run.py demo --list
python3 WIT_ros2/run.py demo 10_Wit_rebot_cartesian_sine
```

HT 抓取、标定和绘图示例位于
`WIT_commissioning/demos/Wit_Rebot_HT/`。教程只能引用 `demo --list` 中已经登记并
通过验证的入口。

MoveIt 当前没有启用 3D OctoMap 传感器插件，规划碰撞检查基于机器人模型和已加入
规划场景的物体；不要把它描述为已接入实时深度避障。部分纯视觉 Mesh 被拆成固定
子链接，因此 MoveIt 可能提示该视觉链接没有 collision geometry，这是已知提示，
不代表电机控制失败。

## 7. 实机启动

先做只读状态检查：

```bash
python3 WIT_ros2/run.py monitor
```

常用实机入口：

```bash
python3 WIT_ros2/run.py gravity damped
python3 WIT_ros2/run.py posvel
python3 WIT_ros2/run.py mit
python3 WIT_ros2/run.py runtime
```

同一产品一次只允许一个前台控制任务。出现“已有启动实例”或端口占用时，应正常
退出旧会话，不要并行启动第二个 `witd`。

## 8. 配置、零位和设备差异

| 配置 | 作用 |
|---|---|
| `configs/active.yaml` | 选择当前产品、标定、控制器和部署配置 |
| `configs/robots/Wit_Rebot_HT_v1.yaml` | 产品结构、电机和限位事实 |
| `configs/calibrations/Wit_Rebot_HT_arm.yaml` | 当前机械臂实例零位与方向 |
| `configs/controllers/Wit_Rebot_HT/` | MIT、POS_VEL、重力和安全参数 |
| `configs/deployments/Wit_Rebot_HT_linux.yaml` | 串口、频率和本机部署参数 |

不同机械臂实例的零位、相机手眼结果和串口设置不能直接当作产品默认值。公开仓库的
配置是参考基线；教程必须要求用户在实机运动前确认零位、方向、限位和负载。
本机私有配置可放在被 Git 忽略的 `configs/local/` 中，稳定后再明确选择是否合并。

## 9. 常见故障

| 现象 | 处理 |
|---|---|
| `ModuleNotFoundError: mujoco` | 先安装 `./Wit_Rebot_setup.sh ros2 mujoco`，再运行 `python3 WIT_ros2/run.py mujoco` |
| 缺少 ROS 包 | 运行安装脚本，再执行 `doctor` 和 `build` |
| Orbbec SDK 子模块缺失 | 运行 `git submodule update --init --recursive` |
| 8765/9765/9766/9767 被占用 | 正常关闭旧进程，重新运行 `doctor` |
| Gazebo/Isaac 有画面但 MoveIt 不动 | 查看 `/diagnostics` 和控制器 action 是否存在 |
| 真机启动后立即退出 | 检查电源、串口权限、活动产品和 `witd` 日志 |
| 退出时机械臂下坠 | 不要强杀进程；使用正常退出，让 runtime 完成受控回零 |

## 10. 发布前验收

发布教程或打标签前至少执行：

```bash
python3 WIT_ros2/run.py doctor
python3 WIT_ros2/run.py validate
python3 WIT_ros2/run.py test
git diff --check
```

当前后端的详细实测记录见 `WIT_ros2/docs/TEST_MATRIX_ZH.md`。实机参数和最终相机
支架改变后，应重新进行零位、负载和手眼标定，不能只复用仿真结果。

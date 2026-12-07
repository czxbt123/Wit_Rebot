# ROS2 / MoveIt2 分层测试矩阵

更新日期：2026-12-07。

本矩阵只记录通过统一架构执行的验证：ROS2 负责消息、规划和轨迹适配；
`WIT_core`、`WIT_control`、`WIT_pinocchio`、`WIT_runtime/witd` 仍是硬件、
控制算法、模型与安全策略的唯一实现。已经通过的真机项目不为“凑测试数量”重复运行。

## 已完成

| 层级 | 项目 | 后端 | 结果 |
|---|---|---|---|
| 结构 | ROS2 不含厂商 SDK、串口/CAN 访问和控制公式 | 静态测试 | 通过 |
| 模型 | Wit_Rebot_HT 规范 URDF、mesh、J1～J6、J7 mimic、`tcp_link` | xacro/Pinocchio | 通过 |
| 碰撞 | 实体 link 均有 collision；坐标帧不复制实体 | MoveIt2 | 通过 |
| 碰撞 | 已知有效状态放行；`base_link`/`link3` 自碰撞目标被拒绝（错误码 -27） | MoveIt2 MockSystem | 通过 |
| 规划 | 关节位置/速度、多轴同步、笛卡尔路径、五次插值 | MoveIt2 MockSystem | 通过 |
| 轨迹 | J4 正弦与 TCP 正弦；Ctrl+C 完成当前段后回零 | MoveIt2 MockSystem | 通过 |
| 记录 | 关节状态 CSV 绝对周期采样 | MoveIt2 MockSystem | 49.999 Hz，通过 |
| 回放 | 记录 CSV 回放并自动回零 | MoveIt2 MockSystem | 通过 |
| 夹爪 | 单 J7 action，右指由 URDF `mimic=-1` 得到 | MoveIt2 MockSystem | 开合与 TF 通过 |
| 真机 | home → IK `(0.25,0,0.25,0,0,0)` → home → FK `(30°×6)` → home | witd + ros2_control + MoveIt2 | 通过 |
| 真机 | 上述 IK/FK 两周期重复性与安全退出 | witd + ros2_control + MoveIt2 | 通过；退出后 J1～J7 失能 |
| 真机 | J7 小范围开合、反馈与闭合 | witd + ros2_control action | `0.015 m → 0.014941 m → 0 m`，通过 |
| 仿真 | J1 `0 → 0.05 → 0 rad`、控制器、MoveIt、诊断与安全退出 | MuJoCo + witd + ros2_control | 两次 action 成功；RMS `0.000462 rad` |
| 仿真 | J1 小幅往返、控制器、MoveIt、诊断与安全退出 | Gazebo + witd + ros2_control | 两次 action 成功；RMS `1.26e-12 rad` |
| 仿真 | J1 `0 → 0.05 → 0 rad`、控制器、MoveIt、诊断与安全退出 | Isaac Sim 6.2 + witd + ros2_control | 两次 action 成功；RMS `1.74e-7 rad` |

三套物理引擎统一发布 `/wit/simulation/joint_states`、
`/wit/simulation/position_error` 和 `/diagnostics`。退出顺序固定为控制器停用、
`witd` 回零失能、传输桥停止、物理引擎停止；不会在回零前先切断仿真传输。

2026-12-07 自动回归结果：ROS2 `40 passed`、Gazebo `12 passed`、MuJoCo
`38 passed`、Isaac `20 passed`，ROS colcon 包测试全部通过。

真机已经完成的 IK/FK 不在后续回归中重复；修改运动控制链路、标定或规范模型后才重新执行。

## 尚未接通，而不是由 ROS2 临时实现

| 项目 | 当前边界 | 正确后续工作 |
|---|---|---|
| 重力/带阻尼重力 | 当前由 `witd --gravity-test` 独占运行，service RPC 没有通用 task API | 在 `WIT_runtime` 增加受安全状态机管理的控制任务接口，ROS2 只发送模式/参数 |
| MIT/关节阻抗 | 算法和参数在 `WIT_control`/runtime，ros2_control 当前只导出位置命令 | runtime 提供明确的模式切换与命令契约，不能在 ROS2 复制 PD/重力公式 |
| 视觉抓取 | 感知目标属于 `WIT_vision`，通用规划属于 `WIT_ros2` | vision 输出目标/场景，调用 MoveIt2；MoveIt 配置不得迁入相机目录 |

## 已知外部问题

Ubuntu 22.04 的 MoveIt2 Humble `2.5.10` 在 `move_group` 收到退出信号后，可能在
`MoveItCpp` / `TrajectoryExecutionManager` 析构阶段段错误。该错误发生在 ros2_control
控制器已经停用、硬件 `deactivate/shutdown` 已完成之后，不属于 runtime 运动失败。
真机入口仍必须先执行 `EXIT home`，不能用强制退出掩盖该上游生命周期问题。
对应的 MoveIt 官方记录见
[`moveit2#1597`](https://github.com/moveit/moveit2/issues/1597) 和
[`moveit2#2520`](https://github.com/moveit/moveit2/issues/2520)。

## 回归命令

```bash
cd "$(git rev-parse --show-toplevel)"

# 结构、模型和硬件边界
miniforge3/envs/wit-rebot/bin/python -m pytest -q \
  WIT_ros2/tests WIT_pinocchio/tests/python/test_Wit_Rebot_HT_urdf.py

# 构建 Wit_Rebot_HT ROS2 工作区
source /opt/ros/humble/setup.bash
PYTHONPATH="$PWD/WIT_ros2${PYTHONPATH:+:$PYTHONPATH}" \
  python3 -m wit_ros2 build --product wit_rebot_ht_v1

# MockSystem；不连接真机
./WIT_ros2/scripts/Wit_Rebot_HT.sh moveit
```

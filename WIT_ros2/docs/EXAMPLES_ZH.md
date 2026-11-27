# ROS2 应用 Demo

本目录只记录用户可直接通过 ROS2 运行的 MoveIt 应用 Demo。状态观察、CSV 记录回放、
硬件验收和单项接口测试不作为 Demo 安装。

## 1. 启动 MoveIt 后端

Panthera-HT MockSystem：

```bash
./WIT_ros2/scripts/panthera_ht.sh moveit
```

Panthera-HT 真机应先启动 `witd --serve`，再运行：

```bash
./WIT_ros2/scripts/panthera_ht.sh runtime
```

Demo 与 MoveIt 后端必须在不同终端运行，同一时间不要启动两个运动 Demo。

## 2. Panthera-HT Demo

| 程序 | 功能 |
|---|---|
| `04_run_move_home` | MoveIt 安全回到 `home` |
| `05_run_inverse_kinematics` | 末端小位移、IK、执行并回零 |
| `06_run_joint_position_velocity` | 关节位置运动并回零 |
| `07_run_synchronized_joint_arrival` | 多关节同步到达 |
| `08_run_cartesian_position_velocity` | 笛卡尔小范围位置路径 |
| `09_run_quintic_zero_velocity_interpolation` | 五次零端点速度插值 |
| `10_run_joint_sine_trajectory` | J4 关节正弦轨迹并回零 |
| `11_run_cartesian_sine_trajectory` | 笛卡尔正弦往返轨迹 |
| `13_run_draw_circle` | 在 XY 平面绘制圆 |
| `14_run_draw_heart` | 末端逐笔绘制爱心 |
| `15_run_draw_text` | 输入字母并按有序笔画绘制 |
| `16_run_pick_red_cube` | 规划并执行红色方块抓取 |

通过统一脚本运行：

```bash
./WIT_ros2/scripts/panthera_ht.sh examples
./WIT_ros2/scripts/panthera_ht.sh example 04_run_move_home
./WIT_ros2/scripts/panthera_ht.sh example 05_run_inverse_kinematics
./WIT_ros2/scripts/panthera_ht.sh example 15_run_draw_text --ros-args -p text:=WIT
```

加载 ROS2 和两个工作区后，也可以直接使用标准 ROS2 命令：

```bash
source /opt/ros/humble/setup.bash
source WIT_ros2/workspaces/common/install/setup.bash
source WIT_ros2/workspaces/panthera_ht_rebot_v1/install/setup.bash

ros2 run panthera_moveit_commander 04_run_move_home
ros2 run panthera_moveit_commander 14_run_draw_heart
ros2 run panthera_moveit_commander 15_run_draw_text --ros-args -p text:=WIT
```

## 3. DM / Seeed 官方 MoveIt Demo

DM 工作区只保留 Seeed 官方应用 Demo：

| 程序 | 启动命令 |
|---|---|
| `draw_square` | `ros2 launch rebotarm_moveit_demos draw_square.launch.py` |
| `pick_place` | `ros2 launch rebotarm_moveit_demos pick_place.launch.py` |

运行前先启动 DM 的 MoveIt MockSystem 或 runtime，并加载工作区：

```bash
source /opt/ros/humble/setup.bash
source WIT_ros2/workspaces/common/install/setup.bash
source WIT_ros2/workspaces/dm_rebot_v1/install/setup.bash

ros2 launch rebotarm_moveit_demos draw_square.launch.py
ros2 launch rebotarm_moveit_demos pick_place.launch.py
```

## 4. 安全退出

Panthera Demo 收到第一次 `Ctrl+C` 后会取消可取消的轨迹并尝试回到 `home`。真机由
`WIT_runtime/witd` 持有硬件，ROS2 runtime 退出时调用 `EXIT home`，完成受控回零后再失能。
不要在机械臂运动中直接终止 `witd`，也不要并行运行多个控制入口。

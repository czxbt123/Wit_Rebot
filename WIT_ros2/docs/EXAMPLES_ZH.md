# ROS2 示例程序运行与验证

本文只维护示例程序；构建和后端启动见
[WIT_ros2 构建、启动与验证](BUILD_AND_RUN_ZH.md)。建议首先使用 `moveit`/`fake`
MockSystem 验证，确认后才考虑 Panthera 真机 runtime。

## 1. 示例终端准备

Panthera-HT：

```bash
cd /path/to/WIT_rebot
source /opt/ros/humble/setup.bash
source WIT_ros2/workspaces/common/install/setup.bash
source WIT_ros2/workspaces/panthera_ht_rebot_v1/install/setup.bash
ros2 pkg executables panthera_moveit_commander
```

达妙：

```bash
cd /path/to/WIT_rebot
source /opt/ros/humble/setup.bash
source WIT_ros2/workspaces/common/install/setup.bash
source WIT_ros2/workspaces/dm_rebot_v1/install/setup.bash
ros2 pkg executables rebotarm_moveit_demos
```

运行前确认 MoveIt 后端仍在运行，且控制器为 `active`。

## 2. Panthera-HT 编号示例

所有独立示例按两位数字前缀排序。`status` 表示只查看或记录状态，
`run` 表示会规划、执行或回放机械臂运动。推荐通过统一脚本查看实时清单：

```bash
./WIT_ros2/scripts/panthera_ht.sh examples
```

### 2.1 查看状态脚本

| 编号 | 程序 | 功能 |
|---:|---|---|
| 01 | `01_status_monitor` | 打印六轴位置、速度和力矩状态 |
| 02 | `02_status_forward_kinematics` | 读取当前状态并输出末端 FK |
| 03 | `03_status_record_joint_trajectory` | 记录关节状态到 CSV，不主动执行轨迹 |

### 2.2 运行脚本

| 编号 | 程序 | 功能 |
|---:|---|---|
| 04 | `04_run_move_home` | MoveIt 安全回到 `home` |
| 05 | `05_run_inverse_kinematics` | 末端小位移、IK、执行并回零 |
| 06 | `06_run_joint_position_velocity` | 低速关节位置运动并回零 |
| 07 | `07_run_synchronized_joint_arrival` | 多关节同步到达 |
| 08 | `08_run_cartesian_position_velocity` | 笛卡尔小范围位置路径 |
| 09 | `09_run_quintic_zero_velocity_interpolation` | 五次零端点速度插值 |
| 10 | `10_run_joint_sine_trajectory` | J4 关节正弦轨迹，然后回零 |
| 11 | `11_run_cartesian_sine_trajectory` | MoveIt 笛卡尔空间正弦轨迹 |
| 12 | `12_run_gravity_friction_impedance_observer` | 计算重力、摩擦和 PD 阻抗项 |
| 13 | `13_run_draw_circle` | 在 XY 平面连续绘制圆，支持安全停止回零 |
| 14 | `14_run_draw_heart` | 末端逐笔绘制爱心 |
| 15 | `15_run_draw_text` | 输入字母并按有序笔画绘制 |
| 16 | `16_run_pick_red_cube` | 规划并执行红色方块抓取 |
| 17 | `17_run_replay_joint_trajectory` | 回放 CSV 关节轨迹 |

名称中出现重力、阻抗或力矩，不代表当前位置接口会向硬件发送
effort/MIT 命令。

### 2.3 运行方式

```bash
# 查看状态
./WIT_ros2/scripts/panthera_ht.sh example 01_status_monitor

# 执行回零
./WIT_ros2/scripts/panthera_ht.sh example 04_run_move_home

# 输入字母并绘制
./WIT_ros2/scripts/panthera_ht.sh example 15_run_draw_text
```

`14_run_draw_heart` 和 `15_run_draw_text` 会先在 RViz 显示黄色目标，
再随末端实际运动逐步变蓝。例如切换为水平画布：

```bash
./WIT_ros2/scripts/panthera_ht.sh example 14_run_draw_heart --ros-args \
  -p drawing_plane:=horizontal

# 通用文字入口也可代替原专用 WIT 示例
./WIT_ros2/scripts/panthera_ht.sh example 15_run_draw_text --ros-args -p text:=WIT
```

记录和回放：

```bash
./WIT_ros2/scripts/panthera_ht.sh example 03_status_record_joint_trajectory --ros-args \
  -p duration:=10.0 -p output_path:=/tmp/wit_demo.csv

./WIT_ros2/scripts/panthera_ht.sh example 17_run_replay_joint_trajectory --ros-args \
  -p input_path:=/tmp/wit_demo.csv
```

回放前检查 CSV 来源、关节顺序和运动范围，不要在真机回放未知文件。

## 3. 达妙 MoveIt 示例

| 程序 | 推荐启动方式 | 效果 |
|---|---|---|
| `pick_place` | `ros2 launch rebotarm_moveit_demos pick_place.launch.py` | 规划抓取和放置流程 |
| `draw_square` | `ros2 launch rebotarm_moveit_demos draw_square.launch.py` | 通过角点 IK 绘制矩形 |
| `cartesian_path_test` | `ros2 launch rebotarm_moveit_demos cartesian_path_test.launch.py` | 计算闭合笛卡尔矩形并验收 |
| `cartesian_axis_control` | 对应同名 launch | 分轴笛卡尔控制 |
| `cartesian_orientation_control` | 对应同名 launch | 末端姿态控制 |

笛卡尔测试要求路径 `fraction >= 0.99`，最终位置误差不超过 5 mm、姿态误差不超过 1°；
不完整路径会拒绝执行。详细参数见工作区内
`workspaces/dm_rebot_v1/docs/CARTESIAN_PATH_PHASE1_ZH.md`。

## 4. 执行过程和验收

```text
示例节点 → MoveIt 规划/IK/笛卡尔服务
        → FollowJointTrajectory
        → 当前 ros2_control 后端
        → /joint_states 和执行结果
```

验证命令：

```bash
ros2 control list_controllers
ros2 topic echo /joint_states --once
ros2 action list | grep follow_joint_trajectory
```

验收时同时观察：规划是否成功、控制器是否完成、最终状态是否到达、程序是否按设计回零。
任何运动示例执行期间都不要并行启动第二个控制示例。

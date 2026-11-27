# 达妙 MoveIt 笛卡尔矩形测试

该测试在 ROS2 Humble、MoveIt 2 和 ros2_control MockSystem 中验证闭合笛卡尔路径。它不连接
MuJoCo，也不验证动力学、接触或力矩控制。

## 1. 执行链路

```text
cartesian_path_test.py
  → /plan_kinematic_path、/compute_ik
  → /compute_cartesian_path
  → /execute_trajectory
  → /compute_fk + /joint_states 最终误差检查
  → rebotarm_controller → MockSystem → RViz
```

参数文件是
`src/rebotarm_moveit_demos/config/cartesian_path_test.yaml`。默认规划组为 `arm`，参考坐标系
为 `base_link`，TCP 为 `gripper_tcp`。

## 2. 构建和启动

首次运行先构建：

```bash
cd /path/to/WIT_rebot
source /opt/ros/humble/setup.bash
PYTHONPATH="$PWD/WIT_ros2${PYTHONPATH:+:$PYTHONPATH}" \
python3 -m wit_ros2 build --product dm_rebot_v1
```

终端 1 启动 MoveIt MockSystem：

```bash
cd /path/to/WIT_rebot
source /opt/ros/humble/setup.bash
PYTHONPATH="$PWD/WIT_ros2${PYTHONPATH:+:$PYTHONPATH}" \
python3 -m wit_ros2 run --product dm_rebot_v1 --entrypoint moveit
```

终端 2 运行测试：

```bash
cd /path/to/WIT_rebot
source /opt/ros/humble/setup.bash
source WIT_ros2/workspaces/common/install/setup.bash
source WIT_ros2/workspaces/dm_rebot_v1/install/setup.bash
ros2 launch rebotarm_moveit_demos cartesian_path_test.launch.py
```

## 3. 默认过程

1. 从 `/joint_states` 读取六轴状态并规划到 `start_point`。
2. 对矩形第一个角点求 IK，再通过普通 MoveIt 规划到角点。
3. 以最大 5 mm 的笛卡尔采样步长生成闭合矩形。
4. 路径比例低于 `0.99` 时拒绝执行。
5. 执行完整轨迹后调用 FK 检查最终 TCP。

默认矩形中心为 `[0.28, 0.0, 0.12] m`，宽 40 mm、高 80 mm；速度和加速度缩放均为
`0.1`，碰撞检查开启。

## 4. 验收

成功日志应包含：

```text
Cartesian path fraction=1.0000
final Cartesian error: position=... mm, orientation=... deg
Cartesian rectangle test passed
```

通过条件：

- `fraction >= 0.99`；
- 最终位置误差不超过 5 mm；
- 最终姿态误差不超过 1°；
- 无碰撞、关节越限或空轨迹。

修改参数时一次只改一项。路径不完整时先检查可达性、姿态、奇异位形和碰撞，不要直接关闭
碰撞检查或降低 `minimum_fraction`。

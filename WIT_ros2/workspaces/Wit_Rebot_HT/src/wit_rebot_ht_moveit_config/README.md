# wit_rebot_ht_moveit_config

Wit_Rebot_HT 的 MoveIt 配置包，提供机器人语义描述、运动学、关节限制、控制器映射、RViz 和规划启动文件。

## 重力补偿与MIT入口

公共包`wit_runtime_ros2_control`不重写电机控制。它的
`gravity.launch.py`和`kinematics.launch.py`只启动仓库已有的commissioning
适配器，C++ `witd`仍是唯一硬件所有者：

```bash
ros2 launch wit_runtime_ros2_control gravity.launch.py mode:=damped
ros2 launch wit_runtime_ros2_control kinematics.launch.py mode:=mit
```

从统一脚本启动时会自动设置仓库和Python环境；直接调用`ros2 launch`时可用
`WIT_REBOT_ROOT`和`WIT_PYTHON_EXECUTABLE`显式指定。上述真机任务与MoveIt
真机入口互斥，不能同时占用同一机械臂。

## 使用 MoveIt（RViz GUI 假硬件）

构建工作区后，从仓库根目录启动完整的规划环境：

```bash
source /opt/ros/humble/setup.bash
PYTHONPATH="$PWD/WIT_ros2${PYTHONPATH:+:$PYTHONPATH}" python3 -m wit_ros2 run \
  --product wit_rebot_ht_v1 --entrypoint moveit
```

默认会启动 `move_group`、`robot_state_publisher`、假硬件 `ros2_control_node`、
`joint_state_broadcaster`、`arm_controller`、`gripper_controller` 和带
MotionPlanning 插件的 RViz。RViz 中选择 `arm` 后可以使用 `Plan` 或
`Plan & Execute`；假硬件不连接 `witd`、串口、CAN 或真实电机。

只启动后台规划环境：

```bash
ros2 launch wit_rebot_ht_moveit_config demo.launch.py use_rviz:=false
```

真机入口 `witd_moveit.launch.py` 通过 `wit_runtime_ros2_control` 同时控制机械臂 J1–J6
和夹爪电机 J7。ROS/MoveIt 对外只使用 `L_finger_joint`（米）：`0.0 m` 为闭合、
`0.04 m` 为张开。WIT runtime 的公开命令、限位和反馈也使用同一米制坐标；
只有 runtime 最底层 CAN 适配边界会换算为 J7 电机角：`0.0 rad` 为闭合、
`-5.7 rad` 为张开。`R_finger_joint` 是 URDF mimic 关节，不应再注册独立硬件命令接口。

真机控制器分工如下：

| 控制器 | 关节 | 接口 |
|---|---|---|
| `arm_controller` | `joint1`–`joint6` | `FollowJointTrajectory` |
| `gripper_controller` | `L_finger_joint` | `FollowJointTrajectory` |
| `joint_state_broadcaster` | J1–J6、夹爪 | `/joint_states` |

```text
wit_rebot_ht_moveit_config/
├── config/       # URDF/Xacro、SRDF、运动学和控制器配置
├── launch/       # MoveIt、RViz 和仿真规划启动文件
├── robot_param/  # 机器人参数 YAML
└── .setup_assistant
```

构建：

```bash
colcon build --packages-select wit_rebot_ht_moveit_config
```

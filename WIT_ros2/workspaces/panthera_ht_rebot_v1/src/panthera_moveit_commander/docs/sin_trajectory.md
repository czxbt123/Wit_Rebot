# `10_run_joint_sine_trajectory` 示例

当前正弦关节示例的源码入口为
`examples/10_run_joint_sine_trajectory.cpp`，具体实现复用 `examples/example_support.cpp`。
旧名称 `sin_trajectory_control` 已不存在。

先启动 Panthera-HT MoveIt MockSystem，再在第二个终端加载环境：

```bash
cd /path/to/WIT_rebot
source /opt/ros/humble/setup.bash
source WIT_ros2/workspaces/common/install/setup.bash
source WIT_ros2/workspaces/panthera_ht_rebot_v1/install/setup.bash
ros2 run panthera_moveit_commander 10_run_joint_sine_trajectory
```

实际动作由当前源码固定为：J4 围绕当前位置执行振幅 `0.20 rad`、总时长 6 秒的一周期
正弦轨迹，随后以低速返回 MoveIt `home`。程序通过标准轨迹位置接口执行，不是 500 Hz
原始电机力矩控制，也不读取旧的 `Follower_absolute.yaml`。

运行前确认 `arm_controller` 为 `active`。运行中观察 J4 平滑往返，结束后检查机械臂回到
`home`；按 `Ctrl+C` 时等待示例完成取消和安全回零流程。

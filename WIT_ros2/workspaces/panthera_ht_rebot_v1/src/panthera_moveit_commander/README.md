# panthera_moveit_commander

Panthera-HT 的 MoveIt 控制示例包，包含关节/笛卡尔运动、夹爪控制、圆轨迹和正弦轨迹程序。

## 构建

```bash
colcon build --packages-select panthera_moveit_commander \
  --symlink-install \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
```

## 运行

先启动 MoveIt：

```bash
ros2 launch panthera_bringup hardware_moveit_rviz.launch.py
```

再运行示例，例如：

```bash
ros2 run panthera_moveit_commander 04_run_move_home
ros2 run panthera_moveit_commander 13_run_draw_circle
```

`examples/` 保存 17 个去重后的轨迹和状态示例，`docs/` 保存专项说明。旧手动测试、模板和
指向它们的 launch 已删除，避免形成第二套重复运行入口。

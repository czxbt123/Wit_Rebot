# wit_rebot_ht_moveit_commander

Wit_Rebot_HT 的 MoveIt 示例包，提供笛卡尔正弦、画爱心和画文字。
源码位于仓库根目录下的 `WIT_commissioning/demos/Wit_Rebot_HT/src/`。

## 构建

```bash
colcon build --packages-select wit_rebot_ht_moveit_commander \
  --symlink-install \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
```

## 运行

从仓库根目录启动 MoveIt 仿真：

```bash
python WIT_ros2/run.py moveit
```

从另一个终端运行示例：

```bash
python WIT_ros2/run.py demo 10_Wit_rebot_cartesian_sine
python WIT_ros2/run.py demo 12_Wit_rebot_draw_heart
python WIT_ros2/run.py demo 13_Wit_rebot_draw_text --ros-args -p text:=WIT
```

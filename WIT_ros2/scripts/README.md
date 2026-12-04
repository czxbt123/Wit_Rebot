# Panthera-HT ROS2 兼容脚本

新的日常统一入口是：

```bash
python WIT_ros2/run.py build
python WIT_ros2/run.py gravity
python WIT_ros2/run.py moveit
```

它从 `configs/active.yaml` 选择产品并自动加载ROS环境。本目录的
`Wit_Rebot_HT.sh` 提供 HT 专属入口。旧路径 `panthera_ht.sh` 通过符号链接调用同一脚本。

统一脚本负责加载 ROS2 Humble、定位仓库和运行 Panthera-HT 工作区。

```bash
# 校验、构建和测试
./WIT_ros2/scripts/Wit_Rebot_HT.sh validate
./WIT_ros2/scripts/Wit_Rebot_HT.sh build
./WIT_ros2/scripts/Wit_Rebot_HT.sh test

# 模型显示、MoveIt MockSystem、真机 MoveIt
./WIT_ros2/scripts/Wit_Rebot_HT.sh display
./WIT_ros2/scripts/Wit_Rebot_HT.sh moveit
./WIT_ros2/scripts/Wit_Rebot_HT.sh runtime
```

应用 Demo 通过标准 `ros2 run` 封装运行。先在终端 1 启动 `moveit` 或 `runtime`，再在
终端 2 执行：

```bash
./WIT_ros2/scripts/Wit_Rebot_HT.sh examples
./WIT_ros2/scripts/Wit_Rebot_HT.sh example 10_Wit_rebot_cartesian_sine
./WIT_ros2/scripts/Wit_Rebot_HT.sh example 12_Wit_rebot_draw_heart
./WIT_ros2/scripts/Wit_Rebot_HT.sh example 13_Wit_rebot_draw_text
```

`display`、`moveit` 和 `runtime` 使用单实例锁，避免多套控制器同时发布关节状态或竞争
同一机械臂。完整 Demo 清单见 `WIT_ros2/docs/EXAMPLES_ZH.md`。

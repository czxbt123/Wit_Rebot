# Panthera-HT ROS2 兼容脚本

新的日常统一入口是：

```bash
python WIT_ros2/run.py build
python WIT_ros2/run.py gravity
python WIT_ros2/run.py moveit
```

它从 `configs/active.yaml` 选择产品并自动加载ROS环境。本目录的
`panthera_ht.sh` 为既有命令和Panthera专属示例保留，不再作为通用入口。

统一脚本负责加载 ROS2 Humble、定位仓库和运行 Panthera-HT 工作区。

```bash
# 校验、构建和测试
./WIT_ros2/scripts/panthera_ht.sh validate
./WIT_ros2/scripts/panthera_ht.sh build
./WIT_ros2/scripts/panthera_ht.sh test

# 模型显示、MoveIt MockSystem、真机 MoveIt
./WIT_ros2/scripts/panthera_ht.sh display
./WIT_ros2/scripts/panthera_ht.sh moveit
./WIT_ros2/scripts/panthera_ht.sh runtime
```

应用 Demo 通过标准 `ros2 run` 封装运行。先在终端 1 启动 `moveit` 或 `runtime`，再在
终端 2 执行：

```bash
./WIT_ros2/scripts/panthera_ht.sh examples
./WIT_ros2/scripts/panthera_ht.sh example 04_run_move_home
./WIT_ros2/scripts/panthera_ht.sh example 05_run_inverse_kinematics
./WIT_ros2/scripts/panthera_ht.sh example 14_run_draw_heart
```

`display`、`moveit` 和 `runtime` 使用单实例锁，避免多套控制器同时发布关节状态或竞争
同一机械臂。完整 Demo 清单见 `WIT_ros2/docs/EXAMPLES_ZH.md`。

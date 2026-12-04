# ReBot机械臂（Panthera-HT 版本）ROS2工作区

产品标识：`panthera_ht_rebot_v1`。

本目录只保存ReBot机械臂Panthera-HT 版本的ROS2接口、描述和MoveIt源码。真实电机由`WIT_runtime/witd`独占；ROS2通过公共`wit_runtime_ros2_control`连接本机`WIT_RPC/1`，不包含Panthera-HT串口驱动或厂商SDK。构建生成的`build/`、`install/`、`log/`不进入版本控制。

统一命令请从仓库根目录执行：

```bash
PYTHONPATH="$PWD/WIT_ros2${PYTHONPATH:+:$PYTHONPATH}" python3 -m wit_ros2 validate --product panthera_ht_rebot_v1
PYTHONPATH="$PWD/WIT_ros2${PYTHONPATH:+:$PYTHONPATH}" python3 -m wit_ros2 build --product panthera_ht_rebot_v1
PYTHONPATH="$PWD/WIT_ros2${PYTHONPATH:+:$PYTHONPATH}" python3 -m wit_ros2 run --product panthera_ht_rebot_v1 --entrypoint runtime
```

MuJoCo模型由顶层 `WIT_mujoco` 管理；Gazebo启动文件、Agent和第三方MoveIt校准仓库没有混入本工作区。

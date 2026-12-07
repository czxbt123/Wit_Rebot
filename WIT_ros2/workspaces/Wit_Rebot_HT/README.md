# Wit_Rebot_HT ROS 2 工作区

产品标识：`wit_rebot_ht_v1`。

本目录只保存 Wit_Rebot_HT 的 ROS 2 接口、描述和 MoveIt 源码。真实电机由 `WIT_runtime/witd` 独占；ROS 2 通过公共 `wit_runtime_ros2_control` 连接本机 `WIT_RPC/1`，不包含供应商串口驱动或 SDK。构建生成的 `build/`、`install/`、`log/` 不进入版本控制。

统一命令请从仓库根目录执行：

```bash
PYTHONPATH="$PWD/WIT_ros2${PYTHONPATH:+:$PYTHONPATH}" python3 -m wit_ros2 validate --product wit_rebot_ht_v1
PYTHONPATH="$PWD/WIT_ros2${PYTHONPATH:+:$PYTHONPATH}" python3 -m wit_ros2 build --product wit_rebot_ht_v1
PYTHONPATH="$PWD/WIT_ros2${PYTHONPATH:+:$PYTHONPATH}" python3 -m wit_ros2 run --product wit_rebot_ht_v1 --entrypoint runtime
```

MuJoCo模型由顶层 `WIT_mujoco` 管理；Gazebo启动文件、Agent和第三方MoveIt校准仓库没有混入本工作区。

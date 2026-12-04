# ReBot机械臂（达妙电机版本）ROS2工作区

产品标识：`dm_rebot_v1`。

本工作区只保存消息、显示、MoveIt配置和演示。真实电机由仓库根目录构建的
`WIT_runtime/witd`独占；ROS2通过公共包`wit_runtime_ros2_control`连接本机
`WIT_RPC/1`，不加载达妙SDK，不打开串口或CAN。

```bash
PYTHONPATH="$PWD/WIT_ros2${PYTHONPATH:+:$PYTHONPATH}" python3 -m wit_ros2 validate --product dm_rebot_v1
PYTHONPATH="$PWD/WIT_ros2${PYTHONPATH:+:$PYTHONPATH}" python3 -m wit_ros2 build --product dm_rebot_v1
PYTHONPATH="$PWD/WIT_ros2${PYTHONPATH:+:$PYTHONPATH}" python3 -m wit_ros2 run \
  --product dm_rebot_v1 --entrypoint runtime
```

canonical URDF和Mesh来自顶层`WIT_description`，由公共`wit_description_ros`
安装到ROS环境。MuJoCo模型和循环由顶层`WIT_mujoco`负责。

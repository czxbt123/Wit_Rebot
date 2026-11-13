# wit_ros2_bridge

预留：通过统一客户端连接 witd，并提供 JointState、诊断、Service 和 Action。

ROS2 适配层不拥有串口/CAN，也不重复实现回零轨迹。正常退出服务应调用
witd 的统一 RPC：

- `EXIT home 0.2`：以不超过 `0.2 rad/s` 的最小加加速度轨迹回零，然后失能。
- `EXIT disable`：立即失能，不执行运动。
- 客户端掉线、watchdog、反馈丢失或硬件故障：witd 始终立即失能，不自动回零。

`home` 必须由用户或上层状态机显式请求；不能把 ROS 节点掉线映射成自动回零。

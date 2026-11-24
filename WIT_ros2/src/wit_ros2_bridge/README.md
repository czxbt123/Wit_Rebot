# wit_ros2_bridge

预留：通过统一客户端连接 witd，并提供 JointState、诊断、Service 和 Action。

ROS2 适配层不拥有串口/CAN，也不重复实现回零轨迹。正常退出服务应调用
witd 的统一 RPC：

- `EXIT home 0.2`：以不超过 `0.2 rad/s` 的最小加加速度轨迹回零，然后失能。
- `EXIT disable`：立即失能，不执行运动。
- 客户端掉线、watchdog、反馈丢失或硬件故障：witd 始终立即失能，不自动回零。

`home` 必须由用户或上层状态机显式请求；不能把 ROS 节点掉线映射成自动回零。

## 厂家无关接口

该包只依赖 `WIT_RPC/1`，不直接依赖 DM 或 HighTorque SDK。预定统一
语义为：

- `MoveToJoint`：6 轴目标位置及速度/加速度比例。
- `MoveToPose`：XYZ+RPY 位姿，可选关节空间或笛卡尔路径。
- `Enable` / `Disable` / `GoZero`：转交给 runtime 安全状态机。
- `GripperControl`：使用产品 profile 中的 J7 映射，不在 bridge 内写死比例。
- `joint_states`：发布 runtime 归一化的位置、速度和力矩。

每个 bridge 实例只连接一个 `witd` 端点。双臂使用两个 namespace 和两个
RPC 端点，避免两个 ROS 节点竞争同一串口。

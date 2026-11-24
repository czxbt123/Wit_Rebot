# WIT ROS2 workspace skeleton

- wit_msgs：WIT 状态、故障和高层命令接口。
- wit_description：导出共享 URDF/mesh。
- wit_ros2_bridge：连接 witd 的 Topic/Service/Action 适配器。
- wit_bringup：launch 与部署配置。
- wit_moveit_config：MoveIt 配置。
- wit_ros2_control：后期可选的原生硬件接口。

当前只建立边界，不提供虚假的 package.xml 或可执行节点。

## 多厂家原则

ROS2 不直接链接 DM 或高擎 SDK，也不打开 `/dev/ttyACM*`。
`wit_ros2_bridge` 只把 ROS Topic/Service/Action 翻译成统一 `WIT_RPC/1`：

```text
MoveIt / ROS2 controllers
          │
          ▼
  wit_ros2_bridge
          │ WIT_RPC/1
          ▼
         witd
          │ IMotorBackend
          ├─ DM
          └─ HighTorque Panthera-HT
```

因此切换厂家后只需更换机器人/部署配置，不应复制 FK/IK、MoveIt 或
重力补偿实现。高擎接入边界和厂家 ROS2 接口映射见
[`docs/vendors/high_torque/PANTHERA_ADAPTER_ZH.md`](../docs/vendors/high_torque/PANTHERA_ADAPTER_ZH.md)。

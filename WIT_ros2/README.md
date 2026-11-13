# WIT ROS2 workspace skeleton

- wit_msgs：WIT 状态、故障和高层命令接口。
- wit_description：导出共享 URDF/mesh。
- wit_ros2_bridge：连接 witd 的 Topic/Service/Action 适配器。
- wit_bringup：launch 与部署配置。
- wit_moveit_config：MoveIt 配置。
- wit_ros2_control：后期可选的原生硬件接口。

当前只建立边界，不提供虚假的 package.xml 或可执行节点。

# WIT reBot Monorepo

本仓库采用多包、单活动产品配置结构。底层实时控制使用 C++，算法验证、调参和
上层业务使用 Python。Web、ROS2、视觉和仿真不直接拥有串口或 CAN。

```text
WIT_core/           DM / Panthera-HT 电机后端与统一硬件接口
WIT_description/    多机器人 URDF、Mesh 和模型来源
WIT_pinocchio/      Python 参考算法与 C++ FK/IK/动力学
WIT_visualization/  可选 MeshCat 可视化
WIT_control/        模型无关控制律
WIT_runtime/        唯一硬件所有者 witd 和安全状态机
WIT_commissioning/  通用控制台与离线检查
WIT_ros2/           ROS2/MoveIt 与 ros2_control 薄适配
WIT_mujoco/         独立 MuJoCo 物理仿真后端
WIT_gazebo/         独立 Gazebo 物理仿真与 ROS 适配
WIT_isaac_sim/      独立 Isaac Sim/PhysX 仿真后端
configs/            产品、标定、控制器与部署配置
```

当前活动产品由 `configs/active.yaml` 唯一选择，目前是 `WIT_REBOT_HT_V1`：

- 产品事实：`configs/robots/Wit_Rebot_HT_v1.yaml`
- 实例标定：`configs/calibrations/Wit_Rebot_HT_arm.yaml`
- 活动组合：`configs/active.yaml`
- 机械模型：`WIT_description/urdf/Wit_Rebot_HT.urdf`

切换机器人只修改活动配置组合，不复制运动学、控制器或上位机代码。厂家 SDK
只存在于 `WIT_core` 后端边界，Pinocchio、控制器、runtime、Web 和 ROS2 继续
使用统一接口。

新用户从 `docs/WIT_REBOT_HT_QUICKSTART_TUTORIAL_ZH.md` 开始；完整文档入口见
`docs/README.md`，构建与测试见 `docs/BUILD_CPP_ZH.md`，总体依赖规则见
`docs/ARCHITECTURE_ZH.md`。

ROS2、MuJoCo、Isaac Sim 从 `lyl/mit-simulation` 分支迁入后的依赖边界、模型复用和
验证结果见 `docs/SIMULATION_ROS2_INTEGRATION_ZH.md`。

# WIT reBot Monorepo

本仓库采用多包、单活动产品配置结构。底层实时控制使用 C++，算法验证、调参和
上层业务使用 Python。Web、ROS2、视觉和仿真不直接拥有串口或 CAN。

```text
WIT_core/           DM 电机后端、紧凑运动协议和 USB2CAN 传输
WIT_description/    DM URDF、Mesh 和模型来源
WIT_pinocchio/      Python 参考算法与 C++ FK/IK/动力学
WIT_visualization/  可选 MeshCat 可视化
WIT_control/        模型无关控制律
WIT_runtime/        唯一硬件所有者 witd 和安全状态机
WIT_commissioning/  通用控制台与离线检查
WIT_web/            Web 上位机客户端
configs/            产品、标定、控制器与部署配置
```

当前活动产品是 `DM_REBOT_V1`：

- 产品事实：`configs/robots/dm_rebot_v1.yaml`
- 实例标定：`configs/calibrations/dm_arm.yaml`
- 活动组合：`configs/active.yaml`
- 机械模型：`WIT_description/urdf/ReBot_Arm_DM.urdf`

DM 配置当前仍为 `validated: false`。旧厂商专属电机后端、私有对象字典、内部环
建议值和实机调参结果均已移除，不能把旧参数直接用于 DM 电机。

构建与测试见 `docs/BUILD_CPP_ZH.md`，总体依赖规则见 `docs/ARCHITECTURE_ZH.md`。

# WIT reBot Monorepo

本仓库采用多包、单产品配置的结构。底层实时控制使用 C++，算法验证、调参和
上层业务使用 Python；Web、ROS2、视觉和仿真不直接拥有串口/CAN。

```text
WIT_rebot/
├── WIT_core/           # WIT协议、USB2CAN传输、跨平台基础设施
├── WIT_description/    # URDF、Mesh、惯性参数与模型来源
├── WIT_pinocchio/      # Python参考算法与C++生产FK/IK/重力模型
├── WIT_visualization/  # 可选Python MeshCat模型与轨迹可视化
├── WIT_control/        # 模型无关的纯控制律与算法接口
├── WIT_runtime/        # C++唯一硬件所有者、200 Hz控制循环与安全
├── WIT_commissioning/  # 实机终端、工程调参、检查、标定和实验记录
├── WIT_web/            # Windows/Ubuntu Web上位机
├── WIT_ros2/           # ROS2/MoveIt/ros2_control 工作区骨架
├── WIT_vision/         # Camera/YOLO/GraspNet/抓取协调
├── WIT_mujoco/         # MuJoCo 后端骨架
├── WIT_isaac_sim/      # Isaac Sim 后端骨架
├── configs/            # 当前组合、产品、标定、控制器与部署配置
└── docs/               # 总体架构和构建说明
```

## 配置所有权

- `configs/robots/wit_rebot_v1.yaml`：唯一机器人事实，包含关节、型号、限位、
  协议、传动比和描述文件引用。
- `configs/calibrations/*.yaml`：某台机械臂的方向、零偏和人工验证参数。
- `configs/controllers/*.yaml`：重力补偿、力矩限制、安全阈值和建议增益。
- `configs/deployments/*.yaml`：设备路径、波特率、周期频率和日志目录。
- `configs/active.yaml`：选择当前机器人、标定、控制器、部署与调试配置。

`configs/active.yaml` 只做组合。Python、C++、Web、ROS2 和仿真读取同一组根配置。
C++ runtime 的静态 profile 在构建时由这些 YAML 生成，不再手工维护第二份常量。

## 运行边界

- `witd` 是实机运行时和唯一硬件所有者。
- `WIT_control` 只实现控制律，不打开串口。
- `WIT_pinocchio` 只实现模型算法，不发送电机帧，也不依赖 MeshCat。
- `WIT_visualization` 是可选显示层，不进入实机控制或物理仿真链路。
- `WIT_commissioning/console` 提供稳定的重力补偿和运动学终端；实机命令交给 `witd`。
- `WIT_commissioning` 同时管理工程调参、检查、标定流程和历史记录。
- Web 已经作为本机 `WIT_RPC/1` 客户端接入 runtime；ROS2 后续复用同一接口，
  不各自实现硬件状态机。

当前七轴统一定义：

~~~yaml
J1-J3:
  motor_model: BT0511
  protocol: WIT_compatible
  transport: DM_USB2CAN_SERIAL
J4-J7:
  motor_model: BT0405
  protocol: WIT_compatible
  transport: DM_USB2CAN_SERIAL
~~~

完整依赖规则见 `docs/ARCHITECTURE_ZH.md`，C++ 构建与测试命令见
`docs/BUILD_CPP_ZH.md`，控制、零位、相机和标定参数入口见
`docs/PARAMETER_TUNING_ZH.md`。新协作者请先阅读
`docs/COLLABORATION_GUIDE_ZH.md`。

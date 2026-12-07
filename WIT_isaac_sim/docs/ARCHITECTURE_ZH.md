# WIT_isaac_sim 架构说明

## 1. 模块定位

`WIT_isaac_sim` 是独立的 Isaac Sim/PhysX 后端。它负责装载产品 USD、创建共享工作台、
配置 Articulation 驱动、向 `witd` 提供统一的 `WIT_SIMULATOR/1` 电机后端，同时保留
旧 UDP 工具接口用于资产调试。它不直接拥有 ROS2 控制权，也不访问真机。

## 2. 目录职责

```text
WIT_isaac_sim/
├── assets/
│   ├── common/                         # 共享地面纹理
│   ├── Wit_Rebot_HT/*.usda     # Panthera-HT USD
│   └── Wit_Rebot_DM/*.usda              # 达妙 USD
├── config/
│   ├── common/workcell.yaml            # 物理频率、地面、灯光和相机
│   └── Wit_Rebot_{HT,DM}.yaml                # USD、URDF、关节、驱动和网络
├── wit_isaac_sim/
│   ├── registry.py                      # 产品配置和资产校验
│   ├── cli.py                           # 统一命令入口
│   ├── receiver.py                      # Isaac Sim 场景和 UDP 接收端
│   ├── protocol.py                      # version 1 UDP JSON 协议
│   ├── control_client.py                # 最小加加速度轨迹客户端
│   └── kinematics.py                    # 基于规范 URDF 的六轴 FK/IK
├── tools/convert_Wit_Rebot_HT_visuals.py    # Panthera 视觉资产转换工具
└── tests/                               # 注册、协议、轨迹和运动学测试
```

## 3. 启动与场景构建

普通 Python CLI 先查找 Isaac Sim 的 `python.sh`，再用官方运行时启动
`wit_isaac_sim.receiver`：

```text
python -m wit_isaac_sim run
  → 查找 --isaac-root / ISAACSIM_ROOT / .simulators/isaacsim-6.0
  → Isaac Sim python.sh -m wit_isaac_sim.receiver
  → SimulationApp + World
  → 地面/灯光 + 产品 USD + SingleArticulation
  → 校验 USD DOF、规范 URDF 关节限位和符号映射
  → WIT_SIMULATOR/1 TCP 电机桥 + 兼容 UDP 接收循环
```

共享配置默认物理频率 240 Hz、渲染频率 60 Hz、米制场景并按实时节奏运行。

## 4. 控制链路

```text
MoveIt / ROS2 demo
  → wit_runtime_ros2_control → WIT_RPC → witd
  → WIT_SIMULATOR/1 tcp://127.0.0.1:9767
  → MIT / POS_VEL / velocity 电机语义
  → 坐标符号转换、力矩限幅、夹爪联动
  → PhysX ArticulationAction

旧的 `control_client -> UDP 5005/5006` 链路仅保留作 USD、FK/IK 和镜像调试工具，
不再作为跨仿真器生产控制入口。
```

协议 version 为 1，关节命令固定包含六轴。状态响应包含六轴位置、速度、逻辑夹爪开度、
仿真时间和最后命令序号。

## 5. Physics 与 Mirror

| 模式 | 实现 | 用途 |
|---|---|---|
| `physics` | 设置刚度、阻尼、最大力矩并通过 `ArticulationAction` 追踪目标 | 默认；观察 PhysX 动态响应 |
| `mirror` | 直接写关节位置并把速度清零 | 检查几何、关节方向和上层命令，不代表动力学 |

两个产品的主轴驱动基线参数来自各自 YAML。Panthera 的 J2/J3 在 USD 内方向相反，
`isaac_joint_signs` 将外部接口统一成规范 URDF/ROS 坐标。

## 6. 运动学与资产来源

USD 用于 Isaac Sim 视觉和物理；FK/IK 不从 USD 复制一套参数，而是读取顶层
`WIT_description/urdf/` 的规范 URDF，检查六个活动关节链和限位。IK 是带阻尼的迭代
Jacobian 解算，并对每步和最终结果执行关节限位裁剪。

## 7. 模块边界

- 本目录没有 ROS 节点、MoveIt、ros2_control 或真机驱动。
- UDP 默认只使用回环地址；5005 是命令/状态请求端口，5006 是反馈端口。
- 同一时刻只应运行一个产品 receiver 和一个占用反馈端口的 CLI 客户端。
- Isaac、MuJoCo、Gazebo 和实机统一由 `witd` 提供控制服务；后端只负责物理和电机反馈。

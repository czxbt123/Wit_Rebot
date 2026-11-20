# WIT reBot 架构与依赖规则

## 总体结构

```text
Web / ROS2 / Vision / Commissioning
                 |
          runtime API / IPC
                 |
                WIT_runtime (witd, C++)
              /          |             \
 WIT_control (C++)  WIT_pinocchio (C++)  WIT_core (C++/Python)
       ^                  |                    |
       |            WIT_description       DM USB2CAN
       +---- 实现 control 的模型接口
```

`witd` 是唯一硬件所有者。它锁存上层目标，在固定周期内读取状态、计算控制、
执行安全检查、发送命令并记录日志。上位机退出不会把串口所有权留在多个进程中。

## 配置分层

| 层 | 目录 | 保存内容 | 不保存内容 |
|---|---|---|---|
| 产品事实 | `configs/robots/` | 型号、关节、限位、传动比、协议、URDF引用 | KP/KD、串口路径 |
| 实例标定 | `configs/calibrations/` | 安装方向、零偏、已验证电机参数 | 产品能力、部署路径 |
| 控制器 | `configs/controllers/` | 重力比例、增益、力矩与安全阈值 | 电机拓扑、COM/tty |
| 部署 | `configs/deployments/` | 设备、波特率、频率、日志路径 | 机器人尺寸、控制公式 |
| 组合入口 | `configs/active.yaml` | 当前机器人、标定、控制器、部署和调试配置路径 | 具体参数副本 |

根 `configs/active.yaml` 只做组合。`WIT_core` 的 Python 加载器、Pinocchio、
Commissioning 和 Web 读取根 YAML；C++ runtime 由
`WIT_runtime/cmake/generate_wit_profile.py` 在构建时生成只读 profile。

## 模块职责

1. `WIT_core`：协议编解码、对象字典、安全写策略、USB2CAN/串口适配和公共类型。
2. `WIT_description`：唯一 URDF、Mesh、惯性数据、许可证和模型来源。
3. `WIT_pinocchio`：Python/C++ FK、IK、Jacobian、动力学和重力模型；实现
   `WIT_control` 的模型接口，不访问硬件，也不依赖 MeshCat。
4. `WIT_visualization`：可选 Python MeshCat 显示层；只依赖模型与描述，不进入
   200 Hz 实机链路，不承担接触或动力学仿真。
5. `WIT_control`：模型无关的 C++ 控制接口与控制律，包括重力前馈、重力闭环、
   到点微调和轨迹过渡；不包含 Pinocchio、传输或 ROS2 具体实现。
6. `WIT_runtime`：C++ 周期线程、状态机、命令仲裁、Watchdog、安全和硬件生命周期。
7. `WIT_commissioning`：Python检查、调参、标定和实验记录；实机通过runtime。
8. `WIT_web`、`WIT_ros2`：上层客户端。Web 已通过本机 `WIT_RPC/1` 接入；
   ROS2 后续使用同一 runtime API。
9. `WIT_mujoco`、`WIT_isaac_sim`：实现与实机相同的状态/命令语义，不仿真串口协议。

## 强制依赖规则

1. 只有 `WIT_runtime` 可以组合具体控制器和真实硬件。
2. Web、ROS2、Vision、Pinocchio 不直接发送电机帧。
3. `WIT_control` 不导入串口、HTTP、ROS2 或 UI。
4. `WIT_core` 不反向依赖 Web、ROS2、Pinocchio 或仿真。
5. 同一时刻只能有一个进程拥有 COM/tty/CAN。
6. 电机参数写入默认要求失能；运行时对象禁止写入。
7. `WIT_compatible`、`4340P`、`4310` 是当前真实固件使用的线协议兼容标识，
   不代表项目仍包含竞品控制实现。
8. `WIT_core`、`WIT_control`、`WIT_runtime` 以及 `WIT_pinocchio` 的安装包和
   C++ 库禁止反向依赖 `WIT_visualization`；MeshCat 只能是上层可选消费者。

## 控制与模型的内部边界

```text
WIT_control
├── include/wit/control/interfaces/  # IGravityModel、IKinematicsModel
├── include/wit/control/gravity/     # 重力控制公开接口
├── src/gravity/                     # 重力控制实现
└── tests/                           # 无硬件算法测试

WIT_pinocchio
├── include/wit/pinocchio/           # Pinocchio 适配器公开接口
├── src/                              # FK/IK/重力具体实现
└── tests/{cpp,python}/                # C++模型集成与Python参考测试
```

未来关节/笛卡尔轨迹算法放入 `WIT_control/motion`；minimum-jerk、
controlled-stop、return-home 的数学过渡放入 `WIT_control/transition`。当前
`MinimumJerkTransition` 已由运动学和重力补偿退出路径共用。但“何时切换、
是否允许回零、故障时必须失能”等生命周期决策属于 `WIT_runtime` 状态机，
不能下沉进算法包。

正常退出时 runtime 可从 `active` 进入 `transitioning`：暂停原控制器覆盖，继续
运行周期发送、反馈监控、速度/温度检查和 Watchdog，完成回零后再失能。第二次
终止信号跳过过渡并立即失能。任何 fault 都不会进入自动回零，因为故障状态下
继续运动比直接失能风险更高。

ROS2 只做消息适配和 runtime 客户端：规划侧若要直接计算 FK/IK，可链接
`WIT::pinocchio`；执行侧把目标交给 `witd`。两条路径都复用现有算法，不重新
实现运动学，也不直接拥有 CAN。

## 当前实装状态

- C++ 已实现DM USB2CAN、固定周期循环、MIT/POS_VEL、反馈解码、Watchdog、
  安全失能、Pinocchio 重力计算和 FK/IK 调试入口。
- Python Pinocchio 已缩减为纯算法包；旧的DM直连实验驱动已删除，DM现通过
  `IMotorBackend` 与WIT共用运动层、独立厂商扩展重新接入。
- Python 全臂重力补偿的代表性历史记录保存在
  `WIT_commissioning/records/gravity/`，仅作为迁移过程记录，不进入当前运行链路。
- `witd --serve` 已提供仅绑定 `127.0.0.1` 的本地 RPC 服务；客户端断开会
  统一失能活动关节。
- RPC 支持多个本机观察客户端，但运动写入使用单一控制租约；Web 与 ROS2
  可以同时读取状态，不能同时争抢运动命令。租约持有者断开即失能并释放租约。
- Web 的直连 CAN/串口/MotorBridge 代码已经移出生产目录，依赖中也不再包含
  `python-can`、`pyserial` 或 `motorbridge`。
- 双臂部署采用“一条总线一个witd”：Web可以同时保持多个RPC连接，但不会让
  两个runtime共享适配器，也不会把两条机械臂相同的J1～J7 ID混在一个状态表中。
- 对象字典上传/下载由 `witd` 串行执行并强制全失能；运行时、通信、固件及
  保存/恢复对象不能从通用参数页写入。

# WIT reBot 架构与依赖规则

## 总体结构

```text
Web / SDK / ROS2 / Vision / Commissioning
                    |
          typed SDK / runtime API / IPC
                    |
              WIT_runtime (witd, C++)
             /          |             \
WIT_control (C++)  WIT_pinocchio (C++)  WIT_core (C++/Python)
      ^                   |                    |
      |             WIT_description       IMotorBackend
      |                                        |
      |                                 DM / Panthera-HT
      +----- 实现 control 的模型接口
```

`witd` 是唯一硬件所有者。它锁存上层目标，在固定周期内读取状态、计算控制、
执行安全检查、发送命令并记录日志。上位机退出不会把串口所有权留在多个进程中。

## 配置分层

| 层 | 目录 | 保存内容 | 不保存内容 |
|---|---|---|---|
| 产品事实 | `configs/robots/` | 型号、关节、限位、传动比、协议、URDF引用 | KP/KD、串口路径 |
| 机械臂实例 | `configs/instances/` | 当前实机安装的相机、指环和握把 | 网格、质量和惯量事实 |
| 实例标定 | `configs/calibrations/` | 安装方向、零偏、已验证电机参数 | 产品能力、部署路径 |
| 控制器 | `configs/controllers/` | 重力比例、增益、力矩与安全阈值 | 电机拓扑、COM/tty |
| 部署 | `configs/deployments/` | 设备、波特率、频率、日志路径 | 机器人尺寸、控制公式 |
| 组合入口 | `configs/active.yaml` | 当前机器人、标定、控制器、部署和调试配置路径 | 具体参数副本 |

根 `configs/active.yaml` 只做组合。当前实机的配件安装状态只保存在它选中的
`configs/instances/*.yaml` 中；配件网格、质量、质心和惯量等产品事实仍保存在
`WIT_description`。`WIT_core` 的配置服务负责校验并生成有效配置，Web、SDK、
Pinocchio、ROS2 和 Commissioning 都只调用该服务，不各自复制解析逻辑。C++ runtime 由
`WIT_runtime/cmake/generate_wit_profile.py` 在构建时生成只读 profile。

### 统一配置不等于模块强耦合

```text
configs/active.yaml
       |
       +--> configs/instances/Wit_Rebot_HT_local.yaml  # 当前实物安装状态
       +--> configs/robots/...                         # 产品事实入口
                         |
                 WIT_core.config                       # 唯一配置 API
                 /       |       \       \
              Web       SDK    Pinocchio  ROS2
```

- Web 只修改实例 YAML 中的配件选择，不修改 URDF/Xacro 源文件。
- URDF/Xacro 保存通用模型结构；启动时由实例选择决定显示哪些配件。
- Web 可以不启动，SDK、ROS2 和 Pinocchio 仍可独立读取同一配置。
- 更换 Web 前端不会改变控制和模型配置格式；更换 URDF 实现也不要求 Web 内置
  一份 URDF 副本。
- 配件开关会同时影响显示、碰撞体和有效负载，避免“Web 显示已拆除相机、重力
  模型仍计算相机质量”的不一致。

## 模块职责

1. `WIT_core`：厂家协议、SDK/传输适配、后端工厂和公共类型；当前包含 DM 与
   Panthera-HT 后端。
2. `WIT_description`：唯一 URDF、Mesh、惯性数据、许可证和模型来源。
3. `WIT_pinocchio`：Python/C++ FK、IK、Jacobian、动力学和重力模型；实现
   `WIT_control` 的模型接口，不访问硬件，也不依赖 MeshCat。
4. `WIT_visualization`：可选 Python MeshCat 显示层；只依赖模型与描述，不进入
   200 Hz 实机链路，不承担接触或动力学仿真。
5. `WIT_control`：模型无关的 C++ 控制接口与控制律，包括重力前馈、重力闭环、
   到点微调和轨迹过渡；不包含 Pinocchio、传输或 ROS2 具体实现。
6. `WIT_runtime`：C++ 周期线程、状态机、命令仲裁、Watchdog、安全和硬件生命周期。
7. `WIT_sdk`：面向应用的稳定 Python API；直接依赖 `WIT_core` 和 runtime 协议，
   不依赖 Commissioning，也不解析终端文字。
8. `WIT_commissioning`：Python检查、调参、标定和实验记录；实机通过runtime。
9. `WIT_web`、`WIT_ros2`：上层客户端。Web 已通过本机 `WIT_RPC/1` 接入；
   ROS2 后续使用同一 runtime API。
10. `WIT_mujoco`、`WIT_isaac_sim`：实现与实机相同的状态/命令语义，不仿真串口协议。

## 强制依赖规则

1. 只有 `WIT_runtime` 可以组合具体控制器和真实硬件。
2. Web、ROS2、Vision、Pinocchio 不直接发送电机帧。
3. `WIT_control` 不导入串口、HTTP、ROS2 或 UI。
4. `WIT_core` 不反向依赖 Web、ROS2、Pinocchio 或仿真。
5. 同一时刻只能有一个进程拥有 COM/tty/CAN。
6. 厂商寄存器访问必须由对应 backend 的专用维护接口实现，不能塞入通用运动接口。
7. `WIT_core`、`WIT_control`、`WIT_runtime` 以及 `WIT_pinocchio` 的安装包和
   C++ 库禁止反向依赖 `WIT_visualization`；MeshCat 只能是上层可选消费者。
8. `WIT_sdk` 禁止依赖 `WIT_commissioning`；Demo 可以依赖 SDK，SDK 不能反向
   导入 Demo、标定工具或人机交互菜单。
9. Web 不保存自己的机器人模型或配件配置副本，只通过 `WIT_core.config` 读写
   当前实例选择。

## 人机终端与自动化接口

交互式运动学终端继续保留菜单、中文提示和二次确认，供调试人员直接操作。
这些提示属于 UI，不是程序接口。

自动抓取、手眼标定和视觉 Demo 使用 `WIT_sdk.KinematicsSession`。SDK 通过
`witd --console-machine-protocol` 的稳定事件标记和类型化方法执行动作，不依赖
`WIT> `、中文文案或 `pexpect`。因此修改终端语言、菜单排版或提示文字不会破坏
自动化任务。

```python
from wit_rebot_sdk import KinematicsSession

with KinematicsSession(
    ".", "posvel", safety_confirmed=True
) as arm:
    arm.move_joints([0.0, 0.7, 1.0, -0.8, 0.0, 0.0])
    arm.set_gripper(0.0)
```

`safety_confirmed=True` 必须由调用实机的应用显式给出。退出上下文时仍由 runtime
执行受控回零与失能；SDK 不绕过 runtime 的限位、Watchdog 和安全检查。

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
- `witd --serve` 已提供仅绑定 `127.0.0.1` 的本地 RPC 服务；客户端断开会
  统一失能活动关节。
- RPC 支持多个本机观察客户端，但运动写入使用单一控制租约；Web 与 ROS2
  可以同时读取状态，不能同时争抢运动命令。租约持有者断开即失能并释放租约。
- Web 的直连 CAN/串口/MotorBridge 代码已经移出生产目录，依赖中也不再包含
  `python-can`、`pyserial` 或 `motorbridge`。
- 双臂部署采用“一条总线一个witd”：Web可以同时保持多个RPC连接，但不会让
  两个runtime共享适配器，也不会把两条机械臂相同的J1～J7 ID混在一个状态表中。
- 厂商寄存器维护功能必须放在对应 vendor backend 中，并与通用运动 RPC 隔离。

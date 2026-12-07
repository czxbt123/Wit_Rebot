# WIT reBot 当前架构分析与演进建议

## 1. 文档目的

本文基于当前 `WIT_rebot` 代码，整理以下内容：

- 当前各模块的职责和依赖关系；
- 当前架构中值得保留的设计；
- 现阶段主要风险；
- 推荐的目标架构；
- 后续重构顺序和验收标准。

本次分析针对当前工作区代码，包括尚未提交的 ROS2、runtime 和 Panthera-HT 相关修改。

## 2. 总体结论

当前架构的大方向是正确的，不建议推倒重做。现有代码已经形成以下关键边界：

1. `witd` 是真实硬件的唯一所有者；
2. `WIT_core` 隔离厂商协议和硬件传输；
3. `WIT_control` 保存与厂商无关的控制算法；
4. `WIT_pinocchio` 实现运动学和动力学模型接口；
5. Web、ROS2 和调试工具通过 runtime API 控制机械臂；
6. MuJoCo、Isaac Sim 与真实串口协议分离。

当前最需要解决的不是目录命名，而是以下三个问题：

1. **配置存在多个事实来源**：`active.yaml` 已选择 Panthera-HT，但 C++ 和 Python 的部分默认配置仍指向 DM；
2. **`witd_main.cpp` 职责过多**：一个文件同时负责启动、RPC、控制实验、FK/IK、调参和退出流程；
3. **Runtime 与重力补偿耦合**：`RuntimeCore` 直接持有 `GravityClosedLoopController`，不利于扩展阻抗、轨迹和其他控制模式。

当前 `build/wit-rebot-ht-check` 中的 10 项 C++ 测试全部通过，说明现有基础可以渐进重构。

## 3. 当前模块职责

| 模块 | 当前职责 | 目标定位 |
|---|---|---|
| `WIT_core` | 电机公共类型、传输、厂商协议、DM/HighTorque backend | 硬件适配层 |
| `WIT_control` | 重力补偿、阻抗、摩擦补偿、轨迹过渡、负载估计 | 纯控制算法层 |
| `WIT_pinocchio` | FK、IK、Jacobian、重力和动力学模型 | 模型适配层 |
| `WIT_runtime` | 周期线程、状态机、Watchdog、安全、硬件生命周期、RPC | 唯一实时运行时 |
| `WIT_commissioning` | 标定、调参、测试、实验记录和 Python 控制台 | 工程调试工具层 |
| `WIT_description` | URDF、Xacro、Mesh、惯性参数和模型来源 | 机器人模型唯一来源 |
| `WIT_visualization` | MeshCat 和离线轨迹显示 | 可选显示层 |
| `WIT_web` | 上位机和本机 runtime 客户端 | 用户应用层 |
| `WIT_ros2` | ros2_control、MoveIt 和 runtime 适配 | ROS2 应用适配层 |
| `WIT_vision` | 相机、YOLO、GraspNet、标定和抓取协调 | 感知与任务层 |
| `WIT_mujoco` | MuJoCo 动力学仿真 | 仿真后端 |
| `WIT_isaac_sim` | Isaac Sim/PhysX 仿真 | 仿真后端 |
| `configs` | 产品、标定、控制器和部署参数 | 配置唯一事实来源 |

## 4. 推荐目标架构

```mermaid
flowchart TB
    subgraph Applications[上层应用：不直接访问电机]
        Web[WIT_web]
        ROS[WIT_ros2 / MoveIt]
        Vision[WIT_vision\nYOLO / GraspNet / 抓取协调]
        Commissioning[WIT_commissioning]
    end

    API[统一 Robot Client API\n状态 / 控制租约 / 整臂命令 / 控制模式]

    Web --> API
    ROS --> API
    Vision --> API
    Commissioning --> API

    API -->|真机 WIT_RPC| Service[witd RobotService\n租约 / 命令仲裁 / 状态发布]
    API -->|仿真接口| MuJoCo[WIT_mujoco]
    API -->|仿真接口| Isaac[WIT_isaac_sim]

    Service --> Runtime[RuntimeCore\n状态机 / Watchdog / 安全 / 周期线程]
    Runtime --> Runner[ControllerRunner\n一次只运行一个控制任务]
    Runner --> Control[WIT_control\n重力 / 阻抗 / 轨迹 / 停止过渡]
    Control --> ModelInterface[模型接口]
    Pinocchio[WIT_pinocchio\nFK / IK / Jacobian / RNEA] --> ModelInterface

    Runtime --> Backend[IMotorBackend]
    Backend --> DM[DM backend]
    Backend --> HT[HighTorque backend]
    Backend --> CANopen[未来 CANopen backend]

    Description[WIT_description\nURDF / Mesh / 惯性] --> Pinocchio
    Description --> ROS
    Description --> MuJoCo
    Description --> Isaac

    Config[active.yaml + 分类 YAML] --> Resolver[统一配置解析器\n校验 / resolved profile / 配置哈希]
    Resolver --> Service
    Resolver --> API
    Resolver --> MuJoCo
    Resolver --> Isaac
```

最重要的依赖规则是：

> 同一条真实电机总线只能由一个 `witd` 持有。Web、ROS2、Vision、Pinocchio 和仿真模块不得直接打开串口、CAN 或厂商 SDK。

## 5. 当前值得保留的设计

### 5.1 `IMotorBackend` 硬件边界

`WIT_core/include/wit/core/backend/motor_backend.hpp` 已经提供统一电机后端接口，并明确禁止原始 CAN/串口帧越过 backend 边界。

新增 CANopen 时，应增加类似下面的实现：

```text
WIT_core/src/vendors/canopen/
├── motor_backend.cpp
├── object_dictionary.cpp
└── transport.cpp
```

上层 Runtime、Web、ROS2 和 Pinocchio 不应该因为新增 CANopen 而修改业务逻辑。

### 5.2 Control 与 Pinocchio 的依赖倒置

`WIT_control` 定义模型接口，`WIT_pinocchio` 提供具体实现。这种关系是合理的：

```text
WIT_control  ← 模型接口实现 ← WIT_pinocchio
```

控制算法不需要知道 Pinocchio、URDF 解析器或者 MeshCat 的具体类型。

### 5.3 唯一硬件所有者

Web 和 ROS2 已经通过 `WIT_RPC/1` 访问 `witd`，避免多个进程同时控制 `/dev/ttyACM*`。控制租约也能防止 Web 和 ROS2 同时写入运动命令。

### 5.4 显示与计算分离

MeshCat 已经放入 `WIT_visualization`。它可以依赖 Pinocchio，但 `WIT_core`、`WIT_control`、`WIT_runtime` 和 `WIT_pinocchio` 不应反向依赖显示模块。

## 6. 第一优先级：统一配置来源

### 6.1 当前问题

当前 `configs/active.yaml` 选择：

```yaml
product: WIT_REBOT_HT_V1
robot_profile: configs/robots/Wit_Rebot_HT_v1.yaml
calibration: configs/calibrations/Wit_Rebot_HT_arm.yaml
deployment: configs/deployments/Wit_Rebot_HT_linux.yaml
```

但是部分代码仍然默认使用 DM：

- `WIT_runtime/CMakeLists.txt` 的默认 robot、controller、calibration 和 URDF 是 DM；
- `WIT_core/wit_core/config/robot.py` 写死 `DM_native` 和 DM 配置路径；
- Web 使用上述 Python `joint_config()`；
- `WIT_commissioning/config/Wit_Rebot_commissioning.yaml` 中仍有 DM URDF；
- Web 默认 runtime 实例名仍是 `dm_arm`。

历史上的 HT 构建依赖 CMake Cache 覆盖 DM 默认值，因此存在配置漂移风险；当前统一为 Wit_Rebot_HT Profile。

### 6.2 推荐方案

建立唯一解析流程：

```text
configs/active.yaml
        ↓
tools/resolve_profile.py
        ↓
build/<product>/resolved_profile.json
        ├── 生成 wit_profile.cpp
        ├── 生成 CMake 初始配置
        ├── Web/Python/Commissioning 读取
        └── 保存 product_id + config_sha256
```

配置职责保持如下：

| 目录 | 保存内容 |
|---|---|
| `configs/robots/` | 产品型号、关节拓扑、机械限位、电机型号、协议能力、URDF 引用 |
| `configs/calibrations/` | 每台机械臂的方向、零偏和实机验证状态 |
| `configs/controllers/` | 重力、MIT、POS_VEL、摩擦和安全控制参数 |
| `configs/deployments/` | 设备路径、波特率、周期频率、日志路径和 executable |
| `configs/active.yaml` | 只引用上述配置，不复制具体参数 |

建议 `witd` 的握手信息返回：

```json
{
  "product": "WIT_REBOT_HT_V1",
  "config_hash": "...",
  "backend": "high_torque",
  "protocol": "WIT_RPC/2"
}
```

Web 和 ROS2 在获得控制租约前校验产品和配置哈希。

## 7. 第二优先级：拆分 `witd_main.cpp`

当前 `WIT_runtime/src/witd_main.cpp` 超过 5500 行，同时负责：

- 命令行解析；
- backend 和模型创建；
- RPC 服务；
- FK/IK 工具；
- 重力补偿测试；
- 轨迹和回零；
- 调参和 commissioning；
- 日志与退出处理。

建议重构为：

```text
WIT_runtime/
├── app/
│   ├── witd_main.cpp          # 只负责启动和信号处理
│   ├── cli_options.cpp
│   └── bootstrap.cpp          # resolved profile -> 对象组装
├── runtime/
│   ├── runtime_core.cpp
│   ├── control_loop.cpp
│   ├── safety_supervisor.cpp
│   ├── controller_runner.cpp
│   └── controlled_exit.cpp
├── service/
│   ├── robot_service.cpp
│   ├── lease_manager.cpp
│   └── local_rpc_server.cpp
└── client/
    └── wit_rpc_client.*
```

拆分阶段只移动代码和补测试，不改变控制行为。标定、调参和实验交互继续放在 `WIT_commissioning`。

## 8. 第三优先级：通用控制任务

### 8.1 当前问题

`RuntimeCore` 直接依赖 `GravityClosedLoopController`，包含重力控制器成员、启动接口和输出快照。继续添加阻抗控制、轨迹跟踪时，会不断增加特殊成员和分支。

### 8.2 推荐接口

```cpp
class IControlTask {
public:
    virtual ~IControlTask() = default;
    virtual void start(const RobotSnapshot& snapshot) = 0;
    virtual ControlOutput update(
        const RobotSnapshot& snapshot,
        double dt) = 0;
    virtual void stop() noexcept = 0;
};
```

具体任务可以包括：

```text
GravityFreeTask
GravityLockTask
JointImpedanceTask
PosVelTrajectoryTask
ControlledExitTask
```

`RuntimeCore` 只负责：

- 状态机；
- 当前任务生命周期；
- 周期调用；
- 命令仲裁；
- Watchdog；
- 位置、速度、温度等安全检查；
- 故障后的安全失能。

控制公式继续放在 `WIT_control`。何时允许控制器切换、是否回零和故障后如何退出，继续由 `WIT_runtime` 决定。

## 9. Runtime API 建议

现有 `WIT_RPC/1` 可以保留兼容，新能力可逐步引入 `WIT_RPC/2`：

### 9.1 状态接口

- 产品 ID 和配置哈希；
- runtime 状态与 fault；
- 全关节原子快照；
- 时间戳和状态序号；
- 当前控制租约；
- 当前控制模式；
- backend 能力。

### 9.2 命令接口

- 原子整臂命令，而不是逐关节分散发送；
- 命令序号和目标时间戳；
- 获取、续约和释放控制租约；
- 启动、停止和切换控制任务；
- 急停、受控停止和失能；
- 区分普通运动命令与厂商参数维护命令。

ROS2、Web、Vision 和 Commissioning 应复用同一个客户端库，避免各自重新解析协议。

## 10. ROS2 与视觉抓取链路

MoveIt 2 是机械臂的通用规划能力，应放在 `WIT_ros2`，而不是某个相机目录。视觉只是它的
一个目标来源；手动控制、离线任务、产线流程和其他上层应用同样可以使用 MoveIt 2。
`WIT_vision` 只保留相机、感知、坐标转换和抓取协调，通过 ROS2 接口提交目标。

推荐的视觉抓取数据流：

```text
相机
  → YOLO 目标检测
  → GraspNet 抓取候选
  → 相机坐标转换到 base_link
  → 抓取协调状态机
  → MoveIt 规划与碰撞检查
  → ros2_control
  → WIT_RPC
  → witd
  → IMotorBackend
  → 真实电机
```

建议 `WIT_vision` 内部继续按以下职责拆分：

```text
WIT_vision/
├── camera/              # 相机驱动和图像采集
├── yolo/                # 目标检测
├── graspnet/            # 抓取候选生成
├── wit_vision/
│   ├── calibration/     # 手眼标定
│   ├── geometry/        # 坐标变换
│   ├── grasping/        # 候选过滤和选择
│   └── runtime/         # 上层 runtime/ROS 客户端
└── grasp_coordinator/   # 抓取任务状态机
```

视觉进程不得拥有电机设备；抓取协调器只发送任务目标或规划结果。

## 11. 仿真适配原则

URDF、MuJoCo 和 RViz 的职责不同：

- URDF/Xacro：机器人几何、关节和惯性等模型描述；
- RViz：ROS 数据和规划结果的可视化，不是动力学仿真器；
- MuJoCo：接触、惯性、执行器和动力学仿真；
- Isaac Sim：基于 USD/PhysX 的高保真仿真和视觉合成。

不要求所有文件完全相同，但必须保证以下产品事实一致：

- 关节名称和顺序；
- 关节轴和原点；
- 位置、速度和力矩限制；
- 质量、质心和惯性；
- TCP 和夹爪映射。

MuJoCo 和 Isaac 的专用文件只保存仿真器特有参数，其余参数应从 `WIT_description` 和 resolved profile 生成或进行 CI 一致性校验。

## 12. Platform 目录原则

不建议每个模块都建立自己的 `platform/`。

平台差异只应出现在少数边界：

- 串口、CAN、厂商 SDK：`WIT_core`；
- Windows/Linux 线程、socket 和进程差异：`WIT_runtime` 的小型 OS 适配层；
- ROS2、MuJoCo、Isaac：各自模块内部；
- 路径和设备选择：统一配置解析器。

`WIT_control`、`WIT_pinocchio` 和视觉几何算法等纯计算模块，不应出现 Windows/Linux 业务分支。

## 13. 实时线程建议

后续需要提升实时性时，建议使用以下边界：

```text
RPC/Web/ROS线程（普通优先级）
        ↓ 命令邮箱或有界队列
控制周期线程（高优先级）
        ↓
IMotorBackend
        ↓
厂商SDK接收线程或CAN接收线程
```

控制周期线程中不应执行：

- YAML/JSON 解析；
- 动态加载配置；
- 网络阻塞；
- 大量日志格式化；
- 用户交互；
- 无界内存分配。

实时线程调度策略应在完成周期抖动测量后再设置，不应只依靠提高线程优先级解决架构问题。

## 14. 分阶段迁移计划

### 阶段 0：统一配置

- 增加 `resolve_profile.py`；
- C++、Python、Web 和 Commissioning 使用同一个 resolved profile；
- 删除通用模块中的 DM 默认事实；
- 在二进制中嵌入产品 ID 和配置哈希；
- 增加 DM/Panthera 配置一致性测试。

### 阶段 1：拆分 `witd_main.cpp`

- 分离 CLI、bootstrap、RPC、runtime 和调试任务；
- 保持协议和控制行为不变；
- 每次移动后运行现有 C++ 测试和离线 FK 测试。

### 阶段 2：控制任务抽象

- 增加 `IControlTask` 和 `ControllerRunner`；
- 将重力补偿改为控制任务实现；
- 再迁移阻抗、轨迹和受控退出。

### 阶段 3：统一客户端和 RPC

- 提取 C++/Python 客户端；
- 增加整臂原子命令、序号、时间戳和配置校验；
- Web、ROS2、Vision 共用协议实现。

### 阶段 4：仿真和新协议

- 统一真机、MuJoCo 和 Isaac 的高层命令语义；
- 添加 CANopen backend；
- 使用自动测试验证关节、模型、限位和控制模式一致性。

### 阶段 5：实时性优化

- 测量 200 Hz 周期抖动；
- 隔离 RPC 与控制线程；
- 根据测量结果设置线程优先级、CPU 亲和性和内存策略。

## 15. 验收标准

架构调整完成后，应满足：

- [ ] 任意时刻只有一个进程持有一条真实电机总线；
- [ ] Web、ROS2、Vision 不包含厂商 SDK 或串口写入；
- [ ] `active.yaml` 是唯一产品组合入口；
- [ ] Python 和 C++ 报告相同的产品 ID 与配置哈希；
- [ ] Panthera 构建中不存在隐式 DM URDF、限位或标定回退；
- [ ] `witd_main.cpp` 只负责进程启动和对象组装；
- [ ] Runtime 可以通过统一接口切换不同控制任务；
- [ ] ROS2 命令以整臂原子方式交给 runtime；
- [ ] 仿真和实机共享关节名称、坐标约定和控制语义；
- [ ] CANopen 可以作为新 backend 加入，而不修改 Web、ROS2 和视觉业务；
- [ ] 所有离线测试和硬件边界测试通过。

## 16. 当前安全状态

当前 Wit_Rebot_HT 配置中：

- `configs/robots/Wit_Rebot_HT_v1.yaml` 的 `hardware_profile.validated` 仍为 `false`；
- `configs/calibrations/Wit_Rebot_HT_arm.yaml` 的 `validated` 仍为 `false`；
- 只有部分关节零位数据完成实机记录；
- 夹爪电机角度到指尖行程的映射尚未确认。

因此，即使软件架构调整完成，也不应默认自动使能机械臂。必须先完成各轴方向、机械零位、编码器零位、夹爪映射和安全限位确认。

## 17. 相关文档

- `docs/ARCHITECTURE_ZH.md`
- `docs/SIMULATION_ROS2_INTEGRATION_ZH.md`
- `WIT_runtime/README.md`
- `WIT_ros2/docs/ARCHITECTURE_ZH.md`
- `WIT_PINOCCHIO_ADAPTATION_PLAN_ZH.md`

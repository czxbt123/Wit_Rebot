# WIT_mujoco 架构说明

## 1. 模块定位

`WIT_mujoco` 是独立的 MuJoCo 物理仿真后端，负责模型装载、共享场景组合、关节位置控制、
动作示例和本机 TCP 控制服务。它不启动 ROS2、MoveIt、RViz，也不访问 USB、CAN 或真机。

当前支持两个产品：

| 产品 ID | 默认模型 | 其他模型 |
|---|---|---|
| `wit_rebot_ht_v1` | `scene` | 无 |
| `dm_rebot_v1` | `colored` | `stl`、`kinematic`、`simple` |

产品差异由 `config/Wit_Rebot_{HT,DM}.yaml` 登记，通用代码不按产品复制。

## 2. 目录职责

```text
WIT_mujoco/
├── config/
│   ├── Wit_Rebot_{HT,DM}.yaml       # 模型、环境、Mesh 搜索根和必要关节
│   ├── Wit_Rebot_DM/           # DM 关节映射
│   └── actions/                # Home、正弦和多点轨迹参数
├── models/
│   ├── common/wit_workcell.xml # 共享地面、桌面、物体、灯光和相机
│   └── Wit_Rebot_{HT,DM}/      # 产品 MJCF
├── examples/actions/           # 六个可远程调用的动作脚本
├── wit_mujoco/
│   ├── registry.py             # 产品发现、MJCF 与共享环境组合
│   ├── cli.py                  # list/validate/run/serve
│   ├── interactive.py          # 单终端动作菜单
│   ├── control.py              # 初始姿态保持
│   ├── actions/                # 轨迹、控制器、运行器、TCP 服务和客户端
│   └── bridge/protocol.py      # TCP 消息版本和产品校验
└── tests/                      # 注册、模型、控制、轨迹和服务测试
```

Wit_Rebot_HT 的视觉 Mesh 不在本目录复制。`registry.py` 根据产品配置从顶层
`WIT_description` 建立文件名索引，将 Mesh 字节交给 MuJoCo，同时把
`models/common/wit_workcell.xml` 合并进机器人 MJCF。

## 3. 三条执行链路

### 3.1 直接运行

```text
CLI run → registry.load_model → MjModel/MjData
        → PoseHoldController（可用 --passive 关闭）
        → mj_step → 查看器或无界面结束
```

默认控制为重力补偿加初始姿态保持；`--passive` 才是无控制自然动力学。

### 3.2 交互菜单

```text
python -m wit_mujoco
  → interactive.py 选择产品和动作
  → 自动选择空闲本机端口并启动控制服务线程
  → 动作脚本通过 ActionClient 发命令
  → 动作结束后返回菜单
```

MuJoCo 使用模块入口或安装后的 `wit-mujoco` 命令，不在仓库根目录增加含义模糊的快捷脚本。

### 3.3 常驻控制服务

```text
动作客户端 / witd MuJoCo Motor Backend
           → TCP JSON Lines（默认 127.0.0.1:9765）
           → LocalControlServer 请求队列
           → 拥有 MjData 的仿真主线程
           → MotorCommandController（witd）或 JointPositionController（旧动作例程）
           → position/velocity/effort/接触状态响应
```

服务使用 `WIT_MUJOCO/1`、schema version 1，并校验 `product_id`。实现的命令包括
`hello`、`status`、`state`、`exchange`、`motor_exchange`、`motor_state`、
`set_target`、`set_gripper`、控制开关、场景/机械臂/物体复位、物体状态和接触查询。

`motor_exchange` 是生产控制链路：`witd` 每周期把 J1～J7 的 MIT、POS_VEL、
速度或失能命令原子发送到 MuJoCo，并取回位置、速度、力矩和使能状态。
MIT 力矩严格按 `Kp(qd-q)+Kd(dqd-dq)+tau_ff` 计算，不在仿真端额外加入
`qfrc_bias`，避免与 Pinocchio 重力前馈重复补偿。

## 4. 控制与坐标约定

- 六个主关节由 MJCF 关节名定位，命令和反馈单位为 rad、rad/s、N·m。
- Panthera-HT 动态夹爪公开坐标为单指开度：`0.0 m` 闭合、`0.04 m` 张开。
- 仿真物理步长来自 MJCF；查看器帧率只决定画面同步频率，不改变物理步长。
- TCP 默认仅绑定回环地址。上层 ROS2、视觉和 Web 仍连接 `witd` 的
  `WIT_RPC/1`，不应直接绕过 `witd` 控制 MuJoCo 电机。

## 5. 模块边界

| 能力 | 所属目录 |
|---|---|
| 规范 URDF、视觉与碰撞 Mesh | `WIT_description/` |
| MuJoCo 模型、物理、接触和动作服务 | `WIT_mujoco/` |
| ROS2、MoveIt、MockSystem 和真机 runtime 适配 | `WIT_ros2/` |
| Isaac Sim USD、PhysX 和 UDP 控制 | `WIT_isaac_sim/` |
| 唯一真机硬件所有者 | `WIT_runtime/witd` |

推荐链路为：

```text
ROS2 / Web / Vision / Commissioning
              ↓ WIT_RPC/1 :8765
             witd
              ↓ IMotorBackend / WIT_MUJOCO/1 :9765
         MuJoCo physics
```

MuJoCo 只替换真实电机后端；`witd` 仍是唯一控制状态机和上层 API 所有者。

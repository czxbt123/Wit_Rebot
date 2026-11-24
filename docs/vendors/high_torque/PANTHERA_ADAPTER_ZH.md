# 高擎 Panthera-HT 电机适配说明

本文记录 WIT 对高擎 Panthera-HT 的接入边界、官方资料来源、产品参数和实机验证
顺序。它不是“已经完成实机认证”的声明；所有厂家参考参数在本机完成逐轴验证前都
保持非活动状态。

## 1. 适配边界

高擎链路与 DM 紧凑 CAN 帧不同。官方 SDK 的实际链路为：

```text
WIT_web / ROS2 / commissioning tools
                  │ WIT_RPC/1
                  ▼
              witd runtime
                  │ IMotorBackend
                  ▼
       HighTorque/Panthera backend
                  │ USB CDC，4,000,000 baud
                  ▼
        高擎 USB-CAN-FD 通信板
                  ▼
              J1 ... J7
```

职责约束：

- `WIT_core` 只实现厂家后端、协议单位换算和反馈归一化。
- `WIT_runtime` 仍是唯一硬件所有者，负责控制周期、Watchdog、状态机和安全退出。
- `WIT_control`、`WIT_pinocchio` 只消费统一关节状态，不依赖高擎 SDK。
- `WIT_web` 和 `WIT_ros2` 只连接 `witd`，不得直接打开 `/dev/ttyACM*`。
- 一台机械臂对应一个 `witd` 进程和一个本机 RPC 端点；多机械臂通过不同端口区分。

这样更换电机厂家时，FK/IK、重力模型、轨迹规划、Web 和 ROS2 的主体不需要重写。

## 2. 官方资料基线

本次审查使用以下官方仓库：

- [Panthera-HT_Main](https://github.com/HighTorque-Robotics/Panthera-HT_Main)：产品与仓库索引。
- [Panthera-HT_SDK](https://github.com/HighTorque-Robotics/Panthera-HT_SDK)：电机通信与 C++/Python API；审查提交 `c3c2831`。
- [Panthera-HT_Host](https://github.com/HighTorque-Robotics/Panthera-HT_Host)：上位机和产品配置；审查提交 `7489856a`。
- [Panthera-HT_ROS2](https://github.com/HighTorque-Robotics/Panthera-HT_ROS2)：ros2_control、控制器与接口；审查提交 `afcdc214`。
- [Panthera-HT_Model](https://github.com/HighTorque-Robotics/Panthera-HT_Model)：机械模型源文件；审查提交 `0d81e76c`。
- [Panthera_HT_SDK_Extensions](https://github.com/HighTorque-Robotics/Panthera_HT_SDK_Extensions)：应用示例；审查提交 `3a8ad16d`。
- [Panthera-HT_RoboTwin](https://github.com/HighTorque-Robotics/Panthera-HT_RoboTwin)：仿真数据采集；审查提交 `b90dc1b`。

高擎模型的上游 MIT 许可声明保留在
[`Panthera_HT_kinematics.urdf`](../../../WIT_description/urdf/Panthera_HT_kinematics.urdf) 的文件头。
`Panthera_HT_SDK_Extensions` 根目录未发现统一许可证，因此本项目不复制其中代码；
只把它当作功能设计参考。RoboTwin 不包含真机电机控制实现，也不进入硬件链路。

## 3. 厂家产品事实

官方 follower 配置给出的 7 轴电机布局为：

| 关节 | CAN ID | 电机型号 |
|---|---:|---|
| J1 | 1 | `5047_36_2`（本机） |
| J2 | 2 | `6056_36` |
| J3 | 3 | `6056_36` |
| J4 | 4 | `5047_36_2`（本机） |
| J5 | 5 | `4438_30` |
| J6 | 6 | `4438_30` |
| J7 夹爪 | 7 | `3536_32` |

官方 follower 示例的 J1/J4 使用 `5047_36`。本机确认使用 `5047_36_2`，SDK 采用对应的力矩换算系数 `0.8030`。

厂家六轴参考力矩上限为 `[21, 36, 36, 21, 10, 10] N·m`。官方 Host 的机械范围
为 `[-2.4, 0, 0, -1.6, -1.7, -2.5]` 到
`[2.4, 3.2, 4.0, 1.6, 1.7, 2.5] rad`；官方 ROS2 为容纳零点附近的小负反馈，
把 J2/J3 软件下限放宽到 `-0.1 rad`。本项目必须把“机械硬限位”和“反馈容差”分开
配置，不能把容差误当作机械可运动范围。

J7 的 `rad -> m` 夹爪映射还需要用本机夹爪行程实测标定，不能直接把厂家示例中的
`0.01 m/rad` 当作最终产品参数。

## 4. 统一接口映射

高擎 SDK 采用“先为各电机写目标，周期末统一发送”的批处理模型。WIT 后端也必须
遵循这一点，不能在一个周期内为 7 个电机分别发送 7 个串口包。

| WIT 运动接口 | 高擎 SDK/协议语义 |
|---|---|
| POS_VEL | 位置 + 速度 + 最大力矩，命令 `0x90` |
| MIT | 位置 + 速度 + 力矩前馈 + Kp + Kd，命令 `0xB0` |
| VELOCITY | 速度，命令 `0x81` |
| set zero | 设置零点，命令 `0x01` |
| store parameters | 保存配置，命令 `0x02` |
| stop / brake | 停止 `0x03` / 刹车 `0x04`，由退出策略选择 |
| clear error | 复位 `0x08`，须在厂家语义确认后使用 |

反馈必须归一化成 WIT 的 `MotorFeedback`。厂家 `state2` 反馈只有 ID、模式、故障、
位置、速度和力矩，没有 MOS/电机温度；缺失温度必须报告为不可用，不能伪造成 0°C。

## 5. 构建可选高擎后端

高擎 SDK 默认不参与构建，所以普通 DM 构建不会被新依赖污染。需要
高擎后端时，先单独克隆官方 SDK，再显式开启选项：

```bash
sudo apt install libserialport-dev libyaml-cpp-dev libglib2.0-dev

git clone https://github.com/HighTorque-Robotics/Panthera-HT_SDK.git \
  /absolute/path/Panthera-HT_SDK
git -C /absolute/path/Panthera-HT_SDK checkout \
  c3c2831ea7f3779d5f5d4fce562440b5731aed44

cmake -S . -B build/panthera-ht \
  -DWIT_WITH_HIGH_TORQUE=ON \
  -DWIT_HIGH_TORQUE_SDK_SOURCE_DIR=/absolute/path/Panthera-HT_SDK/panthera_cpp/motor_cpp \
  -DPython3_EXECUTABLE="$PWD/miniforge3/envs/wit-pinocchio/bin/python" \
  '-DCMAKE_PREFIX_PATH=/home/baitian/WIT_rebot/miniforge3/envs/wit-pinocchio/lib/python3.11/site-packages/cmeel.prefix;/opt/ros/humble' \
  -DWIT_ROBOT_PROFILE="$PWD/configs/robots/panthera_ht_v1.yaml" \
  -DWIT_CALIBRATION_PROFILE="$PWD/configs/calibrations/panthera_ht_arm.yaml" \
  -DWIT_GRAVITY_PROFILE="$PWD/configs/controllers/panthera_ht/gravity.yaml" \
  -DWIT_MIT_PROFILE="$PWD/configs/controllers/panthera_ht/mit.yaml" \
  -DWIT_POSVEL_PROFILE="$PWD/configs/controllers/panthera_ht/posvel.yaml" \
  -DWIT_SAFETY_PROFILE="$PWD/configs/controllers/panthera_ht/safety.yaml" \
  -DWIT_DEPLOYMENT_PROFILE="$PWD/configs/deployments/panthera_ht_linux.yaml" \
  -DWIT_DEFAULT_URDF_PATH="$PWD/WIT_description/urdf/Panthera_HT_kinematics.urdf"
cmake --build build/panthera-ht -j
```

官方 SDK 配置通过 `--vendor-config` 传给后端，而不是塞进通用机器人
profile：

```bash
./build/panthera-ht/WIT_runtime/witd \
  --serve --instance-id panthera_ht --backend high_torque \
  --vendor-config "$PWD/configs/vendors/high_torque/panthera_ht_follower_sdk.yaml" \
  --rpc-host 127.0.0.1 --rpc-port 8766
```

官方 MIT 增益和重力比例已经迁入 Panthera controller profile。当前
`configs/active.yaml` 可用于人工确认下的调试和实机测试；整机配置仍保留
`validated: false`，表示尚未达到无人值守、自动使能或量产安全验证条件。

## 6. Web 多机械臂连接

Web 不加载任何厂家 SDK。分别启动两个 `witd` 后，通过环境变量配置端点：

```bash
export WITD_ENDPOINTS='dm_arm=127.0.0.1:8765,panthera_ht=127.0.0.1:8766'
cd WIT_web
./start_ubuntu.sh
```

“连接与诊断”页会显示 runtime 名称和厂家后端。切换 runtime 时 Web 会先断开上一
连接，避免一个浏览器同时发命令给两台机械臂。硬件所有权始终留在各自 `witd` 中。

## 7. ROS2 接入

ROS2 只实现 `witd` 的适配层，不另写高擎驱动。建议统一提供：

- `MoveToJoint`：6 轴关节目标和速度/加速度比例。
- `MoveToPose`：XYZ+RPY，并区分关节空间或笛卡尔路径。
- `Enable`、`GoZero`、`GripperControl`。
- `joint_states`：统一的位置、速度和力矩反馈。

厂家 ROS2 示例的控制器周期为 100 Hz、状态发布为 50 Hz。这只是上游默认值，不是
电机极限；WIT 的实际周期仍由 `witd` 配置和通信测量结果决定。

## 8. 实机验证顺序

高擎后端第一次上电必须按以下顺序推进：

1. 仅打开串口并读取板卡/电机版本，不发送运动命令。
2. 失能状态扫描 J1~J7，确认 ID、型号、方向和反馈单位。
3. 单轴、低力矩、低速度验证 stop/brake/reset/timeout。
4. 单轴分别验证 POS_VEL、VELOCITY、MIT，确认 `activate()` 的厂家实际语义。
5. 逐轴确认零位、软限位、力矩上限和退出策略。
6. 六轴低速联动，验证批处理只在周期末发送一次。
7. 最后接入重力前馈、Pinocchio、Web 和 ROS2。

任何一步出现方向相反、反馈超时、持续振荡或无法刹车，都应立即断电并停在当前验证
阶段，不能通过扩大限位或增益掩盖问题。

## 9. 厂家参考控制参数

官方 ROS2 MIT 示例给出的初始参考为：

```yaml
kp: [12.0, 30.0, 30.0, 6.0, 6.0, 3.0]
kd: [1.5, 2.4, 2.4, 0.6, 0.6, 0.3]
```

控制形式为 `tau = gravity(q) + Kp * (qd - q) + Kd * (dqd - dq)`。这些值现已
迁入 Panthera 专属 MIT profile，作为官方机械臂的默认轨迹参数；它们不会覆盖 DM
profile。负载、工具、零点或机械结构变化后仍需重新验证。

### 9.1 重力补偿、摩擦补偿和阻尼的区别

Panthera SDK 中常见的两个示例是：

1. 纯重力补偿：`tau = G(q)`，下发的 `Kp=0`、`Kd=0`；
2. 重力+摩擦补偿：`tau = G(q) + Fc*sign(v) + Fv*v`。

第二种的 `Fv` 是粘性摩擦的前馈抵消项，不等于保护退出时的
固件阻尼模式，也不等于 MIT 轨迹中的 `Kd*(vd-v)`。当前
`panthera_ht/gravity.yaml` 对齐第一种纯重力示例；厂家摩擦示例明确
标注 `Fc/Fv` 需要对具体机器人辨识，因此没有把其建议初值冒充为实机已
标定参数。

### 9.2 POS_VEL 参数边界

高擎 `pos_vel_MAXtqe` 命令只传入目标位置、速度和最大力矩，不传入
Kp/Kd。已迁移的厂家参数为：

- 六轴速度上限：`[1, 1, 1, 1, 1, 1] rad/s`；
- 六轴最大力矩：`[21, 36, 36, 21, 10, 10] Nm`；
- SDK 基础示例运动速度：`[0.5, 0.5, 0.5, 0.5, 0.5, 0.5] rad/s`。

前两项作为硬件能力保存在 `configs/robots/panthera_ht_v1.yaml`；主机端
偏置关闭状态和厂家来源保存在 `configs/controllers/panthera_ht/posvel.yaml`。
实际轨迹速度可以低于 1 rad/s，不应为了对齐上限强制每次使用最大速度。

### 9.3 两种控制公式的统一边界

厂家示例中看起来存在两种实现，但它们不是两套运动学或两套重力模型：

1. `drive_side`：下发 `qd/vd/Kp/Kd/tau_ff`，由电机计算 PD；
2. `host_side`：主机计算 `Kp*(qd-q)+Kd*(vd-v)`，电机侧 Kp/Kd 置零，完整结果
   通过力矩前馈通道下发。

WIT 用 `configs/controllers/*/mit.yaml` 的 `pd_execution` 选择执行边界。官方
Panthera ROS2 MoveIt MIT 链路采用 `drive_side`：电机接收厂家默认 Kp/Kd，主机
计算并叠加 `G(q)`；官方柔顺阻抗示例采用 `host_side`。当前 Panthera 产品 profile
对齐前者，两种执行方式仍调用同一个 `WIT_pinocchio` 模型。模型接口已经覆盖
`g`、`M`、`C`、`C*qd`、`M*qdd`、非线性项和 RNEA。

产品之间允许变化的只有：

- URDF、受控关节和末端 frame；
- 电机方向、零偏、减速比与力矩单位换算；
- Kp/Kd、重力前馈比例、摩擦/偏置、力矩和安全限位；
- PD 的执行位置与底层命令编码。

FK/IK、Jacobian、动力学公式、轨迹生成和上层 API 不得按厂家复制。夹爪 J7 不参与
六轴机械臂的 IK/动力学矩阵，由独立夹爪映射和命令接口管理。

## 10. 速度反馈尖峰保护

厂家 `state2` 的速度量化分辨率为 `2π/4000 rad/s`，位置分辨率为
`2π/10000 rad`。实机低速 POS_VEL 测试中观察到过孤立的速度估计尖峰；厂家 Host
和 ROS2 会发布这个速度，但不会因为单个样本越线而主动失能。

WIT 保留更严格的主机保护，同时避免单帧误杀：

- 编码器位置差分速度达到硬限位 2 倍时立即 fault；
- 未达到 2 倍的近阈值位置差分速度，必须连续 3 个新样本越线才 fault；
- 厂家上报速度同样必须连续 3 个新样本超过硬限位才 fault；
- 正常样本会立即清零连续计数，不使用滑动平均掩盖持续超速；
- SDK 状态缓存必须连续读取两次且序号、时间戳一致，避免拼接两个反馈包的字段；
- fault 信息同时记录厂家速度、位置差分速度、连续计数和两种采样间隔。

这只给近阈值的量化噪声增加最多 3 个反馈样本的确认时间；达到 2 倍限值的真实位置
突变仍会立即 fault。它不会修改 `hard_speed_limit_rad_s`，也不会关闭反馈超时、位置
限位、故障码、Watchdog 或刹车保护。

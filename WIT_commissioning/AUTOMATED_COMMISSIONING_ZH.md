# WIT 机械臂自动化调试流程

本文给出从单关节到六轴机械臂的推荐调试顺序。目标是让每一级测试只在前一级通过后进入实机范围，避免同时修改电机内部参数、主机 MIT 参数、重力前馈和机械零位而无法定位问题。

> **实机风险**：本文带“实机”的步骤会使能电机。测试前必须托住机械臂、清空工作区、准备硬件断电，并确认没有 Web、ROS2 或其他 `witd` 进程占用同一设备。当前系统没有自碰撞检测。

## 1. 参数和软件边界

控制链路如下：

```text
Python 调试入口
        ↓ 启动/菜单/配置
C++ witd（唯一硬件所有者）
        ↓ 200 Hz 控制、安全状态机、日志
WIT_core → WIT USB2CAN → 电机
```

主要参数只在以下位置维护：

| 内容 | 文件 |
|---|---|
| 调试频率、轨迹时间 | `WIT_commissioning/config/commissioning.yaml` |
| 默认MIT增益、重力比例、方向补偿和到位积分 | `configs/controllers/mit.yaml` |
| 重力比例和力矩限幅 | `configs/controllers/gravity.yaml` |
| 安全速度、温度和关节限位 | `configs/controllers/safety.yaml` |
| 方向与零偏标定 | `configs/calibrations/development_arm.yaml` |
| 电机内部环建议值 | `configs/controllers/motor_defaults.yaml` |

`mit.yaml` 中的 MIT `Kp/Kd` 是主机侧 MIT 参数，不是电机 Flash 内部位置环参数。自动调试不会写入电机 Flash；内部环参数只能在记录原值后通过 Web 参数中心人工修改和保存。

## 2. 验收概念

调试时必须区分三类结果：

- **跟踪误差**：目标关节角与编码器反馈之差。
- **编码器-FK误差**：编码器角度经过 URDF/Pinocchio 算出的末端误差，只能验证软件模型和控制结果。
- **真实TCP精度**：必须由千分表、激光跟踪、视觉或其他外部测量设备验证。

编码器-FK结果不能证明真实TCP达到 `0.2 mm`。当前调试目标为外部测量重复定位最大半径不超过 `0.2 mm`，每个目标至少采集10次。

## 3. 调试顺序总览

```text
构建与离线测试
      ↓
MeshCat FK/IK仿真
      ↓
失能通信与反馈检查
      ↓
单关节方向/零位/重力检查
      ↓
J3/J4 MIT往复与参数整定
      ↓
六轴重力补偿
      ↓
POS_VEL整机关节与IK测试
      ↓
MIT整机关节与IK测试
      ↓
多次往返 + 外部TCP重复性验收
```

任一级发生振荡、反馈超时、温升异常、方向错误、线束干涉或无法安全返回时，停止升级测试。

## 4. 构建与软件回归

在项目根目录执行：

```bash
cd /home/baitian/WIT_rebot

cmake --build build/cpp-pinocchio-fresh \
  --target witd wit_mit_j4_tuner wit_runtime_test -j2

ctest --test-dir build/cpp-pinocchio-fresh --output-on-failure \
  -R 'wit_runtime_test|wit_control_test|wit_pinocchio_test'
```

要求三个 C++ 测试全部通过。只验证周期调度时可运行：

```bash
./build/cpp-pinocchio-fresh/WIT_runtime/witd --self-test
```

目标频率应接近 `200 Hz`，`deadline_misses` 应为 `0`。

## 5. MeshCat离线FK/IK

```bash
python WIT_commissioning/console/kinematics_console.py
```

- 选择 `1`：输入 J1～J6 角度（度），检查 FK 和模型姿态。
- 选择 `2`：输入 XYZ 或 XYZ+RPY；XYZ单位为米，RPY单位为弧度。
- 仿真中输入 `z` 返回上一级。

已验证的仿真输入示例：

```text
0.25 0 0.25 0 0 0
0.3 0.2 0.2 0 0 0
```

第二个姿态会产生较大的关节变化，约为
`[59.7°, -87.3°, -20.6°, -66.7°, 59.7°, 0°]`。在完成线束、自碰撞和关节余量检查前，只用于仿真，不直接作为首次实机目标。

## 6. 失能通信检查

确保 Web 和其他控制程序已经退出：

```bash
pgrep -af 'witd|kinematics_console|gravity_console|mit_j4_autotune'
fuser -v /dev/ttyACM0
```

然后执行只读探测：

```bash
./build/cpp-pinocchio-fresh/WIT_runtime/witd \
  --probe-disabled --device /dev/ttyACM0 --baud 921600
```

通过条件：

- J1～J7均有反馈；
- 所有关节 `status=0`；
- 没有反馈超时或串口异常；
- 该步骤没有使能任何电机。

## 7. 单关节重力补偿检查（实机）

```bash
python WIT_commissioning/console/gravity_console.py
```

选择 `2`，一次只输入一个关节，例如 `4`。第一次建议关闭CSV，人工确认以下现象：

- 使能后关节没有突然跳动；
- 托动方向与模型方向一致；
- 松手后不会快速坠落或持续加速；
- 没有高频振荡、异常声音和快速温升。

若重力方向错误，先检查 `development_arm.yaml` 的 `direction` 和机械零位，不能用提高 `Kp` 掩盖方向错误。若不同姿态下补偿比例都偏大或偏小，再小步调整 `gravity.yaml` 的 `tau_scale`。

退出方式：

- `q`或第一次 `Ctrl+C`：执行受控回位后失能；
- 第二次 `Ctrl+C`：立即失能；
- 通信、温度、速度或反馈故障：立即失能，不执行运动回位。

## 8. 单关节MIT自动调参（实机）

当前 Python 自动入口针对 J4：

```bash
python WIT_commissioning/tuning/mit_j4_autotune.py
```

运行流程：

1. 首先失能读取反馈并打印计划；
2. 直接按回车确认后才使能；
3. J1/J2/J3/J5/J6使用POS_VEL保持启动位置；
4. J4以 `200 Hz` 在 `-0.1 rad ↔ -0.5 rad` 间执行最小jerk往复；
5. 每个端点保持并分析稳态误差、过冲、振荡、速度和力矩；
6. 每轮只在硬边界内小步调整 `Kp/Kd/重力比例/方向偏置`；
7. 正常结束返回启动姿态并失能，CSV保存到 `logs/witd/`。

初值和边界位于 `commissioning.yaml` 的 `mit_j4_autotune`。C++调参器底层也支持J3的固定端点 `-0.1 rad ↔ -0.4 rad`，但当前 Python 菜单尚未暴露J3选择；在统一入口完成前不建议手写长命令绕过配置。

调参判断顺序：

1. 先确认方向、零位和重力前馈符号；
2. `Kp`主要影响静态误差和刚度；
3. `Kd`主要抑制过冲与振荡；
4. `tau_scale`补偿随姿态变化的重力；
5. 固定偏置只补偿小范围方向相关摩擦，不能替代动态重力模型；
6. 抓取负载改变后，应更新负载模型或重新验证，而不是无限提高增益。

高频振荡时立即停止测试。优先降低 `Kp`，再检查 `Kd`、反馈噪声、命令频率、线束摩擦和机械间隙。

## 9. 六轴重力补偿（实机）

单关节逐一通过后，再运行：

```bash
python WIT_commissioning/console/gravity_console.py
```

选择 `1` 启动J1～J6。先托住机械臂，在多个中间姿态缓慢移动检查补偿效果。不要只在数学零位判断重力参数：零位若受到线束顶压，会产生额外外力和静摩擦。

调试时可以开启CSV；正常使用应关闭CSV，减少磁盘和日志线程开销。

## 10. POS_VEL整机运动学（先仿真、后实机）

先运行无硬件验收：

```bash
python WIT_commissioning/checks/posvel_kinematics_check.py \
  --rate-hz 200 --dx 0.005 --dy 0 --dz 0 \
  --move-duration-s 3 --settle-s 1 --velocity-limit 0.05
```

显示 `PASS` 后运行交互终端：

```bash
python WIT_commissioning/console/kinematics_console.py
```

选择 `3` 进入POS_VEL实机模式。建议按以下顺序测试：

```text
state
j 0 -2 -5 2 0 0
d 0.005 0 0
p 0.25 0 0.25 0 0 0
home
```

每个目标都会先打印FK/IK计划；只有输入 `y` 才会运动。先用小关节变化和5 mm相对位移，再进入绝对IK目标。

通过条件：

- 方向和轨迹正确；
- 无碰撞、线束拉扯和限位逼近；
- `measured_rate_hz`接近200且无持续deadline miss；
- 目标端点稳定，错误不是持续增大；
- 正常结束可以受控回位并最终失能。

## 11. MIT整机运动学（实机）

只有POS_VEL完整通过后，再次运行运动学终端并选择 `4`。

当前MIT配置为200 Hz，通用参数统一来自 `configs/controllers/mit.yaml`：

```yaml
kp: [40.0, 60.0, 100.0, 18.0, 15.0, 15.0]
kd: [3.0, 4.0, 5.0, 2.0, 0.2, 0.2]
tau_scale: [0.0, 1.083, 1.027, 0.80, 0.0, 0.0]
negative_direction_bias_nm: [0.0, 0.0, 0.0, -0.070029, 0.0, 0.0]
positive_direction_bias_nm: [0.0, 0.0, 0.0, 0.05, 0.0, 0.0]
```

默认MIT还启用有界到位积分：运动时衰减，到位后按当前姿态重新学习剩余静态
负载误差。固定A/B端点角度修正仍只属于专项复测，不会注入普通MIT或手眼标定。

仍按“小关节目标 → 5 mm相对IK → 已仿真绝对IK”的顺序推进。首次不要直接运行大跨度第二目标。当前 `p 0.25 0 0.25 0 0 0` 已用于整机验证，但机械姿态、负载和线束布置变化后仍需重新检查。

J5/J6采用较低刚度和阻尼，以降低轻载末端轴的高频振荡。改变末端工具或抓取物体会改变惯量和重力，原参数不能自动保证相同精度。

## 12. 往返和重复定位测试

选择一个没有线束顶压、远离限位且不存在奇异性的中间姿态作为测试点。数学零位只作为安全回位点，不作为 `0.2 mm`精度验收点。

推荐流程：

1. 在安全起点和目标点之间往返至少10次；
2. 每次必须从相同方向接近目标，另行记录反向接近结果以分析回差；
3. 到位后等待速度稳定，再采集外部TCP坐标；
4. CSV格式为 `target_id,x_m,y_m,z_m`；
5. 使用外部测量模式验收：

```bash
python WIT_commissioning/checks/cartesian_repeatability_check.py \
  measurements.csv --measurement-source external --limit-mm 0.2
```

只有外部测量结果可用于实机重复定位结论。编码器-FK数据可用于定位控制问题：

```bash
python WIT_commissioning/checks/cartesian_repeatability_check.py \
  encoder_fk_samples.csv --measurement-source encoder_fk --limit-mm 0.2
```

如果编码器-FK重复性通过而外部测量不通过，优先检查：

- 关节零偏和方向；
- URDF连杆长度、关节轴和工具坐标；
- 减速器回差、结构柔性和底座固定；
- 线束外力；
- 负载质量、质心和惯量；
- 从不同方向接近造成的摩擦滞回。

## 13. 零位和线束处理

零位附近若线束顶住机械结构，会出现以下特征：

- 去程精度正常，回零误差明显增大；
- 提高 `Kp` 后电流、温升或振荡上升，但误差不能稳定消除；
- 手动整理线束后误差方向或大小改变。

此时不要继续提高增益。应当：

1. 重新固定线束并保留全工作空间运动余量；
2. 把数学零位保留为模型参考；
3. 单独标定一个线束不受力的安全回位姿态；
4. 精度测试选择中间工作姿态；
5. 修改 `zero_offset_rad` 前先确认它确实是传感器零偏，而不是外力造成的静态误差。

## 14. 退出与故障规则

| 操作/事件 | 行为 |
|---|---|
| `home` | 最小jerk回零并继续保持使能 |
| `z` | 安全回位、失能、返回上级菜单 |
| `q` | 安全回位、失能、退出程序 |
| 第一次 `Ctrl+C` | 请求安全回位并失能 |
| `stop`或第二次 `Ctrl+C` | 立即失能，不继续运动 |
| 通信/反馈/温度/速度异常 | 立即失能，不自动回位 |

紧急情况下应优先硬件断电，不等待软件回位。

## 15. 每次测试记录

建议每次参数变更只改一类参数，并记录：

```text
日期/机械臂编号：
固件与代码版本：
设备与波特率：
控制模式与频率：
负载质量/质心：
起点与目标：
Kp/Kd/tau_scale/偏置：
最大误差/稳态误差/过冲：
实测频率/deadline misses：
电机和MOS最高温度：
是否存在振荡/异响/线束干涉：
CSV路径：
外部测量方法与结果：
结论：PASS / FAIL / 仅供诊断
```

只有重复运行仍能通过的参数，才能合并到正式配置；一次偶然通过或只在单一姿态有效的固定偏置不能作为整机参数。

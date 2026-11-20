# WIT reBot 代码框架与参数调节指南

> 适用项目：WIT reBot V1 单臂系统  
> 当前分支：`czx_vision`  
> 整理日期：2026-11-15  
> 本文为语雀导入版，不依赖本机文件链接。

---

## 1. 项目目标

WIT reBot 采用统一 Monorepo 管理机械臂底层通信、控制算法、运动学、可视化、
调试工具、相机和视觉抓取代码。

项目遵守以下原则：

1. `witd` 是唯一可以直接拥有 USB/CAN/串口的实机进程。
2. Web、视觉、ROS2 和调试工具不能各自直接控制电机。
3. 控制参数只在 `configs/` 中维护，不在 C++ 源码中复制第二份常量。
4. 实机控制使用 C++；标定、调参和上层业务主要使用 Python。
5. 相机相关环境和代码集中在独立相机目录，方便以后替换相机。

---

## 2. 总体代码框架

```text
WIT_rebot/
├── configs/                 # 当前组合、产品、控制器、零位、负载和部署参数
├── docs/                    # 架构、构建和调参文档
│
├── WIT_core/                # 电机协议、USB2CAN、对象字典、公共类型
├── WIT_description/         # URDF、Mesh、惯量和坐标系
├── WIT_pinocchio/           # FK、IK、Jacobian、动力学和重力模型
├── WIT_control/             # 纯控制算法、minimum-jerk、重力控制
├── WIT_runtime/             # witd、200 Hz循环、安全和电机生命周期
├── WIT_commissioning/       # 实机测试、自动调参、标定和实验记录
├── WIT_visualization/       # MeshCat模型与坐标系显示
│
├── WIT_vision/              # 相机、内参、手眼标定和视觉抓取
├── WIT_web/                 # Web上位机
├── WIT_ros2/                # ROS2/MoveIt接口
├── WIT_mujoco/              # MuJoCo后端
└── WIT_isaac_sim/           # Isaac Sim后端
```

### 2.1 实机控制链路

```text
Web / Vision / ROS2 / Commissioning
                  │
           RPC / 调试启动器
                  │
       WIT_runtime / witd（唯一硬件所有者）
          ┌───────┼────────┐
          │       │        │
 WIT_control  WIT_pinocchio  WIT_core
  控制算法      FK/IK/重力    协议/USB2CAN
                  │
          WIT_description
             URDF模型
```

### 2.2 模块职责

| 模块 | 职责 | 是否直接访问硬件 |
|---|---|---|
| `WIT_core` | WIT协议、USB转CAN、对象字典、公共类型 | 由 Runtime 组合后访问 |
| `WIT_description` | URDF、Mesh、惯量、关节坐标系 | 否 |
| `WIT_pinocchio` | FK、IK、Jacobian、动力学、重力矩 | 否 |
| `WIT_control` | 控制律、轨迹过渡、重力控制 | 否 |
| `WIT_runtime` | 200 Hz循环、安全检查、使能/失能、命令发送 | 是，唯一入口 |
| `WIT_commissioning` | 调试菜单、自动调参、标定执行 | 通过 `witd` |
| `WIT_visualization` | MeshCat可视化 | 否 |
| `WIT_vision` | 相机、内参、手眼标定、抓取视觉 | 只读机械臂状态 |
| `WIT_web` | 上位机和参数中心 | 通过 RPC |
| `WIT_ros2` | ROS2消息和规划适配 | 通过 RPC |

---

## 3. 配置分层

根配置入口是：

```text
configs/active.yaml
```

该文件选择当前使用的机器人、实例零位、控制器、部署配置和调试配置。

| 配置层 | 目录 | 保存内容 |
|---|---|---|
| 产品事实 | `configs/robots/` | 电机型号、关节拓扑、限位、传动和URDF引用 |
| 实例标定 | `configs/calibrations/` | 当前机械臂方向、零位偏移和已验证参数 |
| 控制器 | `configs/controllers/` | MIT、POS_VEL、重力、摩擦和安全参数 |
| 末端负载 | `configs/payloads/` | 工具、相机、夹爪和物体的质量、质心、惯量 |
| 本机部署 | `configs/deployments/` | 串口、波特率、控制频率和日志目录 |
| 组合入口 | `configs/active.yaml` | 以上配置的当前选择路径 |

---

## 4. 参数应该在哪里调整

### 4.1 参数入口总表

| 调整内容 | 文件 | 修改后是否编译 |
|---|---|---|
| MIT位置刚度和阻尼 | `configs/controllers/mit.yaml` | 需要 |
| MIT重力前馈和方向补偿 | `configs/controllers/mit.yaml` | 需要 |
| MIT到位积分 | `configs/controllers/mit.yaml` | 需要 |
| POS_VEL全局静差补偿 | `configs/controllers/posvel.yaml` | 需要 |
| 重力补偿 | `configs/controllers/gravity.yaml` | 需要 |
| 温度、速度、位置安全限制 | `configs/controllers/safety.yaml` | 需要 |
| 电机内部三环建议值 | `configs/controllers/motor_defaults.yaml` | 程序不自动应用 |
| 关节方向和零位 | `configs/calibrations/development_arm.yaml` | 需要 |
| 串口、波特率和控制频率 | `configs/deployments/development_linux.yaml` | 建议重建 |
| 轨迹时间、速度和稳定时间 | `WIT_commissioning/config/commissioning.yaml` | 不需要 |
| 相机分辨率和帧率 | `WIT_vision/camera/geminiproplus/config/camera.yaml` | 不需要 |
| 标定板参数 | `WIT_vision/camera/geminiproplus/calibration/board.yaml` | 需重新标定 |
| 彩色相机内参 | `WIT_vision/camera/geminiproplus/calibration/intrinsics.yaml` | 不需要 |
| 手眼外参 | `WIT_vision/camera/geminiproplus/calibration/hand_eye.yaml` | 不需要 |
| 连杆、坐标系和关节轴 | `WIT_description/urdf/ReBot_Arm_WIT.urdf` | 需重新验证 |

### 4.2 `motor_defaults.yaml` 的作用

`configs/controllers/motor_defaults.yaml` 保存电机内部速度环和位置环的建议起点，
包括：

- `vel_kp`、`vel_ki`：电机内部速度环。
- `pos_kp`、`pos_ki`：电机内部位置环。
- `recommended_kp`、`recommended_kd`：主机 MIT 建议值。

该文件不会自动写入电机 Flash。需要通过 Web 参数中心人工读取、修改和保存。

如果要调整当前机械臂 MIT 运动效果，应优先修改 `mit.yaml`，不是
`motor_defaults.yaml`。

---

## 5. MIT 控制参数

配置文件：

```text
configs/controllers/mit.yaml
```

当前已验证参数：

```yaml
kp: [40.0, 60.0, 100.0, 18.0, 15.0, 15.0]
kd: [3.0, 4.0, 5.0, 2.0, 0.2, 0.2]

tau_scale: [0.0, 1.083, 1.027, 0.80, 0.0, 0.0]

negative_direction_bias_nm: [0.0, 0.0, 0.0, -0.070029, 0.0, 0.0]
positive_direction_bias_nm: [0.0, 0.0, 0.0, 0.05, 0.0, 0.0]
```

### 5.1 参数含义

| 参数 | 含义 | 太小 | 太大 |
|---|---|---|---|
| `kp` | 位置恢复刚度 | 到位偏差大、机械臂软 | 发硬、振荡、冲击 |
| `kd` | 速度阻尼 | 过冲、抖动 | 发涩、运动一卡一卡 |
| `tau_scale` | Pinocchio重力矩比例 | 托不住负载 | 反向顶起或发散 |
| 方向补偿 | 克服正反向静摩擦 | 到位差、方向不一致 | 换向冲击 |
| `hold_integral_ki` | 到位后消除静差速度 | 收敛慢 | 积分过调、振荡 |
| `hold_integral_limit` | 到位积分力矩上限 | 无法抵消负载 | 力矩过大 |
| `hold_integral_decay` | 离开端点时释放旧积分 | 残留上一姿态力矩 | 补偿释放过快 |

MIT 参数必须通过正向和反向往返运动共同验证，不能只看单方向到位误差。

---

## 6. POS_VEL 控制参数

配置文件：

```text
configs/controllers/posvel.yaml
```

当前参数：

```yaml
position_bias_rad: [0.0, 0.0, -0.0059552, -0.0118539, 0.0, 0.0]
fade_start_abs_position_rad: [0.0, 0.0, 0.02, 0.02, 0.0, 0.0]
fade_full_abs_position_rad: [0.0, 0.0, 0.15, 0.15, 0.0, 0.0]
```

说明：

- J3、J4 使用多个负载姿态的平均补偿。
- J2 的误差会随完整姿态改变方向，因此没有使用单一全局补偿。
- 补偿在模型零位附近平滑衰减为零，避免把机械臂主动推离零位。
- 特定 A/B 点位的补偿只能保存在 commissioning 测试配置中，不能当成全局零偏。

---

## 7. 重力补偿参数

配置文件：

```text
configs/controllers/gravity.yaml
```

主要字段：

```yaml
kp: [2.0, 2.0, 2.0, 2.0, 2.0, 2.0]
kd: [1.0, 1.0, 1.0, 1.0, 1.0, 1.0]
tau_scale: [0.90, 0.90, 0.90, 0.80, 0.50, 0.80]
torque_limit_nm: [9.0, 9.0, 9.0, 3.0, 3.0, 3.0]
j4_torque_bias_nm: -0.02
```

- `kp/kd` 是柔顺跟随参数，不是电机内部三环。
- `tau_scale=1` 表示使用模型全部重力矩。
- `torque_limit_nm` 是软件力矩上限，不能为了追求精度随意放宽。
- 修改重力参数时应逐轴、低比例测试，并始终托住机械臂。

---

## 8. 关节零位

配置文件：

```text
configs/calibrations/development_arm.yaml
```

当前零位：

```yaml
joint1: {direction: 1, zero_offset_rad: 0.0059}
joint2: {direction: 1, zero_offset_rad: 0.0}
joint3: {direction: 1, zero_offset_rad: 0.0}
joint4: {direction: 1, zero_offset_rad: -0.0628}
joint5: {direction: 1, zero_offset_rad: 0.0385}
joint6: {direction: 1, zero_offset_rad: -0.0384}
```

模型坐标换算关系：

```text
q_model = direction × (q_motor - zero_offset_rad)
```

修改零位会同时影响：

- FK/IK。
- 重力矩计算。
- 手眼标定中记录的末端位姿。
- 所有模型坐标下的运动目标。

所以零位不能用某一个姿态下的负载误差直接拟合，必须先从机械安装基准确认。

---

## 9. 运动速度和自动测试参数

配置文件：

```text
WIT_commissioning/config/commissioning.yaml
```

常用字段：

```yaml
rate_hz: 200
move_duration_s: 4
settle_s: 1
settle_timeout_s: 1.5
safe_home_velocity_limit_rad_s: 0.5
joint_velocity_limits_rad_s: [0.5, 0.5, 0.5, 1.0, 1.0, 1.0]
```

- `move_duration_s`：轨迹最短时间。
- `joint_velocity_limits_rad_s`：每个关节的最大规划速度。
- `settle_s`：到位后的最短保持时间。
- `settle_timeout_s`：等待达到稳定判据的最长时间。
- `safe_home_velocity_limit_rad_s`：正常退出时回零速度限制。

该文件还保存自动调参的固定起点、终点、中间点和实验范围。

---

## 10. 相机配置

相机目录：

```text
WIT_vision/camera/geminiproplus/
├── config/camera.yaml       # 分辨率、帧率和数据流
├── calibration/             # 内参、标定板、RGB-D外参和手眼外参
├── src/                     # 相机适配器
├── tools/                   # 预览、采集、求解和验证工具
├── vendor/                  # 固定版本的Orbbec SDK和Viewer
├── env/                     # 相机独立Python环境
└── records/                 # 原始采集和测试记录
```

当前流配置：

```yaml
color: 1920 × 1080 @ 30 fps, MJPG
depth: 1280 × 800 @ 30 fps, Y11
```

相机配置文件：

```text
WIT_vision/camera/geminiproplus/config/camera.yaml
```

修改相机分辨率和帧率不需要重新编译，但必须重新启动相机程序。更换彩色分辨率
后，应使用该分辨率对应的内参。

---

## 11. 相机标定文件

| 文件 | 用途 |
|---|---|
| `calibration/board.yaml` | CC200-15-11.25 ChArUco标定板参数 |
| `calibration/factory_color_intrinsics.yaml` | 厂家基准彩色内参 |
| `calibration/intrinsics_1280x720.yaml` | 1280×720实测内参 |
| `calibration/intrinsics.yaml` | 当前1920×1080彩色内参 |
| `calibration/factory_rgbd.yaml` | 厂家深度和彩色外参 |
| `calibration/hand_eye.yaml` | 当前相机到机械臂末端的手眼外参 |

当前相机安装方式为 Eye-in-Hand，即相机固定在机械臂末端，标定板固定不动，
机械臂带着相机从不同位置和方向观察标定板。

### 11.1 目标识别与抓取候选

当前目标抓取感知链路为：

```text
Gemini Pro Plus 彩色图像
        ↓
YOLOE-26L-Seg 开放词汇实例分割
        ↓
利用 RGB-D 内外参把彩色掩膜投到深度点云
        ↓
前景深度过滤，去掉掩膜边缘混入的远处背景
        ↓
截取目标附近 6 cm 局部环境并剔除离群点
        ↓
30000 点目标加权采样（目标占 25%）送入 GraspNet Baseline
        ↓
分数/夹爪宽度/碰撞/目标距离过滤，再做 NMS 去重
        ↓
自动识别支撑面；按 auto/tabletop/free_space 策略过滤方向和间隙
        ↓
分别验证夹爪内部的目标点与环境点
```

识别前通过运动学控制台把机械臂移动到已验证观察位，机械臂静止后使用当前单帧
RGB-D 运行 YOLOE 和 GraspNet。运动目标先经过关节限位和轨迹预览，人工确认后才会
执行；关闭识别窗口后按现有安全流程回零并失能。

```bash
cd /home/baitian/WIT_rebot/WIT_vision/yolo
./run.sh tools/observe_and_detect.py --target-class banana
```

YOLOE 与 GraspNet 共用 GPU 环境：

```text
WIT_vision/graspnet/env/
```

主要参数文件：

```text
WIT_vision/yolo/config/yoloe.yaml
WIT_vision/graspnet/config/graspnet.yaml
```

实机单帧验证（只读相机，不控制机械臂）：

```bash
cd /home/baitian/WIT_rebot/WIT_vision/graspnet
./run.sh tools/infer.py --live --target-class banana --preview
```

模型权重和 GPU 环境均被 Git 忽略，交付到新电脑时需要单独复制或重新安装。

---

## 12. 当前手眼标定结果

本次使用同一组 25 个关节姿态分别测试 POS_VEL 与 MIT。

### 12.1 全部样本对比

| 指标 | POS_VEL | MIT |
|---|---:|---:|
| 静态板平移 RMS | 10.075 mm | **8.358 mm** |
| 静态板旋转 RMS | 1.4496° | **1.2792°** |
| 关节跟踪 RMS | 0.004747 rad | **0.002244 rad** |
| 最大关节误差 | 0.013733 rad | **0.010300 rad** |
| 图像重投影中位数 | 0.210 px | 0.214 px |

MIT 的机械臂定位效果更好，图像识别质量与 POS_VEL 基本一致，因此默认选择 MIT。

第 1 个近零位姿态在 MIT、POS_VEL 和以前的重力示教数据中均为共同异常点，
不是单一控制模式或 ChArUco 识别造成的问题。排除该样本后的默认结果为：

```text
求解方法：HORAUD
有效样本：24
平移 RMS：6.537 mm
旋转 RMS：1.1751°
相机相对末端平移：[-124.193, 10.788, 79.514] mm
```

当前默认结果：

```text
WIT_vision/camera/geminiproplus/calibration/hand_eye.yaml
```

原结果备份：

```text
WIT_vision/camera/geminiproplus/calibration/hand_eye_before_mode_compare_20261115.yaml
```

当前误差下限主要来自机械臂运动学参数、负载下绝对定位误差和结构柔性，而不是
图像角点检测。

---

## 13. 修改参数后的编译

以下参数修改后需要重新编译：

- `mit.yaml`
- `posvel.yaml`
- `gravity.yaml`
- `safety.yaml`
- `development_arm.yaml`
- 机器人产品配置

构建命令：

```bash
cd /home/baitian/WIT_rebot

cmake --build build/cpp-pinocchio-fresh --parallel 2
ctest --test-dir build/cpp-pinocchio-fresh --output-on-failure
```

CMake 会调用：

```text
WIT_runtime/cmake/generate_wit_profile.py
```

将 YAML 生成 C++ Runtime Profile。不要手工修改 `build/` 中生成的
`wit_profile.cpp`。

仅修改以下内容时不需要编译：

- 相机分辨率和帧率。
- 相机内参和手眼外参。
- commissioning 轨迹时间、速度和稳定时间。
- 标定采集脚本参数。

---

## 14. 推荐调参顺序

1. 确认机械结构安装没有干涉、线路顶起或明显松动。
2. 确认关节方向和机械零位。
3. 验证 URDF 的关节轴、连杆长度、`base_link` 和 `end_link`。
4. 使用失能探测检查通信和反馈。
5. 单关节低速验证 Kp/Kd。
6. 调节重力前馈比例。
7. 做正反向往返，辨识方向相关静摩擦。
8. 调节到位积分，并检查是否出现振荡。
9. 做多姿态整机重复定位测试。
10. 最后重新进行手眼标定和抓取验证。

不要在关节零位、URDF 和负载模型尚未确认时，使用大量位置补偿掩盖系统误差。

---

## 15. 安全验证流程

### 15.1 失能通信探测

```bash
cd /home/baitian/WIT_rebot

build/cpp-pinocchio-fresh/WIT_runtime/witd \
  --probe-disabled \
  --device /dev/ttyACM0 \
  --rate-hz 25
```

该命令只读取反馈，不会使能电机。

### 15.2 运动学控制终端

```bash
cd /home/baitian/WIT_rebot
miniforge3/envs/wit-pinocchio/bin/python \
  WIT_commissioning/console/kinematics_console.py
```

菜单：

```text
1：正运动学仿真
2：逆运动学仿真
3：POS_VEL实机
4：MIT实机
```

程序目前没有完整碰撞检测，实机运动前必须清空工作区并准备断电。

---

## 16. 相机常用命令

进入相机目录：

```bash
cd /home/baitian/WIT_rebot/WIT_vision/camera/geminiproplus
```

查看设备：

```bash
./run.sh tools/device_info.py
```

彩色预览：

```bash
./run.sh tools/rgbd_preview.py --view color
```

RGB-D预览：

```bash
./run.sh tools/rgbd_preview.py --view rgbd
```

ChArUco识别预览：

```bash
./run.sh tools/charuco_preview.py
```

自动采集彩色内参：

```bash
./run.sh tools/intrinsics_capture.py --auto --target-count 30
./run.sh tools/intrinsics_solve.py --maximum-view-rms 0.8
```

手眼标定求解：

```bash
./run.sh tools/hand_eye_solve.py
```

---

## 17. 已清理和保留的内容

已经清理：

- Python `__pycache__`。
- pytest 缓存。
- 失败或不完整的手眼采集目录。

历史数据没有直接永久删除，而是保存在：

```text
.cleanup_archive/20261115_geminiproplus_calibration_history/
```

仍然保留：

- 当前 MIT/POS_VEL 对比数据。
- 当前手眼标定和旧基准。
- 1920×1080 与 1280×720 内参原始数据。
- J2/J3/J4 关节诊断数据。
- 相机 SDK、Viewer 和相机独立环境。
- 当前 C++ 构建和控制日志。

---

## 18. 当前结论

1. 当前自动手眼标定优先使用 MIT。
2. MIT 的关节跟踪精度和手眼留一验证均优于 POS_VEL。
3. POS_VEL 的 J3/J4 已接入全局位置补偿。
4. MIT 的重力前馈、J4 方向补偿和到位积分已经进入默认控制链路。
5. 当前手眼误差约为 `6.537 mm / 1.1751°`。
6. 下一阶段若继续提高精度，应优先校准机械臂运动学和外部绝对定位，而不是继续
   增大 Kp 或积分补偿。


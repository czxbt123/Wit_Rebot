# 快速入门

> 产品：WiT 维特智能 `Wit_Rebot_HT` 六轴机械臂
> 默认型号：`WIT_REBOT_HT_V1`
> 推荐系统：Ubuntu 22.04 LTS
> 推荐中间件：ROS 2 Humble
> 教程状态：公开教程初稿，图片和视频待补充

本文带你从开箱、安装、接线和软件部署开始，完成模型显示、离线验证、机械臂状态读取与第一次受控运动。第一次使用时请按顺序完成全部步骤，不要跳过零位、方向和限位检查。

---

## 项目简介

`Wit_Rebot_HT` 是由 WiT 维特智能与高擎动力联合开发的六自由度机械臂，面向机器人开发、具身智能研究与教学等应用场景。机械臂采用 6 个高擎 Panthera-HT 关节电机，并由第 7 个电机驱动夹爪。

项目提供以下内容：

- 机械臂 URDF、Mesh、惯量和坐标系模型。
- 正运动学、逆运动学、Jacobian、动力学与重力模型。
- MIT、POS_VEL、重力补偿和安全控制。
- ROS 2、MoveIt 2、MuJoCo、Gazebo 与 Isaac Sim 接口。
- 相机标定、手眼标定、视觉识别和抓取示例。
- 面向实机的统一 Runtime、日志与调试工具。

项目采用分层、解耦的统一控制架构。应用层只关注任务和交互，ROS 2 与
`WIT_RPC/1` 提供统一接口，`witd` 负责实时控制、安全检查和硬件生命周期；底层算法、
机器人模型和驱动能力可以同时服务于真实机械臂与三种仿真后端。

![Wit_Rebot_HT 统一控制架构](assets/Wit_Rebot_HT_architecture.png)

架构的核心原则是“单一硬件所有者”：ROS 2、视觉程序、Web 和 Demo 不能绕过
`witd` 直接抢占实机串口。任何时刻只允许一个控制进程拥有机械臂，实机和仿真则通过
一致的上层接口交换轨迹命令、关节反馈与诊断状态。

> [图片占位 01｜产品主图]
> 建议内容：机械臂完整展开、夹爪朝前、背景干净，同时展示 WiT 维特智能标识。
> 建议比例：16:9，分辨率不低于 1920×1080。

> [视频占位 01｜功能概览]
> 建议内容：重力补偿、MoveIt 规划、轨迹绘制和视觉抓取快速剪辑。
> 建议时长：30～60 秒。

---

## 风险告知及免责声明

机械臂属于具有较大质量和输出力矩的运动设备。错误的零位、关节方向、控制参数、接线或操作可能导致机械臂突然运动、夹伤人员、撞击设备或损坏结构件。

首次实机运行必须满足以下条件：

1. 将机械臂牢固安装在稳定底座上。
2. 清空完整运动范围，不要让人员进入机械臂工作区。
3. 准备可立即切断电机电源的急停或电源开关。
4. 启动重力补偿或首次使能时，用手托住机械臂，但不要把手放在关节缝隙中。
5. 不要佩戴手套、挂绳、宽松衣物或首饰靠近运动关节。
6. 不要在机械臂悬空时强制结束 `witd`、拔掉通信线或直接关闭电源。
7. 儿童和未接受培训的人员不得独立操作。

公开仓库中的参数是参考基线，不代表每一台机械臂都已完成实例标定。若 `configs/active.yaml` 中仍为 `validated: false`，必须先确认零位、方向、限位、负载和退出路径，不能直接运行高速轨迹。

---

## 1. 准备清单

### 1.1 套件与硬件

开始前确认下列部件齐全：

- Wit_Rebot_HT 六轴机械臂本体。
- J7 电动夹爪及安装件。
- 高擎 CAN-FD 通信板。
- USB 数据线。
- 与机械臂匹配的电源、供电线和急停装置。
- 机械臂底座、固定螺栓和安装工具。
- Ubuntu 电脑或兼容计算平台。

> [图片占位 02｜开箱清单]
> 建议内容：全部部件平铺，并使用编号对应上面的清单。

### 1.2 推荐工具

- 内六角扳手套装。
- 十字和一字螺丝刀。
- 扭力可调的电动螺丝刀。
- 万用表。
- 扎带、理线带和绝缘工具。
- 用于固定底座的扳手。

使用电动工具时应采用中低扭力。螺丝没有对正时不要继续强拧，避免滑丝或损坏 3D 打印件。

### 1.3 电脑要求

基础控制与 ROS 2：

- Ubuntu 22.04 LTS。
- x86_64 处理器。
- 建议 16 GB 及以上内存。
- 至少 30 GB 可用磁盘空间。
- 一个稳定的 USB 端口。

视觉、GraspNet 或 Isaac Sim 会显著提高显卡、显存和磁盘要求。基础快速入门不要求先安装 Isaac Sim。

---

## 2. 认识机械臂

机械臂包含 7 个电机：

| 电机 ID | 关节 | 功能 |
|---:|---|---|
| 1 | J1 | 底座旋转 |
| 2 | J2 | 肩部俯仰 |
| 3 | J3 | 肘部俯仰 |
| 4 | J4 | 腕部关节 |
| 5 | J5 | 腕部关节 |
| 6 | J6 | 末端旋转 |
| 7 | J7 | 夹爪开合 |

软件中的主要坐标系：

- `base_link`：机械臂基座坐标系。
- `tcp_link`：夹爪指尖 TCP 坐标系。
- `joint1`～`joint6`：机械臂关节。
- `joint7`：夹爪驱动关节。

> [图片占位 03｜关节编号]
> 建议内容：在实物照片上标出 J1～J7、正方向以及 `base_link`、`tcp_link`。

---

## 3. 组装机械臂

如果购买的是整机版本，检查各关节紧固件和线束后可进入第 4 节。如果购买的是散件版本，应按照装配图纸和视频逐步组装。

组装时注意：

1. 先核对左右件、螺丝长度和零件方向，再拧紧。
2. 线束经过关节附近时预留足够活动长度。
3. 在整个机械范围内缓慢手动检查，线束不能被拉紧、挤压或卷入关节。
4. 相机支架、夹爪和其他末端工具安装后，需要重新确认负载与碰撞范围。
5. 不要用软件补偿掩盖机械干涉、装配偏斜或松动。

> [视频占位 02｜完整装配]
> 建议分章：底座与 J1、J2/J3 大臂、J4/J5/J6 腕部、J7 夹爪、线束整理。

### 3.1 安装夹爪

1. 机械臂断电并放置在稳定位置。
2. 将夹爪安装面与末端法兰对正。
3. 对角、分次拧紧固定螺丝。
4. 连接 J7 电机线束并确认线束不会被 J6 旋转拉扯。
5. 手动检查夹爪张开与闭合范围，不要强行掰动传动机构。

当前配置中，J7 的参考闭合位置为 `0 rad`，参考张开位置为 `2 rad`。实际夹爪行程必须逐台验证。

> [图片占位 04｜夹爪安装]
> 建议内容：法兰方向、螺丝位置、J7 线束走向和最终状态各一张。

---

## 4. 接线与上电

控制链路如下：

```text
Ubuntu 电脑
    │ USB
高擎 CAN-FD 通信板
    │ CAN-FD
J1 → J2 → J3 → J4 → J5 → J6 → J7
    │
机械臂电源与急停
```

### 4.1 断电接线

1. 保持机械臂电源关闭。
2. 按照线束标签连接电源和通信线路。
3. 检查电源正负极，不得反接。
4. 检查 CAN 线序、端子和终端电阻。
5. 将通信板通过 USB 连接电脑。
6. 确认急停或断电开关可触及。

电源电压、电流和保护方式必须以随产品提供的电源标签及硬件规格为准。不要根据其他型号机械臂的教程选择电源。

> [图片占位 05｜接线总览]
> 建议内容：电源输入、急停、通信板、CAN 接口和 USB 连接，标出正负极。

> [视频占位 03｜首次接线与安全上电]
> 建议内容：断电检查、万用表检查、急停演示、上电顺序和断电顺序。

### 4.2 检查 USB 设备

上电前先连接通信板，运行：

```bash
ls -l /dev/ttyACM*
```

正常情况下会出现类似 `/dev/ttyACM0` 的设备。项目默认使用 `/dev/ttyACM` 前缀自动查找高擎通信板，通信速率为 `4000000` baud。

如果没有设备：

- 更换支持数据传输的 USB 线。
- 更换 USB 端口。
- 检查通信板供电和系统日志：`dmesg --follow`。
- 不要同时打开厂家上位机和项目 Runtime。

---

## 5. 获取代码

打开终端：

```bash
git clone --recurse-submodules https://github.com/czxbt123/Wit_Rebot.git
cd Wit_Rebot
git submodule update --init --recursive
```

本文后续所有命令都在仓库根目录执行。

如果项目已经下载：

```bash
cd /你的路径/Wit_Rebot
git pull
git submodule update --init --recursive
```

> [图片占位 06｜仓库主页]
> 建议内容：GitHub 仓库主页、Clone 按钮和主目录结构。

---

## 6. 安装软件环境

### 6.1 安装基础工具

```bash
sudo apt update
sudo apt install -y git cmake ninja-build build-essential python3 python3-pip
```

### 6.2 安装 ROS 2 与 Gazebo 依赖

在 Ubuntu 22.04 上运行：

```bash
bash tools/install_ros2_gazebo_ubuntu22.sh
```

该脚本用于安装项目所需的 ROS 2 Humble、MoveIt 2 和 Gazebo 相关依赖。安装后重新打开终端。

Isaac Sim 体积较大，对 NVIDIA 驱动和版本有独立要求，不由此脚本自动下载。需要使用时再按照 `WIT_isaac_sim/docs/RUN_ZH.md` 安装。

### 6.3 自动检查环境

```bash
python WIT_ros2/run.py doctor
```

`doctor` 会检查活动产品配置、Python、ROS 2、构建工作区、`witd`、仿真后端和常用端口。

只检查某个仿真后端：

```bash
python WIT_ros2/run.py doctor --target gazebo
python WIT_ros2/run.py doctor --target isaac
```

不要因为 Isaac Sim 尚未安装而阻塞基础机械臂教程。基础控制、MoveIt、MuJoCo 和 Gazebo 可以独立使用。

---

## 7. 构建与离线校验

依次运行：

```bash
python WIT_ros2/run.py validate
python WIT_ros2/run.py build
python WIT_ros2/run.py test
```

含义：

- `validate`：检查配置引用、命名、模型和入口。
- `build`：构建底层 C++、ROS 2 和当前 HT 产品工作区。
- `test`：运行自动化测试。

所有命令都通过统一入口加载环境，不需要手工 `source` 多个工作区，也不要直接修改 `build/` 中的生成文件。

> [图片占位 07｜构建成功]
> 建议内容：`validate`、`build`、`test` 全部成功的终端截图。

---

## 8. 先运行纯仿真

在连接实机前，建议先确认模型、关节和 ROS 2 接口工作正常。

### 8.1 查看机器人模型

```bash
python WIT_ros2/run.py display
```

检查：

- 模型外观是否完整。
- J1～J7 是否存在。
- 关节正方向是否与实物约定一致。
- `base_link` 和 `tcp_link` 是否位于正确位置。

### 8.2 启动 MoveIt 2

```bash
python WIT_ros2/run.py moveit
```

在 RViz 中设置目标姿态并点击规划。首次检查只做规划，不连接实机。

### 8.3 启动仿真后端

按需选择一种：

```bash
python WIT_ros2/run.py mujoco
python WIT_ros2/run.py gazebo
python WIT_ros2/run.py isaac
```

服务器或自动化测试可添加 `--headless`：

```bash
python WIT_ros2/run.py gazebo --headless
```

> [图片占位 08｜三种仿真]
> 建议内容：MuJoCo、Gazebo 和 Isaac Sim 各一张相同初始姿态截图。

> [视频占位 04｜仿真首次运行]
> 建议内容：模型加载、关节运动、ROS 2 话题与轨迹 action。

---

## 9. 电机 ID、方向与零位

### 9.1 默认 ID

项目默认 J1～J7 对应电机 ID `1～7`。同一总线上的 ID 不能重复。

如果购买的是已经配置好的整机，不要无故重写电机 ID 或内部参数。如果更换电机、通信板或重新组装机械结构，应使用高擎官方 Host/SDK 按电机逐个确认 ID，并在断开其他同 ID 电机的情况下写入。

> [视频占位 05｜电机 ID 设置]
> 建议内容：只连接一个待配置电机、读取型号、写入 ID、断电重启并复查。

### 9.2 查看固件版本

保持通信板和 7 个电机供电，先正常退出其他实机控制程序及高擎官方上位机，然后运行：

```bash
python WIT_commissioning/demos/04_Wit_rebot_get_version.py
```

程序会显示高擎 SDK、CANboard 以及 J1～J7 的固件版本，查询完成后自动退出。该过程不会
使能电机，也不会发送运动命令。若需要机器可读结果，可添加 `--json`。

### 9.3 零位不是“当前位置清零”

零位必须同时满足：

- 实物位于规定的机械基准姿态。
- 电机反馈与 `configs/calibrations/Wit_Rebot_HT_arm.yaml` 一致。
- URDF 中的零位姿态与实物一致。
- 关节正方向和限位正确。

不能因为某个姿态存在负载误差，就把当前位置直接写成机械零位。错误零位会同时影响 FK、IK、重力矩、碰撞检查和手眼标定。

当前活动配置入口：

```text
configs/active.yaml
configs/robots/Wit_Rebot_HT_v1.yaml
configs/calibrations/Wit_Rebot_HT_arm.yaml
configs/controllers/Wit_Rebot_HT/
configs/deployments/Wit_Rebot_HT_linux.yaml
```

> [图片占位 09｜机械零位]
> 建议内容：正面、侧面和顶部三个视角；标注每个关节的基准线和允许误差。

---

## 10. 第一次连接实机

### 10.1 上电前检查

- 底座已经固定。
- 工作区已经清空。
- 夹爪没有夹住物体。
- 电源和 CAN 接线正确。
- `/dev/ttyACM*` 能被系统识别。
- 厂家 Host、串口工具和其他 `witd` 进程已经关闭。
- 操作者已经托住机械臂，并能立即断电。

### 10.2 只读反馈检查

先不要使能运动，运行：

```bash
python WIT_ros2/run.py monitor
```

确认 7 个电机均有反馈，电机 ID、位置和状态没有明显异常。只读检查失败时不要继续使能。

### 10.3 带阻尼重力补偿

第一次受控运行推荐使用带阻尼重力补偿：

```bash
python WIT_ros2/run.py gravity damped
```

启动时继续托住机械臂。确认没有突然加速、关节方向错误或异常力矩后，再缓慢引导机械臂小范围移动。

正常退出时按照终端提示执行受控回零和失能。不要连续按 `Ctrl+C`，也不要在机械臂悬空时关闭终端。

> [视频占位 06｜第一次实机使能]
> 建议内容：上电前检查、只读反馈、带阻尼重力补偿、小范围拖动和受控退出。

---

## 11. POS_VEL 与 MIT 控制

完成重力补偿验证后，可进入运动学控制：

```bash
python WIT_ros2/run.py posvel
python WIT_ros2/run.py mit
```

两种模式的特点：

| 模式 | 特点 | 推荐用途 |
|---|---|---|
| POS_VEL | 到位精度通常较高，依赖电机内部位置/速度控制 | 定点、标定、重复定位 |
| MIT | 运动柔顺，可叠加重力与力矩前馈 | 柔顺运动、交互和轨迹控制 |

实际效果取决于当前机械臂的零位、负载、摩擦和控制参数。不要为了追求速度直接放宽力矩或安全限制。

常用控制器配置：

```text
configs/controllers/Wit_Rebot_HT/posvel.yaml
configs/controllers/Wit_Rebot_HT/mit.yaml
configs/controllers/Wit_Rebot_HT/gravity.yaml
configs/controllers/Wit_Rebot_HT/safety.yaml
```

---

## 12. ROS 2 接口与 Demo

项目对上层提供标准 ROS 2 接口：

| 接口 | 类型 | 用途 |
|---|---|---|
| `/joint_states` | `sensor_msgs/msg/JointState` | 关节反馈 |
| `/arm_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` | 六轴轨迹 |
| `/gripper_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` | 夹爪轨迹 |
| MoveIt `move_group` | 标准 MoveIt 接口 | 规划与碰撞检查 |

列出当前已经登记的 Demo：

```bash
python WIT_ros2/run.py demo --list
```

例如运行笛卡尔正弦轨迹：

```bash
python WIT_ros2/run.py demo 10_Wit_rebot_cartesian_sine
```

HT 示例目录：

```text
WIT_commissioning/demos/Wit_Rebot_HT/
```

其中包括笛卡尔轨迹、绘制爱心、绘制文字、香蕉抓取、手眼标定和抓取放置等示例。视觉 Demo 需要先完成相机内参和手眼标定，不属于第一次上电的必做步骤。

> [图片占位 10｜Demo 总览]
> 建议内容：RViz 轨迹、爱心绘制、文字绘制、手眼标定和视觉抓取拼图。

---

## 13. 日志与安全退出

实机运行日志默认保存到：

```text
logs/witd/wit_rebot_ht/
```

出现异常时保留以下信息：

- 执行的完整命令。
- 终端完整输出。
- 对应 CSV 和日志文件。
- 电源、通信板和机械臂状态照片。
- 异常发生前后的短视频。

正常结束原则：

1. 停止当前轨迹。
2. 保持控制器继续托住机械臂。
3. 确认回零路径已清空。
4. 按终端提示受控回零。
5. 回零完成后失能。
6. 最后关闭电机电源。

机械臂在空中突然下坠，通常是控制进程被强制结束或电机突然失能。出现该问题时，不要继续重复运行，应先检查退出日志和 Runtime 状态。

---

## 14. 常见问题

### 找不到 `/dev/ttyACM*`

检查 USB 线是否支持数据传输、通信板是否供电，并运行：

```bash
dmesg --follow
```

### 提示串口或端口被占用

同一时间只能运行一个硬件控制实例。正常关闭厂家 Host、旧的 Demo 和旧的 `witd`，然后运行：

```bash
python WIT_ros2/run.py doctor
```

### `ModuleNotFoundError: mujoco`

使用项目统一入口：

```bash
python WIT_ros2/run.py mujoco
```

不要从系统 `base` Python 直接运行内部模块。

### 模型姿态与实物不一致

检查：

- 关节电机 ID。
- 关节方向。
- 实例零位偏移。
- URDF 关节轴和机械装配方向。

不要用视觉偏移或轨迹补偿代替零位校准。

### 机械臂使能后抖动或突然运动

立即准备断电，并检查零位、方向、负载、控制模式和当前目标。未确定原因前不要提高 Kp、速度或力矩限制。

### 退出时机械臂下坠

不要强制关闭终端或杀死 `witd`。使用正常退出流程，让 Runtime 完成受控回零和失能。

### Gazebo 或 Isaac Sim 有画面但 MoveIt 不动

检查：

```bash
ros2 topic echo /joint_states --once
ros2 topic echo /diagnostics --once
ros2 action list
```

确认轨迹 action、仿真反馈和控制器状态均存在。

---

## 15. 下一步

完成本教程后，建议按以下顺序继续：

1. 学习 `WIT_REBOT_HT_QUICKSTART_TUTORIAL_ZH.md` 中的稳定接口和发布验收方法。
2. 在 MoveIt 中验证更多无碰撞轨迹。
3. 根据实际末端负载校准重力模型。
4. 安装相机并完成彩色相机内参标定。
5. 完成 Eye-in-Hand 手眼标定。
6. 运行视觉识别和抓取 Demo。
7. 根据需要接入 Web、Gazebo、Isaac Sim 或上层智能策略。

发布教程或更新版本前，至少执行：

```bash
python WIT_ros2/run.py doctor
python WIT_ros2/run.py validate
python WIT_ros2/run.py test
git diff --check
```

---

## 素材拍摄清单

为方便后续补齐本教程，建议一次性拍摄以下素材：

| 编号 | 类型 | 内容 | 建议形式 |
|---:|---|---|---|
| 01 | 图片 | 产品主图 | 16:9 横图 |
| 02 | 图片 | 开箱与部件清单 | 顶视图 |
| 03 | 图片 | J1～J7 与坐标系 | 三视图或标注图 |
| 04 | 图片 | 夹爪安装 | 4～6 张步骤图 |
| 05 | 图片 | 电源、急停、通信板与 CAN 接线 | 高清标注图 |
| 06 | 图片 | GitHub 获取代码 | 终端与网页截图 |
| 07 | 图片 | 构建和测试通过 | 终端截图 |
| 08 | 图片 | MuJoCo、Gazebo、Isaac Sim | 三图并列 |
| 09 | 图片 | 机械零位 | 正面、侧面、顶部 |
| 10 | 图片 | ROS 2 与 Demo 效果 | 4～6 图拼接 |
| 01 | 视频 | 产品功能概览 | 30～60 秒 |
| 02 | 视频 | 完整机械装配 | 分章节长视频 |
| 03 | 视频 | 接线与安全上电 | 3～5 分钟 |
| 04 | 视频 | 仿真首次运行 | 2～3 分钟 |
| 05 | 视频 | 电机 ID 与零位 | 3～5 分钟 |
| 06 | 视频 | 第一次实机使能 | 3～5 分钟 |

拍摄实机运动时，画面应同时包含机械臂、底座、急停位置和完整工作区，避免只拍摄局部导致读者无法判断安全边界。

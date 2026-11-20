# WIT commissioning

从单关节、自动MIT调参到六轴运动学和外部TCP重复性验收的完整顺序见
[WIT 机械臂自动化调试流程](AUTOMATED_COMMISSIONING_ZH.md)。

目录职责：

```text
common/   稳定终端和调参入口共用的配置加载代码，不直接运行
console/  稳定的重力补偿与正逆运动学交互终端
tuning/   会控制实机的专项调参与端点学习程序
checks/   不控制实机的离线检查和数据分析
records/  迁移验证使用的历史基准记录
```

稳定入口与工程调试同属投运流程，但按 `console/`、`tuning/` 和 `checks/` 明确
分开；不再使用含义宽泛的 `tools/`。自动化软件测试应放入各模块的
`tests/python/` 或 `tests/cpp/`，不要与实机调参程序混放。

## 正逆运动学交互终端（推荐）

关节角度或末端位姿不需要写在启动命令中。先运行：

```bash
python WIT_commissioning/console/kinematics_console.py
```

整机或分关节重力补偿使用 Python 启动器；Python 只显示菜单并启动 C++ `witd`：

```bash
python WIT_commissioning/console/gravity_console.py
```

选择 `1` 按部署控制频率启动 J1～J6、无限时长重力补偿；选择 `2` 可输入如 `3,4`
进行局部测试。控制频率和串口来自部署配置，重力比例和力矩限制来自
`configs/controllers/gravity.yaml`，启动器不保存第二份控制参数。
整机重力补偿同时在localhost开放只读标定接口，只接受`HELLO`和`SNAPSHOT`；
Gemini Pro Plus手眼采集脚本用它读取关节反馈，任何运动或参数写入请求都会被拒绝。
因此重力控制与标定读取共用同一个`witd`，禁止再启动第二个进程访问串口。
确认运行参数并托住机械臂后，直接按回车启动；输入 `q` 取消。
CSV 默认关闭；只在需要分析调试数据时输入 `y` 开启。运行期间输入 `q`（Linux
终端需回车）或按 `Ctrl+C`，都会进入 C++ runtime 的统一失能退出流程。

随后在菜单中选择 FK 仿真、IK 仿真、POS_VEL 实机或 MIT 实机。实机
模式由 C++ `witd` 独占硬件；Python 只负责启动和确认，不直接访问 CAN。

实机进入 `WIT>` 后可输入：

```text
state
j 0 -5 -10 0 0 0
0 -5 -10 0 0 0
0.260 -0.005 0.220
p 0.260 -0.005 0.220 0 10 0
d 0.005 0 0
home
stop
z
q
```

`j` 后或裸输入的六个数是六轴角度（度）；裸输入三个数是末端 XYZ（米）。
六维末端位姿必须加 `p` 前缀，RPY 单位为度。绝对关节目标和绝对 IK
目标可以覆盖 URDF 配置范围，运动时间会根据速度上限自动延长。绝对 IK
先求终点关节角，再执行关节空间五次轨迹，并不保证末端沿笛卡尔直线运动；
相对 `d` 命令仍限制为单次 20 mm。每个
实机目标都会先打印 FK/IK 规划，只有继续输入 `y` 才会运动。`home` 使用
最小 jerk 轨迹慢速回到六轴零位并继续保持；`q`、`z` 和正常输入结束会先
安全回零，再失能 J1～J6。第一次 `Ctrl+C` 同样请求安全回零；`stop`、第二次
`Ctrl+C`、通信故障和异常退出属于紧急路径，会跳过回零并立即失能，避免失控
状态下继续运动。

实机交互默认逐轴限速：J1～J3 为 `0.5 rad/s`，J4～J6 为
`1.0 rad/s`。这些值集中保存在 `config/commissioning.yaml`，C++
runtime 会按六轴中所需时间最长的一轴自动延长五次轨迹。
安全回零默认最大关节速度为 `0.5 rad/s`。目标轨迹结束后会最多等待 3 秒；关节误差、末端位置、姿态和速度连续
稳定达标便提前结束，不再固定只等待 1 秒。

MIT实机交互单独使用 `200 Hz`和J1～J6逐轴Kp/Kd/重力前馈比例，
当前POS_VEL和MIT都使用已验证的 `200 Hz`，MIT仍使用独立的逐轴增益。当前数值集中保存在
`config/commissioning.yaml`；J5/J6使用较低刚度和阻尼，用于避免轻载末端轴
出现高频振荡。

工程调试与参数整定平台不实现另一套硬件协议。Python全臂重力补偿的代表性
历史记录位于`records/gravity/`，仅作为迁移留档，不进入当前运行链路。

## J4 MIT自动调参

J4专用工具让其余五轴使用POS_VEL保持启动姿态，只有J4使用MIT和
Pinocchio动态重力前馈。工具固定在200Hz下让J4在-0.1与-0.5rad之间
按最小jerk轨迹往复，并在每轮结束后小步调整Kp、Kd和J4重力比例：

```bash
python WIT_commissioning/tuning/mit_j4_autotune.py
```

启动器先进行失能预览。按回车确认后才会使能；正常结束返回启动姿态并
失能。第一次Ctrl+C请求受控返回，第二次Ctrl+C立即失能。每次运行都会在
`logs/witd/`保存包含目标、反馈、Pinocchio重力、TFF和参数的CSV。

## 整机MIT两点自动修正

针对A点`(0.25,0,0.25,0,0,0)`和B点`(0.3,0.2,0.2,0,0,0)`的
大范围往返测试，使用固定关节解和中间关节姿态：

```bash
python WIT_commissioning/tuning/full_arm_two_pose_autotune.py
```

使用完全相同的A点、中间点和B点进行POS_VEL整机往返测试：

```bash
python WIT_commissioning/tuning/full_arm_two_pose_autotune.py --control-mode posvel
```

两种模式共享姿态；MIT通用参数读取 `configs/controllers/mit.yaml`，POS_VEL读取
专项配置。POS_VEL配置保存A/B两套端点
修正值，并且只学习配置指定的关节；它不会把MIT增益或重力前馈混入POS_VEL命令。
POS_VEL学习器带有一个反馈栅格宽度的死区，防止补偿值在相邻编码器反馈值之间
反复振荡。

POS_VEL 的 J2/J3/J4 重力负载静差可使用有界逐轮修正工具测量。它不会写入
电机 Flash，每轮只在完整到位后更新下一轮命令偏置：

```bash
python WIT_commissioning/tuning/posvel_j234_autotune.py
```

工具在每次到点后学习下一轮的有界主机侧命令偏置，并在运动段平滑插值A/B两组
偏置。端点保持期间命令不再持续积分，避免追逐编码器量化和静摩擦跳变。
`commissioning.yaml`可保存已验证的A/B初始偏置，使下一次短测试从已收敛区域继续，
不必重新经历厘米级首轮误差；这些值只适用于配置中固定的两个端点和当前负载。
修正不会写入电机Flash；正常结束、第一次Ctrl+C和异常退出仍由C++ runtime统一
执行安全策略。首次运行必须先检查失能预览和现场线束空间。

## POS_VEL FK/IK 无硬件验收

先用 MeshCat 运行 200 Hz 运动学与关节速度限幅验收，不打开串口或 CAN：

```bash
cd /home/baitian/WIT_rebot
source miniforge3/bin/activate
conda activate wit-pinocchio

python WIT_commissioning/checks/posvel_kinematics_check.py \
  --rate-hz 200 --dx 0.005 --dy 0 --dz 0 \
  --move-duration-s 3 --settle-s 1 --velocity-limit 0.05
```

脚本使用统一 WIT URDF、保持姿态的全位姿 IK、与 `witd` 相同的五次关节目标，
并用每轴 POS_VEL 速度上限模拟电机跟随。它属于运动学验收，不模拟惯量、摩擦、
柔性、24 V 电源能力或碰撞。终端必须显示 `PASS` 后才能进入实机失能预览。

验收脚本也支持与 `witd` 对应的自定义目标：

```bash
# 绝对XYZ，保持起始姿态
python WIT_commissioning/checks/posvel_kinematics_check.py \
  --target-xyz '0.2111975,0.000001372,0.5537416' --rate-hz 200

# 绝对XYZ和RPY
python WIT_commissioning/checks/posvel_kinematics_check.py \
  --target-xyz '0.2111975,0.000001372,0.5537416' \
  --target-rpy '0,-0.5,0' --rate-hz 200

# 相对关节增量
python WIT_commissioning/checks/posvel_kinematics_check.py \
  --joint-delta '0,-0.005,0,0,0,0' --rate-hz 200
```

## TCP重复性数据检查

外部测量设备导出的CSV包含 `target_id,x_m,y_m,z_m` 后，可以运行：

```bash
python WIT_commissioning/checks/cartesian_repeatability_check.py measurements.csv \
  --measurement-source external \
  --limit-mm 0.2
```

每个目标默认至少需要10个样本。若输入的是编码器角度经过FK得到的坐标，必须
使用 `--measurement-source encoder_fk`；工具会明确提示该结果不能代表机械臂
真实TCP精度。此检查用于commissioning统计，不是ISO 9283认证。

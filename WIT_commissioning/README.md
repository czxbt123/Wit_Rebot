# WIT commissioning

## 正逆运动学交互终端（推荐）

关节角度或末端位姿不需要写在启动命令中。先运行：

```bash
python WIT_commissioning/tools/kinematics_console.py
```

整机或分关节重力补偿使用 Python 启动器；Python 只显示菜单并启动 C++ `witd`：

```bash
python WIT_commissioning/tools/gravity_console.py
```

选择 `1` 启动 J1～J6、200 Hz、无限时长重力补偿；选择 `2` 可输入如 `3,4`
进行局部测试。控制频率和串口来自部署配置，重力比例和力矩限制来自
`configs/controllers/gravity.yaml`，启动器不保存第二份控制参数。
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
`1.0 rad/s`。这些值集中保存在 `platform/commissioning.yaml`，C++
runtime 会按六轴中所需时间最长的一轴自动延长五次轨迹。
安全回零默认最大关节速度为 `0.2 rad/s`。目标轨迹结束后会最多等待 3 秒；关节误差、末端位置、姿态和速度连续
稳定达标便提前结束，不再固定只等待 1 秒。

工程调试与参数整定平台不实现另一套硬件协议。Python 全臂重力补偿的代表性
历史记录位于 `records/gravity/`，仅用于与 C++ runtime 回放比较。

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

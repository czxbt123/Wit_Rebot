# WIT 编号调试程序

这里的稳定 Demo 同时是项目对外提供的可执行 API 示例。Web 的示例清单和交互
适配保存在 `WIT_web` 内，但复用同一 WITD 控制接口，不再维护另一份 `WIT_sdk`
Python 包，也不会从 Web 另开进程争用串口。

按 `00` 电机状态、`01` 重力补偿、`02` 正逆运动学的顺序调试。
实时控制、硬件通信和安全状态机由 C++ `witd` 执行。
这三个程序共用于 DM 和 Panthera-HT，并通过 `configs/active.yaml` 选用机器人配置。
Panthera-HT 可用 `03` 设置单轴或全部七轴电机零位、用 `04` 只读查看固件版本。MoveIt 应用示例保留 `10`、`12` 和 `13`，见 [完整程序表](../../WIT_ros2/docs/EXAMPLES_ZH.md)。

## 查看 Panthera-HT 固件版本

先正常退出实机控制、状态监测和高擎官方上位机，保持通信板及电机供电，然后运行：

```bash
python WIT_commissioning/demos/04_Wit_rebot_get_version.py
```

程序依次显示项目使用的高擎 SDK、CANboard 和 J1～J7 电机固件版本，查询结束后自动退出。
该过程只读取版本，不使能电机，也不发送运动命令。需要保存或交给其他程序处理时可输出 JSON：

```bash
python WIT_commissioning/demos/04_Wit_rebot_get_version.py --json
```

## 实时电机监测

在独立终端运行：

```bash
python WIT_commissioning/demos/00_Wit_rebot_get_state.py
# 也可以通过 ROS2 统一入口调用同一个脚本
python WIT_ros2/run.py monitor
```

默认以 5 Hz 刷新关节及夹爪的角度、速度、力矩、使能状态、状态码和反馈龄。
有实机控制会话时，监测复用该会话。Panthera-HT 通信板和电机仍供电时，
也能在电机失能、控制会话关闭的情况下自动启动低频采集。开启新的
`witd` 控制会话时，独立采集会释放串口，窗口自动切换数据源。
使用 HT 官方上位机前先关闭独立监测，官方上位机不参与本仓库的串口交接。
通信中断时显示无反馈或陈旧数据，未上报的字段显示为 `—`。
`--once` 只查看一次，`--hz` 调整刷新频率，
`--endpoint 127.0.0.1:端口` 可仅连接指定会话。
常规状态通过 `witd` 读取。监测不发送控制心跳，独立失能采集目前适用于 Panthera-HT。

接入机械臂 CAN-FD 总线的独立 SocketCAN FD 适配器后，可以额外读取高擎的 `0x0E` 温度寄存器。
适配器须使用该总线的波特率并已启用 CAN FD。

```bash
python WIT_commissioning/demos/00_Wit_rebot_get_state.py --temperature-can can0
python WIT_ros2/run.py monitor --temperature-can can0 --once
```

检测窗口显示“上报温度 °C”。程序在独立接口上逐轴低频发送只读请求，
过期或缺少回复的温度显示为 `—`。现有高擎 USB CDC 通信板继续提供位置等常规状态。

普通运动指令通过校验后直接执行，终端显示目标摘要，结束后返回 `WIT>`。
详细过程仍写入 CSV。临时排查时，加 `WIT_CONSOLE_VERBOSE=1` 启动运动学，可查看配置、规划和到位结果。

## 重力补偿

```bash
python WIT_commissioning/demos/01_Wit_rebot_gravity_compensation.py
python WIT_ros2/run.py gravity
```

两个入口都会询问是否记录 CSV，输入 `y` 开启。也可用
`python WIT_ros2/run.py gravity --csv` 跳过记录询问。
实机运动学自动记录，两种任务都会在终端显示文件路径。

启动后可选择三种互不混用的控制律：普通重力补偿、带速度阻尼的重力补偿，以及
末端速度锁止。第三种模式在静止时锁住当前位置，检测到末端运动和持续外力后允许
拖动；松手后外力残差消失便进入 BRAKING 阻尼减速，停稳后再捕获并锁定，
避免直接锁定非零速度位置造成回弹。其参数由
`configs/active.yaml` 的
`controllers.gravity_lock` 指定。

## 正逆运动学与实机运动

```bash
python WIT_commissioning/demos/02_Wit_rebot_kinematics.py
```

自动调参、标定和专项实机测试不属于稳定交互入口，统一放在相邻的
`tuning/`、`checks/` 和 `records/` 中。

进入实机提示符后，常用运动命令如下：

```text
movej 0 20 30 -10 0 0       # 六轴关节目标，单位deg
movel 0.25 0 0.25           # TCP直线，保持当前姿态
movel 0.25 0 0.25 0 0 0     # TCP直线，RPY单位deg
jog z 0.005                  # 沿基坐标Z轴直线移动5 mm
```

原有裸六轴数值、`p/pose` 和 `d` 命令继续保持关节空间点到点行为，避免
旧实验脚本的路径语义发生变化。`movel/jog` 才是笛卡尔直线：C++会在使能
运动前完成整条路径的连续IK、关节限位和速度检查，执行时不在实时线程求解IK。

### 调节运动速度和平滑度

`movej`、`j/jr` 和裸六轴输入共用当前机器人控制器的 Ruckig 参数：

```text
configs/controllers/<robot>/posvel.yaml
  trajectory.minimum_duration_s
  trajectory.max_velocity_rad_s
  trajectory.max_acceleration_rad_s2
  trajectory.max_jerk_rad_s3
```

速度决定运动上限，加速度决定提速快慢，jerk决定加速度变化是否突兀。只提高速度
而不协调提高加速度不会明显变快；jerk过大会产生冲击，过小则会感觉拖沓。

`movel/jog` 的TCP速度位于：

```text
WIT_commissioning/config/Wit_Rebot_commissioning.yaml
  movel_linear_speed_m_s
  movel_angular_speed_rad_s
```

也可只对一次启动临时覆盖，而不修改配置：

```bash
WIT_KINEMATICS_MOVEL_LINEAR_SPEED_M_S=0.08 \
WIT_KINEMATICS_MOVEL_ANGULAR_SPEED_RAD_S=0.6 \
python WIT_commissioning/demos/02_Wit_rebot_kinematics.py
```

MoveL仍受六轴关节速度限制；连续IK发现某个关节需要更高速度时会自动延长整段时间。

## 设置 Panthera-HT 电机零位

正常退出实机控制和 HT 上位机后，确认整机失能并固定在机械零位参考姿态，再从仓库根目录运行。

```bash
conda activate wit-rebot
python WIT_commissioning/demos/03_Wit_rebot_set_motor_zero.py --joint 4 --preview
python WIT_commissioning/demos/03_Wit_rebot_set_motor_zero.py --joint 4

# 预览或一次设置 J1～J7
python WIT_commissioning/demos/03_Wit_rebot_set_motor_zero.py --joint all --preview
python WIT_commissioning/demos/03_Wit_rebot_set_motor_zero.py --joint all
```

省略 `--joint` 时可交互选择 J1～J7；输入 `8` 一次设置全部七轴。
`--preview` 只读取角度和软件零偏，不写电机。
以 J4 为例，正式设零时输入 `ZERO J4`，程序重新检查失能反馈和关节位置，随后将当前姿态设为该电机的零位并回读确认。直接回车取消。

七轴模式须先把 J1～J7 全部放到各自机械零位并固定，正式写入时按一次 `Enter`
确认，输入 `q` 取消。程序会检查所有轴均失能且静止，调用高擎官方整机接口完成
“复位通信状态、七轴设零、保存参数、恢复查询”，随后逐轴回读。若结果未能全部确认，
不要运动机械臂，应先使用 `--joint all --preview` 读取七轴状态。

电机设零只改变硬件永久零位，不会自动修改 `configs/calibrations/Wit_Rebot_HT_arm.yaml`
中的软件 `zero_offset_rad`。批量设零完成后应重新预览并核对软件零偏，避免重复补偿。

J7 夹爪有独立标定。J3 目前使用 `0.0188495559 rad` 软件零偏，可预览反馈。写入前需要先核对电机零位与软件标定的对应关系。

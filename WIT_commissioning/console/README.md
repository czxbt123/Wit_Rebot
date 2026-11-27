# WIT Commissioning Console

这里保存面向普通用户的稳定终端入口。Python只负责读取统一配置、显示菜单并启动
C++ `witd`；实时控制、硬件通信和安全状态机仍由C++执行。

## 重力补偿

```bash
python WIT_commissioning/console/gravity_console.py
```

启动后可选择三种互不混用的控制律：普通重力补偿、带速度阻尼的重力补偿，以及
末端速度锁止。第三种模式在静止时锁住当前位置，检测到末端运动和持续外力后允许
拖动；松手后外力残差消失便进入 BRAKING 阻尼减速，停稳后再捕获并锁定，
避免直接锁定非零速度位置造成回弹。其参数由
`configs/active.yaml` 的
`controllers.gravity_lock` 指定。

## 正逆运动学与实机运动

```bash
python WIT_commissioning/console/kinematics_console.py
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
WIT_commissioning/config/commissioning.yaml
  movel_linear_speed_m_s
  movel_angular_speed_rad_s
```

也可只对一次启动临时覆盖，而不修改配置：

```bash
WIT_KINEMATICS_MOVEL_LINEAR_SPEED_M_S=0.08 \
WIT_KINEMATICS_MOVEL_ANGULAR_SPEED_RAD_S=0.6 \
python WIT_commissioning/console/kinematics_console.py
```

MoveL仍受六轴关节速度限制；连续IK发现某个关节需要更高速度时会自动延长整段时间。

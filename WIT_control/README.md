# WIT control

从仓库根目录运行 `./Wit_Rebot_setup.sh runtime`，可加 `--check` 仅检查环境。参见[修改记录](CHANGELOG.md)。

此模块保存与具体硬件无关的控制律：重力补偿、关节阻抗、摩擦补偿、末端到点微调和
关节轨迹过渡。禁止导入串口、厂家 SDK、FastAPI 或 ROS2。

`wit_control` 提供无硬件依赖、无模型实现依赖的重力前馈和重力闭环。
重力模型与运动学只通过 `interfaces/` 抽象；C++ Pinocchio 具体实现位于
`WIT_pinocchio`，以独立的 `WIT::pinocchio` CMake 目标提供。

目录边界：

- `include/wit/control/interfaces/`：模型无关的重力与运动学接口；
- `include/wit/control/gravity/`、`src/gravity/`：重力控制算法；
- `include/wit/control/impedance/`、`src/impedance/`：统一关节 PD/阻抗合成，
  可配置为电机侧 PD 或主机侧 PD；
- `include/wit/control/dynamics/`、`src/dynamics/`：摩擦等动力学补偿；
- `include/wit/control/kinematics/`、`src/kinematics/`：基于模型的控制修正；
- `include/wit/control/transition/`、`src/transition/`：minimum-jerk和Ruckig过渡；
- `include/wit/control/commissioning/`、`src/commissioning/`：有界调参算法；
- `tests/`：不访问硬件的自动化算法测试。

`transition/MinimumJerkTransition` 已用于运动学轨迹和重力补偿受控回零。
该目录不放 runtime 状态机、串口或 ROS 消息。实际使能、命令仲裁、Watchdog、
安全退出和硬件生命周期仍由 `WIT_runtime/witd` 负责。

关节阻抗统一采用：

```text
tau = model_ff + auxiliary_ff + Kp*(qd-q) + Kd*(vd-v)
```

`drive_side` 只把 PD 项的计算位置放到支持五参数模式的驱动器；`host_side` 在主机
计算 PD 并把完整结果作为力矩命令下发。二者使用相同目标状态和相同 Pinocchio
前馈，不允许各自维护一套 FK/IK 或重力公式。

`GravityClosedLoopController` 的末端速度锁止模式通过运动学接口取得 Jacobian，
并采用 `FOLLOW -> BRAKING -> LOCKED` 三阶段状态机。松手后先用独立 Kd 做
无位置弹簧的阻尼减速，停稳后才捕获关节位置，避免惯性越过目标后被 Kp 拉回。
用 `J(q)dq` 计算末端线速度和角速度。静止时冻结当前关节参考并允许小幅有界积分
抵消恒定负载。Panthera-HT 还使用 Pinocchio 完整逆动力学与电机电流估算力矩形成
外力残差：只有“末端运动 + 持续外力”同时成立才允许参考跟随；外力撤销后即使机械臂
仍有惯性速度，也会立即进入 BRAKING；制动稳定后才捕获当前位置。它不会把机械臂
持续拉回程序启动姿态。

审核后的控制参数来自根目录 `configs/controllers/`。本项目固定使用C++控制库，
具体Pinocchio模型由组合层显式链接，因此本包不再维护无实际分支的`platform/`声明。

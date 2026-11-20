# WIT Pinocchio

WIT 机械臂的模型算法包，负责：

- URDF 加载与 J1～J7/Pinocchio 坐标映射；
- 正运动学、逆运动学和 Jacobian；
- 动力学、能量、质心和导数计算；

C++ 部分提供三个模型适配器：

- `wit::pinocchio::PinocchioGravityModel`；
- `wit::pinocchio::PinocchioKinematicsModel`，公开 FK、IK 和 Jacobian；
- `wit::pinocchio::PinocchioDynamicsModel`，公开重力、质量矩阵、非线性项和 RNEA。

`PinocchioDynamicsModel` 可在构造时附加一个刚性末端负载。负载质量、质心和
惯量的配置模板位于 `../configs/payloads/`；调用方必须显式选择，避免把 URDF
已有的夹爪或相机惯量重复加入模型。

它们实现 `WIT_control/interfaces` 中的抽象，并由 `WIT::pinocchio` CMake 目标
导出。`witd`、ROS2 节点和离线程序可以链接同一个目标，不需要复制 FK/IK。

本包不打开串口、不依赖 MotorBridge、不使能电机，也不保存第二份机器人参数。
机器人事实来自 `../configs/robots/wit_rebot_v1.yaml`，模型来自
`../WIT_description/urdf/ReBot_Arm_WIT.urdf`。实机控制由 C++ `WIT_runtime/witd`
独占，测试入口位于 `WIT_commissioning`。

```bash
conda activate wit-pinocchio
python WIT_commissioning/console/kinematics_console.py
```

MeshCat 已迁移到独立的 `../WIT_visualization` 可选工具包，本包的基础安装不再
依赖 MeshCat。可视化统一使用 `wit_visualization.meshcat`。C++ 代码位于
`include/wit/pinocchio/` 与 `src/`。Python与C++测试分别位于
`tests/python/` 和 `tests/cpp/`。

原 Python 测地线/CLIK 演示只被可视化使用，现已迁移到
`WIT_visualization/wit_visualization/reference_trajectory`。生产轨迹算法属于
`WIT_control`，不属于 Pinocchio 模型包。

生产依赖方向是 `WIT_runtime -> WIT::pinocchio -> WIT_control interfaces`；
`WIT_pinocchio`、`WIT_control`、`WIT_runtime` 均不得反向依赖可视化层。

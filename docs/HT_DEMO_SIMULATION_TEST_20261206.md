# Wit_Rebot_HT Demo 仿真测试记录（2026-12-06）

## 测试边界

- 活动产品：`WIT_REBOT_HT_V1`
- 未连接 `/dev/ttyACM0`，未访问真实电机。
- 14、16 两个香蕉抓取 Demo 按要求排除。
- 电机置零属于持久化硬件操作，仿真不伪造成功结果。

## 结果

| Demo | 仿真后端 | 结果 | 说明 |
|---|---|---|---|
| `00_Wit_rebot_get_state.py` | Isaac + witd | 通过 | 读取 J1～J7、后端和反馈龄 |
| `01_Wit_rebot_gravity_compensation.py` | Isaac + witd | 通过 | 带阻尼模式，200 Hz，受控回零并失能 |
| `02_Wit_rebot_kinematics.py --mode fk` | Pinocchio + MeshCat | 通过 | 零位 FK：TCP `[0.2542, -0.0013, 0.1694] m` |
| `02_Wit_rebot_kinematics.py --mode ik` | Pinocchio + MeshCat | 通过 | 目标 `[0.25, 0, 0.25] m` 收敛，位置误差 `7.92e-05 m` |
| `02_Wit_rebot_kinematics.py --mode posvel` | Isaac + witd | 通过 | MoveJ、状态读取、受控退出；无丢周期 |
| `02_Wit_rebot_kinematics.py --mode mit` | Isaac + witd | 通过 | MoveJ、状态读取、受控退出；无丢周期 |
| `03_Wit_rebot_set_motor_zero.py` | 安全入口检查 | 通过 | 验证帮助与取消路径；未执行置零 |
| `10_Wit_rebot_cartesian_sine.py` | ROS2 MoveIt MockSystem | 通过 | 正反轨迹均 100%，回零残差 `0.000094 rad` |
| `12_Wit_rebot_draw_heart.py` | ROS2 MoveIt MockSystem | 通过 | 95 点主轨迹，笛卡尔完成度 100%，自动回零 |
| `13_Wit_rebot_draw_text.py` | ROS2 MoveIt MockSystem | 通过 | 完成 “WIT” 六笔轨迹，各段完成度 100%，自动回零 |
| `15_Wit_rebot_hand_eye_calibration.py` | dry-run | 通过 | POS_VEL、MIT 均验证 25 个运动/拍摄姿态 |

## 自动化测试

```text
WIT_ros2/tests:       36 passed
WIT_isaac_sim/tests: 20 passed
ROS2 colcon build:   8 packages passed
ROS2 colcon test:    passed
```

## 本轮修复

1. Isaac 未使能时保持当前位置，避免 `witd` 初始反馈探测使模型自由下落。
2. POS_VEL 和 MIT 的 PD 项改用 PhysX 隐式关节驱动，MIT 前馈力矩仍走 effort，消除 J3/J4 使能或换姿态时的数值冲击。
3. 重力补偿 Demo 支持通过 `WIT_SIMULATOR_ENDPOINT` 连接本机 Isaac 仿真桥。
4. MoveIt 独立 Demo 会自动切换到项目 `wit-rebot` Python 环境，基础 shell 无需手动激活 Conda。

## 已知仿真差异

- 小角度测试中，POS_VEL 回零最大残差约 `0.009 rad`，MIT 约 `0.025 rad`。这是当前 PhysX 惯量、重力和驱动参数的仿真残差，不作为实机精度结论。
- MoveIt 会提示部分仅用于显示的拆分 Mesh 没有独立碰撞几何，但本轮所有规划和执行均成功。
- 手眼标定没有相机实拍数据，因此只验证配置、25 姿态轨迹和两种控制模式的 dry-run。

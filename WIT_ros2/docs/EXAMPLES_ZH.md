# 调试与 MoveIt 应用 Demo

每个编号对应 [WIT_commissioning/demos](../../WIT_commissioning/demos) 中一个独立程序。
DM 和 Panthera-HT 共用 `00`、`01`、`02`，按 `configs/active.yaml` 加载相应配置。
Panthera-HT 的三个应用示例链接其 MoveIt 工作区的可执行文件，直接用 Python 或 ROS 2 Launch 启动。

## 启动

构建后，在第一个终端启动 MoveIt 仿真：

```bash
python WIT_ros2/run.py build
python WIT_ros2/run.py moveit
```

在第二个终端直接运行一个程序。以下两个入口都运行 Panthera-HT 的笛卡尔正弦：

```bash
python WIT_commissioning/demos/Wit_Rebot_HT/10_Wit_rebot_cartesian_sine.py
python WIT_ros2/run.py demo 10_Wit_rebot_cartesian_sine
```

可列出当前活动产品的程序，或给指定程序传 ROS 参数：

```bash
python WIT_ros2/run.py demo --list
python WIT_ros2/run.py demo 13_Wit_rebot_draw_text --ros-args -p text:=WIT
```

真机后端沿用 `witd --serve` 和 `python WIT_ros2/run.py runtime`，Demo 使用同一个
MoveIt 接口。通过统一入口启动时，同一产品的 Demo 按单实例运行。

Panthera-HT 实机 `runtime` 的默认关节规划速度上限为 `0.50 rad/s`，
可通过 `velocity_limit` 提高，最高为 `1.5 rad/s`。
10 的默认速度倍率为 `0.30`，加速度倍率为 `0.50`。正向和反向路径由 MoveIt 按会话限值定时，执行前会打印每段规划速度峰值。
短行程、起停和换向会限制峰值。两段都完成后回到 `home`，回零的两项倍率最高为 `0.30`。

在另一个终端可记录关节参考、`witd` 下发的位置和关节反馈。运行完 Demo 后，在记录终端按 Ctrl+C 保存 CSV。

```bash
python WIT_ros2/run.py record-tracking logs/ros2_tracking.csv
```

## 程序清单

先使用通用调试入口。Panthera-HT 的应用示例位于 `WIT_commissioning/demos/Wit_Rebot_HT/`。

| 程序 | 功能 | ROS 2 入口 |
|---|---|---|
| `00_Wit_rebot_get_state.py` | 电机状态 | `run.py monitor` |
| `01_Wit_rebot_gravity_compensation.py` | 重力补偿 | `run.py gravity` |
| `02_Wit_rebot_kinematics.py` | 正逆运动学 | `run.py mit`、`run.py posvel` |
| `10_Wit_rebot_cartesian_sine.py` | 笛卡尔正弦 | `11_run_cartesian_sine_trajectory` |
| `12_Wit_rebot_draw_heart.py` | 绘制爱心 | `14_run_draw_heart` |
| `13_Wit_rebot_draw_text.py` | 绘制文字 | `15_run_draw_text` |

已加载 HT 工作区时，三个 MoveIt 应用也可用
`ros2 run panthera_moveit_commander <执行名称>` 启动。
在通过统一入口操作真机时，受控退出由 ROS2 runtime 请求 `witd` 回零并失能。

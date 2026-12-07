# 调试与 MoveIt 应用 Demo

每个编号对应 [WIT_commissioning/demos](../../WIT_commissioning/demos) 中一个独立程序。
DM 和 Panthera-HT 共用 `00`、`01`、`02`，按 `configs/active.yaml` 加载相应配置。
10、12、13 调用 Panthera-HT MoveIt 工作区的可执行文件。14 夹香蕉和 16 香蕉放入盒子都可以独立用 Python 运行，也可通过 ROS2 让 MoveIt 规划完整路径。

## 启动

构建后，在第一个终端启动 MoveIt 仿真：

```bash
python WIT_ros2/run.py build
python WIT_ros2/run.py moveit
```

在第二个终端直接运行一个程序。以下两个入口都运行 Wit_Rebot_HT 的笛卡尔正弦：

```bash
python WIT_commissioning/demos/Wit_Rebot_HT/10_Wit_rebot_cartesian_sine.py
python WIT_ros2/run.py demo 10_Wit_rebot_cartesian_sine
```

可列出当前活动产品的程序，或给指定程序传 ROS 参数：

```bash
python WIT_ros2/run.py demo --list
python WIT_ros2/run.py demo 13_Wit_rebot_draw_text --ros-args -p text:=WIT
```

10、12、13 的真机后端沿用 `witd --serve` 和 `python WIT_ros2/run.py runtime`，Demo 使用同一个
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

先使用通用调试入口。Wit_Rebot_HT 的应用示例位于 `WIT_commissioning/demos/Wit_Rebot_HT/`。

| 程序 | 功能 | ROS 2 入口 |
|---|---|---|
| `00_Wit_rebot_get_state.py` | 电机状态 | `run.py monitor` |
| `01_Wit_rebot_gravity_compensation.py` | 重力补偿 | `run.py gravity` |
| `02_Wit_rebot_kinematics.py` | 正逆运动学 | `run.py mit`、`run.py posvel` |
| `10_Wit_rebot_cartesian_sine.py` | 笛卡尔正弦 | `11_run_cartesian_sine_trajectory` |
| `12_Wit_rebot_draw_heart.py` | 绘制爱心 | `14_run_draw_heart` |
| `13_Wit_rebot_draw_text.py` | 绘制文字 | `15_run_draw_text` |
| `14_Wit_rebot_pick_banana.py` | Gemini Pro Plus 识别、夹取并放回香蕉 | `run.py demo 14_pick_banana` |
| `16_Wit_rebot_pick_banana_to_box.py` | 抓取香蕉、放入开放纸盒并返回准备点 | `run.py demo 16_pick_banana_to_box` |

14 和 16 的相机确认、实机安全步骤见 [Wit_Rebot_HT 应用示例](../../WIT_commissioning/demos/Wit_Rebot_HT/README.md)。

抓取 Demo 的 ROS2 模式分两个终端运行：

```bash
# 终端 1：启动 MockSystem、MoveIt 和 RViz，提供规划服务
python WIT_ros2/run.py moveit

# 终端 2：识别并抓取香蕉
python WIT_ros2/run.py demo 14_pick_banana --live --control-mode posvel

# 或：识别香蕉与盒子，抓取后放入盒中
python WIT_ros2/run.py demo 16_pick_banana_to_box --control-mode posvel
```

14 使用 MoveIt 规划观察位到预抓取、直线接近和抬升，并沿已审核路径返回。16 另外规划盒口运输、下降、释放后撤和返回准备点。MoveIt 只提供规划，真实电机仍由同一个 `witd` 会话独占；不要同时启动 `run.py runtime` 或额外的 `witd --serve`。

已加载 HT 工作区时，三个 MoveIt 应用也可用
`ros2 run wit_rebot_ht_moveit_commander <执行名称>` 启动。
在通过统一入口操作真机时，受控退出由 ROS2 runtime 请求 `witd` 回零并失能。

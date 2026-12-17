# 调试与 MoveIt 应用 Demo

每个编号对应 [WIT_commissioning/demos](../../WIT_commissioning/demos) 中一个独立程序。
DM 和 Panthera-HT 共用 `00`、`01`、`02`，按 `configs/active.yaml` 加载相应配置。
10、12、13 调用 Panthera-HT MoveIt 工作区的可执行文件。14、16、17、18 四个抓取任务都可以独立用 Python 运行，也可通过 ROS2 让 MoveIt 规划完整路径。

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

## 12 号画爱心与 13 号写字、画标志

在仓库根目录运行。首次安装使用 `./Wit_Rebot_setup.sh ros2`。已有环境更新后重新运行
`python WIT_ros2/run.py build` 并重启 MoveIt。启动器会拒绝缺少闭爪检查的旧绘图可执行文件。

### 预演和仿真

第一个终端运行 `python WIT_ros2/run.py moveit` 启动 MoveIt Mock。要看动力学仿真，可改用
`python WIT_ros2/run.py mujoco`。同一个 ROS 域只保留一个控制会话。另一个交互终端任选一条命令运行。

```bash
# 只规划并在 RViz 预演
python WIT_commissioning/demos/Wit_Rebot_HT/12_Wit_rebot_draw_heart.py

# 仿真画爱心，分别使用竖直和水平画布
python WIT_commissioning/demos/Wit_Rebot_HT/12_Wit_rebot_draw_heart.py --sim
python WIT_commissioning/demos/Wit_Rebot_HT/12_Wit_rebot_draw_heart.py --sim --ros-args -p drawing_plane:=horizontal

# 统一入口和单独脚本共用同一任务
python WIT_ros2/run.py demo 13_Wit_rebot_draw_text --sim --ros-args -p text:=WIT
python WIT_commissioning/demos/Wit_Rebot_HT/13_Wit_rebot_draw_text.py --sim --ros-args -p svg_path:=WIT_tasks/drawing/wit_logo.svg
```

先查看 RViz 的 `/display_planned_path` 和 `/wit_drawing/shape`。计划包含按需闭爪、进场、落笔、绘制、抬笔、笔间移动和默认回零。
等终端提示后再操作，输入 `r` 回车重播，输入 `q` 回车取消。每次只选一个模式，写在 `--ros-args` 前面。

| 模式 | 在提示处按 Enter | 控制组件 |
|---|---|---|
| 默认或 `--preview` | 退出预演，不发运动命令 | 只需 MoveIt 和关节反馈 |
| `--sim` | 在仿真中执行当前计划 | 已启动的 Mock，或初始为 inactive 的 HT 纯仿真组件 |
| `--real` | 启用实机并执行当前计划 | 初始为 inactive 的 HT 实机组件 |

`mujoco-twin` 涉及实机，`--sim` 会拒绝它。切换后端、机械臂位置或现场障碍物变化时，取消后重新规划。
确认前清空夹爪间隙。执行时先用 `gripper` 组的 `close` 姿态合上夹爪，J7 对应 0 rad。
`L_finger_joint` 表示单指位移，单位为米。单指已在闭合位置 ±1 mm 内时跳过闭爪动作。
闭爪和手臂共用同一次确认。进入首段前必须连续 3 帧确认闭合及六轴起点，后续每段开始前复核夹爪。
反馈缺失、开度变化超限或闭爪失败都会中止。回零期间保持闭合，结束时不主动张开，失能后不保证夹持力。
此流程按空爪闭合规划，不适用于夹住有厚度的笔杆。

初始姿态的任一手臂关节偏离计划起点超过 0.010 rad 时，程序直接拒绝执行。相邻轨迹段衔接和最终回零时，
若最大关节偏差大于 0.010 rad 且不超过 0.025 rad，程序最多等待 1 秒，直至连续 3 帧新反馈中六轴偏差均不超过
0.010 rad 才放行。偏差超过 0.025 rad 或等待超时即停止。等待期间不追加纠偏运动。回零停用前始终要求连续 3 帧合格。

### 画布和图案

| 参数 | 说明 |
|---|---|
| `drawing_plane:=front` | 默认竖直面。中心取 MoveIt 命名姿态 `pose1` 的 `tcp_link` 位置，朝向随画布中心相对基座的方位变化 |
| `drawing_plane:=horizontal` | 水平 XY 面，默认中心为 `(0.30, 0.0, 0.18)` m，工具朝下 |
| `center_x`、`center_y`、`center_z` | 相对 `base_link` 的画布中心，单位为米。默认悬空演示，未测量实际纸面 |
| `tcp_offset_x`、`tcp_offset_y`、`tcp_offset_z` | 从 `tcp_link` 到实际笔尖的向量，在工具局部坐标系下以米表示，三项默认为零。工具局部 +X 指向画布 |
| `width`、`height` | 独立缩放宽高。爱心默认 100 × 90 mm，示例标志默认 100 × 36.7 mm，传参用米 |
| `lift_height`、`eef_step` | 默认沿画布法向抬笔 0.03 m，笛卡尔采样步长 0.003 m |

13 号接受 1 至 12 个英文字母或空格，省略 `text` 时在终端输入。`alphabet_preview:=true` 只展示字母表。
`print_waypoints:=false` 关闭逐点输出。使用 `svg_path` 时不要同时指定 `text` 或字母表预览。
SVG 仅支持 `svg`、`g`、`path` 和大小写 `M L H V Q C Z` 命令。请先把文本转路径并展开变换，
文件限制为 64 KiB、128 笔、采样后 4096 点。可参考[示例标志](../../WIT_tasks/drawing/wit_logo.svg)。

### 速度与反馈

Python 入口读取 `configs/active.yaml` 指向的 [commissioning 配置](../../WIT_commissioning/config/Wit_Rebot_commissioning.yaml)
中独立的 `drawing` 段。修改后重新启动对应进程。直接 `ros2 run` 使用 C++ 默认值或显式 ROS 参数。

| 参数 | 默认值 | 用途 |
|---|---:|---|
| `drawing_speed_m_s` | 0.075 | 绘制和笔间平移的 TCP 限速 |
| `lift_speed_m_s` | 0.10 | 抬笔、落笔的 TCP 限速 |
| `corner_acceleration_m_s2` | 1.5 | 根据离散路径转角限制法向加速度 |
| `trace_error_m` | 0.002 | 轮廓误差超过该值时标红，仅用于显示 |
| `joint_velocity_rad_s` | 1.0 | `runtime --drawing` 读取的关节规划限速，独立于抓取调参 |

MoveIt 先为轨迹定时。程序按各段 TCP 距离、时间和转向计算所需减速倍率，整段按最严格的采样区间延长时间。
原计划更慢时保留原定时，实际速度随路径变化。兼容参数 `point_time` 默认 0，设为正数可指定最小采样间隔（秒）。

黄色是目标轮廓，蓝色是由 `/joint_states` 正运动学计算的反馈轨迹，红色表示超出显示阈值。
每个反馈点到本笔目标折线的最近三维距离用于计算轮廓 RMS 和峰值。它能显示拐角偏离，无法单独衡量沿路径的跟随滞后，
也无法反映实体笔尖的装配误差。平均速度和绘制时间仅统计落笔绘制阶段，执行耗时还包括闭爪、进场、抬落笔、移动和回零。

### HT 实机入口

先退出同域仿真。核对已安装工具的偏移、支撑、工作区和急停条件。默认演示不控制接触力，现场画板和障碍物需单独建模。
在仓库根目录分别启动三个终端，已有同一 HT 服务时复用它。

```bash
# 终端 1
build/wit-rebot-ht-check/WIT_runtime/witd --serve
# 终端 2，等待 arm_controller 和 gripper_controller 均加载为 inactive
python WIT_ros2/run.py runtime --drawing
# 终端 3，检查完整预演后按提示确认
python WIT_commissioning/demos/Wit_Rebot_HT/12_Wit_rebot_draw_heart.py --real
```

写字时将第三个命令改为 `python WIT_commissioning/demos/Wit_Rebot_HT/13_Wit_rebot_draw_text.py --real`。
`--drawing` 兼容旧名称 `--heart`。正常完成后 Demo 会核对回零反馈，成组停用手臂和夹爪控制器，再停用硬件组件。

<a id="ht-drawing-recovery"></a>

### 绘图中断后提示「需要状态为 inactive」

**先排除通信故障。** 若 `witd` 报 `fault`、`motion feedback became stale`、`Connection refused`，
或实机组件为 `unconfigured`，不要按下面的正常回零步骤操作。`arm_controller` 仍可能显示 `active`，
RViz 也可能保留旧姿态。先在现场确认机械臂处于安全静止状态并有可靠机械支撑。按现场停机规程停止旧 ROS 会话和旧服务，
排查电源、USB、通信板和 CAN 连接。确认整机已失能、无其他进程占用串口时，在仓库根目录使用 HT 的失能探测。

```bash
build/wit-rebot-ht-check/WIT_runtime/witd --probe-disabled --rate-hz 25
```

若探测失败或有持续丢帧，请停止实机测试。只有七轴反馈恢复且故障原因已排除后，才按上面的实机入口重建会话，
核对连续反馈与实机姿态，先只预演。一次探测成功无法排除间歇性故障。

**保留终端 1 和 2。** 上一轮中断时，Demo 不追加回零或失能命令。新 Demo 会拒绝接管仍为 `active` 的会话。
不要直接关闭服务、断电或停用硬件。以下步骤仅适用于仍能正常控制的原 HT 实机会话，逐步核验，禁止整段粘贴执行。

1. 在第三个终端使用与原服务相同的 ROS 域，先只读检查。

   ```bash
   source /opt/ros/humble/setup.bash
   ros2 control list_hardware_components
   ros2 control list_controllers
   ros2 topic echo /joint_states --once
   ```

   若 `WitRebotHTRuntimeSystem`、`arm_controller` 和 `gripper_controller` 均已 `inactive`，无需再停用。
   仅当三者均为 `active`、夹爪已闭合且空载、反馈持续更新、无故障、无在途动作且无其他控制者时，才继续。
   如状态不符、反馈缺失或已处于 `protective_hold`，请保留现场并排查，勿强行切换。

2. 在原 RViz 的 MotionPlanning 中选 `arm`，将 Start State 设为 `<current>`，Goal State 设为 `home`。
   先点 **Plan** 检查整条路径。确认实机与画面一致、笔尖可无干涉撤离、工作区有足够净空且急停可用，再点 **Execute**。
   若路径穿过画板、工具或其他障碍物，停止操作。RViz 执行回零后组件仍会保持激活。

3. 重复第 1 步，只在回零执行成功、`joint1` 至 `joint6` 的位置连续多帧均在零位 ±0.010 rad 内、
   机械臂已静止且有可靠支撑、夹爪无负载、没有在途动作或其他控制者时，才成组停用两个控制器并复查。

   ```bash
   ros2 control switch_controllers --strict --deactivate arm_controller gripper_controller
   ros2 control list_controllers
   ros2 control list_hardware_components
   ros2 topic echo /joint_states --once
   ```

4. 确认 `arm_controller` 和 `gripper_controller` 均为 `inactive`、HT 硬件仍为 `active`，再核对零位、支撑和现场控制权。
   **下一条命令会直接失能，不能用来回零。** 任一条件不满足或上一步未成功时不要继续。

   ```bash
   ros2 control set_hardware_component_state WitRebotHTRuntimeSystem inactive
   ros2 control list_hardware_components
   ros2 control list_controllers
   ```

   确认 HT 硬件与控制器都已 `inactive` 后，可以保留前两个终端、重新启动绘图并检查新计划。

## 其他运行参数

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
| `13_Wit_rebot_draw_text.py` | 绘制英文或 SVG 轮廓 | `15_run_draw_text` |
| `14_Wit_rebot_pick_banana.py` | 活动相机识别、夹取并返回准备点 | `run.py demo 14_pick_banana` |
| `16_Wit_rebot_pick_banana_to_box.py` | 抓取香蕉、放入开放纸盒并返回准备点 | `run.py demo 16_pick_banana_to_box` |
| `17_Wit_rebot_graspnet_pick_banana.py` | GraspNet 夹取 | `run.py demo 17_graspnet_pick_banana` |
| `18_Wit_rebot_graspnet_pick_banana_to_box.py` | GraspNet 入盒 | `run.py demo 18_graspnet_pick_banana_to_box` |

离线复算和仿真后端选择见[统一任务入口](../../WIT_tasks/README.md)。
14、16、17、18 的相机确认、实机安全步骤见 [Wit_Rebot_HT 应用示例](../../WIT_commissioning/demos/Wit_Rebot_HT/README.md)。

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
实机退出行为取决于当前任务。退出 ROS 2 启动进程不会自动请求回零。

# 绘图与视觉抓取任务

## 绘图任务

[drawing](drawing/) 提供独立于 ROS 的 C++ 绘图计算。`shapes.cpp` 从爱心、英文或 SVG 生成有序二维笔画，
`canvas.hpp` 根据画布计算工具朝向，`timing.hpp` 根据 TCP 路径计算时间倍率及轮廓误差。
HT Demo 12、13 共用这些计算，MoveIt 负责三维规划和执行。参见[绘图教程](../WIT_ros2/docs/EXAMPLES_ZH.md)
和[维特标志轮廓](drawing/wit_logo.svg)。

## 视觉抓取任务

从仓库根目录运行 `./Wit_Rebot_setup.sh vision`，可加 `--check` 仅检查环境。参见[修改记录](CHANGELOG.md)。

从仓库根目录使用 `miniforge3/envs/wit-rebot/bin/python`。应用层负责场景、候选、规划和结果，
运动命令交给 `witd`。原生路径无需安装 ROS 2。需要在 RViz 验证路径时再启用 MoveIt。

| 编号 | 检测后如何选姿态 | 抬起后的目标 |
| --- | --- | --- |
| 14 | 局部几何 | 返回准备位等待选择 |
| 16 | 局部几何 | 放入同帧识别的盒子，返回准备位 |
| 17 | GraspNet | 返回准备位等待选择 |
| 18 | 多尺度 GraspNet | 放入同帧识别的盒子，返回准备位 |

18 号使用目标点到中位中心距离的第 90 百分位数选择首轮半径，向上取整至 5 mm。
候选少于 4 个时依次尝试小一档、大一档和原始半径，跳过重复尺度。
可在 `WIT_vision/graspnet/config/graspnet.yaml` 的 `targeting.local_context.adaptive`
调整推理范围。碰撞点云半径独立设置，当前为 150 mm。每个尺度的统计保存在
`confirmed.json` 的 `statistics.scales`。只有整机路径通过检查的姿态才能抑制相似候选。
全部失败时停止，不切换到 16 号。

## 实时预览与确认

四个实机 Demo 在识别、规划、抓取和返回准备位期间都保留实时视频。17、18 号在相机就绪后
后台加载 GraspNet。手动模式下，在观察位确认目标后按 Enter 固定一份 RGB-D 快照。
入盒任务同时固定盒子掩膜。推理只处理这一帧，之后的彩色视频用于观察，目标移动后应取消并重新识别。

桌面支持自动布局时，左边是实时视频，右边是 GraspNet 三维复核窗口。通过规划和碰撞检查后，
在**三维窗口**按 Enter 执行，按 Q 或 Esc 取消。橙色诊断姿态不能执行。
**相机窗口**的 Q 或 Esc 在锁帧前取消任务，锁帧后仅关闭预览。受控退出使用终端 Ctrl+C。
原有 `--auto-confirm` 仍跳过人工确认。独立终端保留画面至控制会话退出。

请在独立终端运行这四个 Demo。原生控制和 `--moveit` 规划共用同一个本地控制台。
若检测到旧网页终端留下的 `WTZN_ROS_SESSION_ID` 或 `WTZN_WEB_ENDPOINT`，程序会在探测设备前退出。
请先结束旧会话，再从新的独立终端启动。

## 先复算一份记录

把下方记录路径换成本机采集的目录。仓库不分发现场相机记录。只复用已识别的候选时，
用 `runtime` 环境即可。若要从原始帧重新识别，需要已经安装 `vision` 及模型权重。

```bash
PY=miniforge3/envs/wit-rebot/bin/python
RECORD=WIT_vision/graspnet/records/banana_uwi_fe33
"$PY" -m WIT_tasks 17 --record "$RECORD"
```

`--record` 读取 `banana.json`、`banana.npz` 和旧计划中的拍摄关节角。16、18 另需
`box.json`、`box.npz`、`box_rgbd.npz`。加 `--replay` 时从 `confirmed_rgbd.npz`
重新识别香蕉，入盒定位仍复用同一记录。旧记录没有外参摘要时程序会提示并用当前外参重算。
每次生成新目录。核对 `banana.plan.json` 和终端的 `Collision sweep`、`DRY RUN COMPLETE`。

## 切换后端

| 参数 | 行为 |
| --- | --- |
| `--backend preview` | 模块入口默认值。求 IK，复查路径，不启动相机和电机 |
| `--backend mujoco` | 使用已经启动的本机 MuJoCo 电机服务，端口 9765 |
| `--backend gazebo` | 使用本机 Gazebo 桥，端口 9766 |
| `--backend isaac` | 使用本机 Isaac Sim 桥，端口 9767 |
| `--backend real` | 现场相机与控制会话，拒绝历史帧 |

仿真需提供 `--record`，并启动独立仿真服务。每个服务同一时间由一个控制进程接管。
若已经用 ROS 2 的一体化仿真命令启动了 `witd`，不要再让独立任务占用同一端口。
MuJoCo 可在另一终端先运行下面的服务。

```bash
PYTHONPATH=WIT_mujoco miniforge3/envs/wit-rebot/bin/python -m wit_mujoco serve --product wit_rebot_ht_v1 --headless
```

在前面设置过 `PY` 和 `RECORD` 的终端运行仿真任务。

```bash
"$PY" -m WIT_tasks 17 --record "$RECORD" --backend mujoco
```

原始工作台没有香蕉刚体。相机记录只提供规划输入，不会在物理世界创建物体。
没有夹持反馈时，执行器仍会中止，路径通过不代表实物已抓住。

## 接入 MoveIt

另一终端运行 `python WIT_ros2/run.py moveit` 提供规划服务。用下面的命令只复查路径。

```bash
"$PY" -m WIT_tasks 17 --record "$RECORD" --moveit
```

也可以通过 `python WIT_ros2/run.py demo --list` 查看 ROS 入口。MoveIt 只返回路径，
执行器复查轨迹。规划服务不可用时直接报错。默认的 14、16、17、18 **编号脚本无参数运行
会启动实机并前往观察位**。模块入口 `python -m WIT_tasks` 需要显式选择现场模式。

## 代码入口

- `pick.py` 处理相机、观察位、确认和任务生命周期。
- `planning.py` 的 `detect` 与 `plan_scene` 使用独立视觉环境和运动学环境。
- `placement.py` 处理盒口、释放姿态与指爪余量。
- `backends.py` 选择执行目标并校验历史记录。禁止把离线输入切换到实机。
- `WIT_vision/graspnet/tools/Wit_Rebot_grasp_execute.py` 执行当前计划的复核与控制会话。

更换相机后核对 `WIT_description/urdf/Wit_Rebot_HT_accessories.yaml`，完成 15 号标定。
同一型号的不同设备也要复核序列号、内参和手眼外参。

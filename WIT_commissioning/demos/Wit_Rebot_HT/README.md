# Wit_Rebot_HT 应用示例

10、12、13 使用 HT 的 MoveIt 配置。14、15、16、17、18 自动读取
`WIT_description/urdf/Wit_Rebot_HT_accessories.yaml` 当前选择的 RGB-D 相机，
分别完成香蕉抓取、Eye-in-Hand 手眼标定和香蕉入盒。DM 和 HT 共用的电机监测、
重力补偿和正逆运动学在[上一级](../README.md)。

## 先验证抓取路径

14、16、17、18 共用 [任务层](../../../WIT_tasks/README.md)。编号脚本无参数时保留实机流程。
给任一抓取脚本加 `--record <本地记录目录>` 可离线复算，保留原始数据并生成新计划。

## 17 GraspNet 夹取香蕉

17 号 Demo 与 14 号共用活动相机、观察位、手眼外参、负载模型、IK、整机碰撞检查
和执行器，仅把普通局部几何候选替换为官方 GraspNet Baseline 候选。控制模式按硬件
配置固定为 POS_VEL，不提供运行时选择。

```bash
cd ~/WIT_rebot
conda activate wit-rebot
python WIT_commissioning/demos/Wit_Rebot_HT/17_Wit_rebot_graspnet_pick_banana.py
```

GraspNet 抓取香蕉并放入同帧识别的开放纸盒：

```bash
python WIT_commissioning/demos/Wit_Rebot_HT/18_Wit_rebot_graspnet_pick_banana_to_box.py
```

第一次 Enter 固化 YOLO 选中的香蕉 RGB-D 帧。随后程序在 GPU 上运行 GraspNet，并
打开与 Seed Demo 相同类型的 Open3D 三维审核窗口：场景和目标使用标定后的真实 RGB
着色，橙色包围框标出目标，绿色夹爪表示最终安全候选；第二次 Enter 接受已通过规划检查的候选并进入执行复检，Q/Esc 取消。如果最终安全候选为零，窗口会用橙色显示过滤前候选供
诊断，但这些姿态不能执行。候选无法到达、
与环境点云碰撞或夹爪 STL 触碰支撑面时，会在发送实机抓取命令前拒绝执行。

## 16 香蕉放入盒子

把香蕉和开放纸盒同时放在观察画面内，直接运行：

```bash
cd ~/WIT_rebot
conda activate wit-rebot
python WIT_commissioning/demos/Wit_Rebot_HT/16_Wit_rebot_pick_banana_to_box.py
```

输入 `1` 使用 POS_VEL（推荐，当前定位更准），输入 `2` 使用 MIT（运动更柔顺）。也可以直接指定：

```bash
python WIT_commissioning/demos/Wit_Rebot_HT/16_Wit_rebot_pick_banana_to_box.py --control-mode posvel
python WIT_commissioning/demos/Wit_Rebot_HT/16_Wit_rebot_pick_banana_to_box.py --control-mode mit
```

通过 ROS2 MoveIt 规划完整抓取、盒口运输、下降、撤离和返回准备点时，先在终端 1 启动规划服务：

```bash
python WIT_ros2/run.py moveit
```

然后在终端 2 运行独立的 16 号 ROS2 Demo：

```bash
python WIT_ros2/run.py demo 16_pick_banana_to_box --control-mode posvel
```

程序在同一张 RGB-D 确认帧中固化香蕉和盒子掩膜。画面同时出现香蕉黄框、盒子绿框和红色夹点后，按 Enter 才会开始运动。香蕉抓取与 14 号 Demo 共用同一规划链路：垂直抓不增加 Z 偏移；斜抓按照 HT 指爪前端跨度和姿态自动下降，再使用真实指爪 STL 检查最低点。机械臂抓起香蕉后先抬高，在盒口中心上方下降并松爪，然后向上撤离并返回 `banana_demo.observation_joints_rad` 定义的准备抓取点。准备点位于半空中，因此程序会继续保持控制器使能，绝不在该位置直接失能；确认回零路径清空后在终端按 Enter，机械臂才会受控回零并失能。

盒子的三维中心、支撑面方向、盒沿高度和开口尺寸均由本次深度图计算，不使用固定桌面高度。程序优先垂直放置；如果盒子接近机械臂工作空间边界，垂直姿态会使关节触限，则自动搜索最小可达放置倾角，并用 HT 指爪 STL 验证释放点处的最低指爪仍高于盒沿。盒子置信度不足、短边小于安全门限、任一 IK 不可达或整条关节路径碰撞检查失败时，程序会在发送抓取命令前拒绝执行。放置点保持在盒沿上方，夹爪不会主动插入纸盒内部。参数位于 `WIT_vision/graspnet/config/graspnet.yaml` 的 `banana_to_box_demo`。

## 15 手眼标定

相机固定在机械臂末端，CC200-15-11.25 ChArUco 标定板固定不动。程序先持续打开相机窗口，再运动到与 14 号抓取 Demo 相同的观察位；确认画面中标定板完整清晰后按 Enter，随后直接执行 25 个已验证的采集姿态，不插入额外过渡姿态，最后自动求解并验收。

先做无硬件检查：

```bash
cd ~/WIT_rebot
conda activate wit-rebot
python WIT_commissioning/demos/Wit_Rebot_HT/15_Wit_rebot_hand_eye_calibration.py --dry-run
```

相机型号只在 `Wit_Rebot_HT_accessories.yaml` 选择一次。型号配置不固定客户设备的
序列号；15 号 Demo 在启动电机前读取当前实机序列号。D405 和 Gemini 305 若是首次
接入，会自动从当前设备导出出厂 RGB-D 内参；随后生成的手眼外参也记录同一序列号。
抓取 Demo 会核对“实机、内参、手眼外参”三者身份，避免同型号不同实物误用标定。
同时连接多台同型号相机时，才需要在对应 `config/camera.yaml` 填写 `device.serial`。

使用 POS_VEL 或 MIT 采集：

```bash
python WIT_commissioning/demos/Wit_Rebot_HT/15_Wit_rebot_hand_eye_calibration.py
python WIT_commissioning/demos/Wit_Rebot_HT/15_Wit_rebot_hand_eye_calibration.py --control-mode posvel
python WIT_commissioning/demos/Wit_Rebot_HT/15_Wit_rebot_hand_eye_calibration.py --control-mode mit
```

直接运行且不带 `--control-mode` 时，输入 `1` 选择 POS_VEL，输入 `2` 选择 MIT。

默认只在带时间戳的记录目录生成 `hand_eye_candidate.yaml` 和 `REPORT.md`，不会改动正式外参。确认本次结果可信后，可重新采集并在通过 `8 mm / 1°` 门限时自动备份、启用新外参：

```bash
python WIT_commissioning/demos/Wit_Rebot_HT/15_Wit_rebot_hand_eye_calibration.py \
  --control-mode posvel --promote
```

采集中相机由一个长驻进程独占，窗口不会在各姿态之间反复关闭。程序必须收到首张
ChArUco 预览帧的就绪信号，随后把 J7 张开到最大位置 `2.0 rad` 并保持，才会让机械臂
前往观察位；相机启动失败时不会再误报窗口已经打开。执行器只有到达对应姿态后才授权
采一张。25 个目标之间仍由底层轨迹规划器
遵守速度和加速度限制连续运动，但不会额外插入中间关节点。按 Q/Esc 关闭相机窗口或
在终端按 Ctrl+C 会中止本轮；机械臂控制终端随后执行安全回零和失能。

曝光、白平衡、分辨率和同步方式由当前型号目录下的 `config/camera.yaml` 管理，不在
Demo 内复制相机参数。D405 当前固定使用 20 ms 曝光和增益 16；Gemini 305 当前使用
设备自动曝光。

## 14 夹取香蕉

运行前必须已经生成并验收当前所选相机的 `intrinsics.yaml` 和 `hand_eye.yaml`；否则
程序会在打开电机前直接拒绝执行。

**直接用 Python**。激活项目环境后，在一个终端运行。回放从上一次记录的 RGB-D 帧重新识别香蕉。实机模式现场拍摄，使用当前关节反馈计算目标。

```bash
cd ~/WIT_rebot
conda activate wit-rebot
python WIT_commissioning/demos/Wit_Rebot_HT/14_Wit_rebot_pick_banana.py --replay
python WIT_commissioning/demos/Wit_Rebot_HT/14_Wit_rebot_pick_banana.py --live
```

**通过 ROS2 使用 MoveIt**。在第一个终端启动项目的 Wit_Rebot_HT MoveIt 和 RViz。

```bash
cd ~/WIT_rebot
python WIT_ros2/run.py moveit
```

第二个终端运行回放。MoveIt 从拍摄时的实测姿态规划到预抓取位，再为指尖 `tcp_link` 规划接近和抬升的笛卡尔直线，发布轨迹到 RViz。在本轮记录目录可以查看 MoveIt 返回的六轴路径 `moveit_paths.json`。

```bash
cd ~/WIT_rebot
conda activate wit-rebot
python WIT_ros2/run.py demo 14_pick_banana --replay
python WIT_ros2/run.py demo 14_pick_banana --live
```

ROS2 实机使用规划结果中的关节路径点。POS_VEL 沿用本机抓取限速和逐点到位检查，放回和撤离沿原路返回。RViz 动画采用 MoveIt 规划时序，实机逐点运行的耗时可能更长。从上电观察到 J7 软夹和回零，全程由同一个 `witd` 持有电机。实机启动前，退出 `runtime`、占用串口的 `witd --serve` 以及相机预览。当前手眼文件记录的是临时支架，安装位置有变化时通过 `--hand-eye` 指定新标定。

启动 `--live` 前先清空工作区并托住机械臂。相机和识别器就绪后，机械臂会自动前往 `graspnet.yaml` 的 `banana_demo.observation_joints_rad`，它取自 12 月 5 日示教日志 `witd_gravity_1796441668246.csv` 回零前最后一帧（149.885490 s）的六轴反馈。到位后才接受抓取确认；用于定位的图像必须采自拍摄位到位之后。实际的预抓位由本次香蕉的深度和手眼变换计算。

预览是可拖动、可缩放的单窗口，按 **F** 可切换全屏。黄框标出香蕉，绿框标出其他识别结果，每个框显示类别和原始置信度（如 `banana 0.91`）。类别来自 `WIT_vision/yolo/config/yoloe.yaml` 的 `classes`。左上角分别显示实测视频帧率、YOLO 检测频率和推理设备。有红色准星时，在窗口按一次 **Enter** 授权抓取这根香蕉；程序复核夹点后前往预抓位、下降至半高、软夹、抬升、放回并回零。确认前按 **Esc** 取消，执行中可在终端按 **Ctrl+C** 请求受控退出。

YOLO 优先使用视觉环境中的 CUDA，窗口左上角会显示 `cuda:0` 或 `cpu`。可用 `WIT_vision/graspnet/Wit_Rebot_run.sh -c 'import torch; print(torch.__version__, torch.cuda.is_available())'` 检查。现场曝光单独配置在 `graspnet.yaml` 的 `banana_demo.color_exposure`。

终端显示中文进度，`execution.log` 保存详细动作与到位反馈，`camera.log` 保存相机日志。`confirmed.target.png` 和 `banana.target.png` 分别记录确认和复核时的夹点。14 号的运动时间和分阶段限速在 `configs/controllers/Wit_Rebot_HT/posvel.yaml` 的 `grasp_motion` 中设置，实际速度仍受各轴实机限速约束。

每次运行都会输出本轮记录目录，`banana.target.png` 是识别图，`banana.plan.json` 是规划
结果或拒绝原因。回放依赖本机保留的 `ordinary_grasp_20261201_134049.npz` 和同名
`.plan.json`。实机默认从 HT 配件 YAML 同时选择相机驱动和动力学负载：Gemini Pro Plus
为 63 g、D405 总成为 80 g、Gemini 305 临时总成为 100 g。POS_VEL、MIT、重力补偿
和抓取均通过同一 `active_payload()` 链路把质量、质心和惯量传给 `witd`。实测支架发生
变化时，应更新配件 YAML 中对应型号的质量/质心/惯量，而不是在 Demo 中写补偿常量。

## 10、12、13 的 MoveIt 启动环境

终端1从仓库根目录启动MoveIt：

```bash
./WIT_ros2/scripts/Wit_Rebot_HT.sh moveit
```

终端2使用统一入口列出或运行示例，无需手动加载多个工作区：

```bash
./WIT_ros2/scripts/Wit_Rebot_HT.sh examples
./WIT_ros2/scripts/Wit_Rebot_HT.sh example 10_Wit_rebot_cartesian_sine
```

### 12 画爱心和 13 写字、画标志

先启动 `python WIT_ros2/run.py moveit` 或 `python WIT_ros2/run.py mujoco`，另开终端在仓库根目录运行。
默认仅预演，`--sim` 允许在仿真中执行，`--real` 需要单独启动 HT 实机服务。
在提示出现后输入 `r` 回车可重播，`q` 回车取消。直接按 Enter 在预演模式退出，在执行模式开始运动。
执行模式下先合上 J7 夹爪，连续 3 帧确认闭合后机械臂才进场。绘制和回零期间保持闭合，结束时不发张开指令。
已闭合时跳过闭爪动作。请在确认前清空夹爪间隙，预演、重播和取消均不会驱动夹爪。

```bash
python WIT_commissioning/demos/Wit_Rebot_HT/12_Wit_rebot_draw_heart.py
python WIT_commissioning/demos/Wit_Rebot_HT/12_Wit_rebot_draw_heart.py --sim
python WIT_commissioning/demos/Wit_Rebot_HT/13_Wit_rebot_draw_text.py --sim --ros-args -p text:=WIT
python WIT_commissioning/demos/Wit_Rebot_HT/13_Wit_rebot_draw_text.py --sim --ros-args -p svg_path:=WIT_tasks/drawing/wit_logo.svg
```

[绘图说明](../../../WIT_ros2/docs/EXAMPLES_ZH.md)包含画布和笔尖参数、反馈误差读法与实机启动流程。

## 示例列表

| 程序 | ROS 2 可执行文件 | 功能 |
|---|---|---|
| `10_Wit_rebot_cartesian_sine.py` | `11_run_cartesian_sine_trajectory` | 笛卡尔正弦轨迹，默认一个往返，可用 `cycles` 调整 |
| `12_Wit_rebot_draw_heart.py` | `14_run_draw_heart` | 逐笔绘制爱心 |
| `13_Wit_rebot_draw_text.py` | `15_run_draw_text` | 英文笔画或 SVG 路径，可传入 `text:=WIT` |
| `14_Wit_rebot_pick_banana.py` | — | Gemini Pro Plus 识别并夹取香蕉 |
| `15_Wit_rebot_hand_eye_calibration.py` | — | 25 姿态 Eye-in-Hand 自动采集、求解与验收 |
| `16_Wit_rebot_pick_banana_to_box.py` | — | 同帧识别香蕉与盒子，放入盒中后返回准备抓取点 |
| `17_Wit_rebot_graspnet_pick_banana.py` | — | YOLO 选目标，GraspNet 生成六自由度候选，固定 POS_VEL 执行 |
| `18_Wit_rebot_graspnet_pick_banana_to_box.py` | — | GraspNet 自动选择完整碰撞检查通过的姿态，放入同帧识别的盒子并返回观察位 |

也可以在已经手动加载ROS2与工作区环境的终端中直接运行：

```bash
ros2 run wit_rebot_ht_moveit_commander 11_run_cartesian_sine_trajectory
```

以下两个原生 ROS 命令默认只在 RViz 中预演。

```bash
ros2 run wit_rebot_ht_moveit_commander 14_run_draw_heart
ros2 run wit_rebot_ht_moveit_commander 15_run_draw_text --ros-args -p text:=WIT
```

直接启动 C++ 节点使用编译时默认值。要使用活动调试配置中的 `drawing` 参数，请用上面的 Python 入口。

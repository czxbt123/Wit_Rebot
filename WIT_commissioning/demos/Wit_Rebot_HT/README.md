# Wit_Rebot_HT 应用示例

10、12、13 使用 HT 的 MoveIt 配置。14 使用 Gemini Pro Plus 完成抓取，15 使用同一相机和观察位完成 Eye-in-Hand 手眼标定，16 把香蕉抓入开放纸盒并返回准备抓取点。DM 和 HT 共用的电机监测、重力补偿和正逆运动学在[上一级](../README.md)。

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

采集中相机由一个长驻进程独占，窗口不会在各姿态之间反复关闭。执行器只有到达对应姿态后才授权采一张。25 个目标之间仍由底层轨迹规划器遵守速度和加速度限制连续运动，但不会额外插入中间关节点。按 Q/Esc 关闭相机窗口或在终端按 Ctrl+C 会中止本轮；机械臂控制终端随后执行安全回零和失能。

为避免室内 50 Hz 灯光频闪，彩色相机固定使用 20 ms 曝光，不开自动曝光。程序在第 1 张标定图之前仅通过增益自动调到目标亮度，然后锁定增益和白平衡；后续 25 张图不再改变成像参数。目标亮度及增益范围在 `WIT_vision/camera/geminiproplus/config/camera.yaml` 的 `brightness_tuning` 中调整。

## 14 夹取香蕉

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

每次运行都会输出本轮记录目录，`banana.target.png` 是识别图，`banana.plan.json` 是规划结果或拒绝原因。回放依赖本机保留的 `ordinary_grasp_20261201_134049.npz` 和同名 `.plan.json`。实机默认读取 `configs/active.yaml` 选择的负载。当前 Gemini Pro Plus 与支架的实测总质量为 72.33 g，质心和惯量取自 CAD。更换组件后可用 `--payload` 指定对应的负载文件。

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

爱心和`WIT`绘图默认按每个轨迹点`0.10 s`执行，使末端运动与颜色进度在RViz中保持
同步。如需更慢，可提高`point_time`：

```bash
./WIT_ros2/scripts/Wit_Rebot_HT.sh example 14_run_draw_heart --ros-args -p point_time:=0.15
```

输入并绘制英文字母（1-12 个，可包含空格）：

```bash
./WIT_ros2/scripts/Wit_Rebot_HT.sh example 15_run_draw_text
```

也可以直接通过参数输入：

```bash
./WIT_ros2/scripts/Wit_Rebot_HT.sh example 15_run_draw_text --ros-args -p text:=HELLO
```

文字轨迹使用 FreeType 读取标准 DejaVu Sans 字体的平面轮廓，完整支持 `A-Z` 和 `a-z`；
曲线使用高密度贝塞尔采样，字符数量增加时会自动缩小字号和线宽。

默认文字模式在 `shape_drawing.cpp` 顶部通过 `kTextDrawingMode` 选择。`CENTERLINE`
是默认机械臂书写模式：每个 `LINE_STRIP` 就是一笔有序 MoveIt2 笛卡尔轨迹，显示线与
末端实际路径一致。`OUTLINE` 保留 FreeType 字形轮廓；`SOLID` 保留平面实心字面演示。
`marker_line_width` 用于调整单线或轮廓的显示线宽，
`solid_brush_radius` 用于调整实心模式中末端接触时黄色转蓝色的范围。

`CENTERLINE` 包含 `a-z` 全部小写字母的独立有序笔画。直线段仅保留端点，椭圆弧至少
采样 32 段，贝塞尔曲线至少采样 24 段。终端默认按以下格式输出画布平面的有序
`(x,y)` 坐标：

```text
a 【第1笔】: 49 ordered (x,y) points
  a 【第1笔】 point=1: (..., ...)
a 【第2笔】: 2 ordered (x,y) points
  a 【第2笔】 point=1: (..., ...)
```

这些列表只包含落笔轨迹，不包含笔画之间的抬笔空移路径。传入
`--ros-args -p print_waypoints:=false` 可关闭坐标打印。

字形检查时可以只在 RViz 发布两行蓝色单线字母（第一行 `A-Z`，第二行
`a-z`），机械臂不会运动：

```bash
./WIT_ros2/scripts/Wit_Rebot_HT.sh example 15_run_draw_text \
  --ros-args -p alphabet_preview:=true
```

检查完成后在运行终端按 Enter 退出。
`SOLID` 模式的机械臂轨迹也使用字面内部的往复扫描填充；只有 `OUTLINE` 模式会沿
FreeType 字形边界运动。

所有运动示例使用较低速度，并在结束时回到 MoveIt 的 `home` 零位。运行期间按
`Ctrl+C` 会先取消可取消的轨迹，再以 0.10 的速度缩放回到 `home`，确认回零后以
退出码 130 结束；不要在回零日志出现前重复按 `Ctrl+C`。

## 示例列表

| 程序 | ROS 2 可执行文件 | 功能 |
|---|---|---|
| `10_Wit_rebot_cartesian_sine.py` | `11_run_cartesian_sine_trajectory` | 笛卡尔正弦轨迹，默认一个往返，可用 `cycles` 调整 |
| `12_Wit_rebot_draw_heart.py` | `14_run_draw_heart` | 逐笔绘制爱心 |
| `13_Wit_rebot_draw_text.py` | `15_run_draw_text` | 输入并绘制文字，也可传入 `text:=WIT` |
| `14_Wit_rebot_pick_banana.py` | — | Gemini Pro Plus 识别并夹取香蕉 |
| `15_Wit_rebot_hand_eye_calibration.py` | — | 25 姿态 Eye-in-Hand 自动采集、求解与验收 |
| `16_Wit_rebot_pick_banana_to_box.py` | — | 同帧识别香蕉与盒子，放入盒中后返回准备抓取点 |

也可以在已经手动加载ROS2与工作区环境的终端中直接运行：

```bash
ros2 run wit_rebot_ht_moveit_commander 11_run_cartesian_sine_trajectory
```

先在 RViz 显示完整黄色轮廓，再让末端沿轮廓绘制：

```bash
ros2 run wit_rebot_ht_moveit_commander 14_run_draw_heart
ros2 run wit_rebot_ht_moveit_commander 15_run_draw_text --ros-args -p text:=WIT
```

两个绘图示例默认在正对机械臂底座的竖直画布上显示细黄色轮廓，等待 3 秒再运动；黄色
未走部分和蓝色已走部分位于同一平面，并随末端运动实时此消彼长。多笔图形会自动抬笔。传入
`--ros-args -p drawing_plane:=horizontal` 可以切换回水平 XY 画布。完整参数和验收方法见
[MoveIt 应用 Demo](../../../WIT_ros2/docs/EXAMPLES_ZH.md)。

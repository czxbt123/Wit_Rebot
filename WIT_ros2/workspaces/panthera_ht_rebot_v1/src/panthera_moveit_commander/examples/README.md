# Panthera-HT ReBot C++ 示例

本目录统一保存 Panthera-HT `panthera_ht_rebot_v1` 的 17 个独立 C++ 示例。相同或仅参数
不同的演示已经合并，每种功能只保留一个入口；共享实现不作为独立示例。遥操作示例未包含。

## 启动环境

终端1从仓库根目录启动MoveIt：

```bash
./WIT_ros2/scripts/panthera_ht.sh moveit
```

终端2使用统一入口列出或运行示例，无需手动加载多个工作区：

```bash
./WIT_ros2/scripts/panthera_ht.sh examples
./WIT_ros2/scripts/panthera_ht.sh example 01_status_monitor
./WIT_ros2/scripts/panthera_ht.sh example 02_status_forward_kinematics
```

爱心和`WIT`绘图默认按每个轨迹点`0.10 s`执行，使末端运动与颜色进度在RViz中保持
同步。如需更慢，可提高`point_time`：

```bash
./WIT_ros2/scripts/panthera_ht.sh example 14_run_draw_heart --ros-args -p point_time:=0.15
```

输入并绘制英文字母（1-12 个，可包含空格）：

```bash
./WIT_ros2/scripts/panthera_ht.sh example 15_run_draw_text
```

也可以直接通过参数输入：

```bash
./WIT_ros2/scripts/panthera_ht.sh example 15_run_draw_text --ros-args -p text:=HELLO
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
./WIT_ros2/scripts/panthera_ht.sh example 15_run_draw_text \
  --ros-args -p alphabet_preview:=true
```

检查完成后在运行终端按 Enter 退出。
`SOLID` 模式的机械臂轨迹也使用字面内部的往复扫描填充；只有 `OUTLINE` 模式会沿
FreeType 字形边界运动。

所有运动示例使用较低速度，并在结束时回到 MoveIt 的 `home` 零位。运行期间按
`Ctrl+C` 会先取消可取消的轨迹，再以 0.10 的速度缩放回到 `home`，确认回零后以
退出码 130 结束；不要在回零日志出现前重复按 `Ctrl+C`。

## 示例列表

| 可执行文件 | 功能 |
|---|---|
| `01_status_monitor` | 查看六轴位置、速度和力矩反馈 |
| `02_status_forward_kinematics` | 当前状态正运动学 |
| `03_status_record_joint_trajectory` | 轨迹记录为 CSV |
| `04_run_move_home` | MoveIt 安全回零 |
| `05_run_inverse_kinematics` | 末端小位移逆运动学与执行 |
| `06_run_joint_position_velocity` | 带速度/加速度缩放的关节运动 |
| `07_run_synchronized_joint_arrival` | 多关节同时到达 |
| `08_run_cartesian_position_velocity` | 笛卡尔位置路径 |
| `09_run_quintic_zero_velocity_interpolation` | 五次零端点速度插值 |
| `10_run_joint_sine_trajectory` | 关节正弦轨迹 |
| `11_run_cartesian_sine_trajectory` | 笛卡尔正弦轨迹 |
| `12_run_gravity_friction_impedance_observer` | 重力+摩擦+PD 阻抗项计算 |
| `13_run_draw_circle` | XY 平面连续画圆 |
| `14_run_draw_heart` | 逐笔绘制爱心 |
| `15_run_draw_text` | 输入并绘制文字，也可传入 `text:=WIT` |
| `16_run_pick_red_cube` | 红色方块抓取序列 |
| `17_run_replay_joint_trajectory` | CSV 轨迹回放 |

也可以在已经手动加载ROS2与工作区环境的终端中直接运行：

```bash
ros2 run panthera_moveit_commander 01_status_monitor
ros2 run panthera_moveit_commander 02_status_forward_kinematics
ros2 run panthera_moveit_commander 10_run_joint_sine_trajectory
```

先在 RViz 显示完整黄色轮廓，再让末端沿轮廓绘制：

```bash
ros2 run panthera_moveit_commander 14_run_draw_heart
ros2 run panthera_moveit_commander 15_run_draw_text --ros-args -p text:=WIT
```

两个绘图示例默认在正对机械臂底座的竖直画布上显示细黄色轮廓，等待 3 秒再运动；黄色
未走部分和蓝色已走部分位于同一平面，并随末端运动实时此消彼长。多笔图形会自动抬笔。传入
`--ros-args -p drawing_plane:=horizontal` 可以切换回水平 XY 画布。完整参数和验收方法见
`WIT_ros2/docs/EXAMPLES_ZH.md`。

记录与回放：

```bash
ros2 run panthera_moveit_commander 03_status_record_joint_trajectory --ros-args \
  -p duration:=10.0 -p output_path:=/tmp/wit_demo.csv
ros2 run panthera_moveit_commander 17_run_replay_joint_trajectory --ros-args \
  -p input_path:=/tmp/wit_demo.csv
```

## 力矩控制边界

当前Panthera-HT MockSystem 和 `witd` ROS 2 hardware interface 只导出 `position` 命令接口，
以及 `position/velocity` 状态接口。因此重力、摩擦和阻抗
示例会执行安全的位置保持并计算/显示相应力矩项，但不会绕过 `witd` 直接向 USB/CAN
发送原始力矩。要进行真正的力矩阻抗控制，应先在 runtime 与 ros2_control 层增加经过
限幅、看门狗和故障处理的 effort/MIT 命令接口。

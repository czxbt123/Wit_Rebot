# WIT_ros2 构建、启动与验证

所有命令默认从仓库根目录执行：

```bash
cd /path/to/WIT_rebot
```

## 1. 准备环境

```bash
source /opt/ros/humble/setup.bash
test "$ROS_DISTRO" = humble && echo "ROS2 Humble 已加载"
```

`display` 入口还需要：

```bash
sudo apt update
sudo apt install ros-humble-joint-state-publisher \
  ros-humble-joint-state-publisher-gui
```

需要补齐工作区依赖时执行：

```bash
rosdep install --from-paths \
  WIT_ros2/workspaces/common/src \
  WIT_ros2/workspaces/panthera_ht_rebot_v1/src \
  WIT_ros2/workspaces/dm_rebot_v1/src \
  --ignore-src -r -y --rosdistro humble
```

## 2. 查看和校验登记内容

```bash
PYTHONPATH="$PWD/WIT_ros2${PYTHONPATH:+:$PYTHONPATH}" \
python3 -m wit_ros2 list

PYTHONPATH="$PWD/WIT_ros2${PYTHONPATH:+:$PYTHONPATH}" \
python3 -m wit_ros2 validate --product all
```

`validate` 检查公共包、产品 `package.xml`、配置登记和 launch 文件是否一致，不会启动节点。

## 3. 构建

Panthera-HT：

```bash
source /opt/ros/humble/setup.bash
PYTHONPATH="$PWD/WIT_ros2${PYTHONPATH:+:$PYTHONPATH}" \
python3 -m wit_ros2 build --product panthera_ht_rebot_v1
```

达妙：

```bash
source /opt/ros/humble/setup.bash
PYTHONPATH="$PWD/WIT_ros2${PYTHONPATH:+:$PYTHONPATH}" \
python3 -m wit_ros2 build --product dm_rebot_v1
```

每次命令都会先构建 `workspaces/common`，再构建所选产品。只构建某些产品包可增加
`--packages-select <包名...>`；公共工作区仍会先完整构建。

## 4. 启动入口

模块入口只有四种：`display`、`fake`、`moveit`、`runtime`。

### 4.1 纯模型显示

```bash
source /opt/ros/humble/setup.bash
PYTHONPATH="$PWD/WIT_ros2${PYTHONPATH:+:$PYTHONPATH}" \
python3 -m wit_ros2 run \
  --product panthera_ht_rebot_v1 --entrypoint display
```

把产品改为 `dm_rebot_v1` 可显示达妙版本。输入来自关节状态滑块；预期 RViz 中模型随滑块
变化，但没有 `move_group`、轨迹控制器或物理仿真。

### 4.2 MoveIt MockSystem

Panthera-HT：

```bash
source /opt/ros/humble/setup.bash
PYTHONPATH="$PWD/WIT_ros2${PYTHONPATH:+:$PYTHONPATH}" \
python3 -m wit_ros2 run \
  --product panthera_ht_rebot_v1 --entrypoint moveit
```

达妙：

```bash
source /opt/ros/humble/setup.bash
PYTHONPATH="$PWD/WIT_ros2${PYTHONPATH:+:$PYTHONPATH}" \
python3 -m wit_ros2 run \
  --product dm_rebot_v1 --entrypoint moveit
```

`--entrypoint fake` 与 `moveit` 当前启动同一个 `demo.launch.py`。预期节点包括
`robot_state_publisher`、`ros2_control_node`、`move_group`、RViz 和控制器 spawner。

在 RViz 的 MotionPlanning 面板选择 `arm`，拖动目标后点击 `Plan` 或
`Plan & Execute`。这是运动学/规划虚拟硬件，不会驱动 MuJoCo 或真机。

### 4.3 Panthera-HT 真机 runtime

> 真机会运动。必须先完成标定、限位、急停和独立 `witd` commissioning，并清空工作空间。

先按顶层 `docs/BUILD_CPP_ZH.md` 构建 C++。终端 1 启动唯一硬件所有者；以下路径以实际
构建目录为准：

```bash
cd /path/to/WIT_rebot
build/cpp/WIT_runtime/witd --serve --backend wit
```

终端 2 启动 ROS2：

```bash
cd /path/to/WIT_rebot
source /opt/ros/humble/setup.bash
PYTHONPATH="$PWD/WIT_ros2${PYTHONPATH:+:$PYTHONPATH}" \
python3 -m wit_ros2 run \
  --product panthera_ht_rebot_v1 --entrypoint runtime
```

默认连接 `127.0.0.1:8765`，主轴速度限制 `0.5 rad/s`，夹爪速度限制 `0.004 m/s`。
当前达妙 runtime 的 6 关节描述与公共插件的 7 关节要求不匹配，不应按上述方式启动。

## 5. 运行中验证

在已加载产品环境的另一个终端执行：

```bash
source /opt/ros/humble/setup.bash
source WIT_ros2/workspaces/common/install/setup.bash
source WIT_ros2/workspaces/panthera_ht_rebot_v1/install/setup.bash

ros2 node list
ros2 control list_controllers
ros2 topic info /joint_states -v
ros2 topic echo /joint_states --once
ros2 action list | grep follow_joint_trajectory
```

Mock 模式下 `joint_state_broadcaster`、`arm_controller` 和 Panthera 的
`gripper_controller` 应为 `active`。达妙控制器名称为 `rebotarm_controller`。

### 5.1 Panthera 编号示例

Panthera 的 17 个独立示例按 `01–17` 排序：`status` 只查看或记录状态，`run` 会规划、
执行或回放运动。查看当前清单：

```bash
./WIT_ros2/scripts/panthera_ht.sh examples
```

运行时使用完整编号名称：

```bash
# 只查看状态
./WIT_ros2/scripts/panthera_ht.sh example 01_status_monitor

# 会执行机械臂运动
./WIT_ros2/scripts/panthera_ht.sh example 04_run_move_home
```

完整的 `01–17` 功能表和参数见
[ROS2 示例程序运行与验证](EXAMPLES_ZH.md)。

## 6. 自动测试

仓库级测试：

```bash
python3 -m pytest WIT_ros2/tests -q
```

colcon 测试会先测试 common，再测试产品工作区：

```bash
source /opt/ros/humble/setup.bash
PYTHONPATH="$PWD/WIT_ros2${PYTHONPATH:+:$PYTHONPATH}" \
python3 -m wit_ros2 test --product panthera_ht_rebot_v1
```

## 7. 退出与常见问题

- 在启动终端按一次 `Ctrl+C`，等待 launch 子进程退出后再切换入口。
- `No module named wit_ros2`：确认命令从仓库根目录执行且 `PYTHONPATH` 包含 `WIT_ros2`。
- 缺少 `install/setup.bash`：先执行对应产品的 `build`。
- `display` 找不到滑块包：安装第 1 节的两个 ROS 包，无需重新构建。
- `/joint_states` 有多个发布者：上一轮入口尚未退出；不要同时运行 display、Mock 和 runtime。
- ROS2、MuJoCo 和 Isaac Sim 各自使用模块入口，仓库根目录不设置含义模糊的统一快捷脚本。
- 当前没有 `--entrypoint mujoco`，不要照旧文档输入该参数。

上层程序的命令和效果见 [ROS2 示例程序运行与验证](EXAMPLES_ZH.md)。

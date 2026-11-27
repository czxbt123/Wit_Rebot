# WIT_ros2 构建、启动与验证

所有命令默认从仓库根目录执行：

```bash
cd /path/to/WIT_rebot
```

## 1. 准备环境

日常使用不需要执行 `source`。统一入口会在子进程内部加载 ROS2 和活动产品工作区：

```bash
python WIT_ros2/run.py --help
```

只有直接调用 `ros2 node list` 等原生命令时，当前终端才需要手动加载环境。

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
python WIT_ros2/run.py list
python WIT_ros2/run.py validate
```

`validate` 检查公共包、产品 `package.xml`、配置登记和 launch 文件是否一致，不会启动节点。

## 3. 构建

构建 `configs/active.yaml` 当前选中的产品：

```bash
python WIT_ros2/run.py build
```

切换产品时应先完整修改顶层 `configs/active.yaml` 的产品组合，再运行同一条构建命令；
不要只在ROS层临时覆盖型号。

开发者或CI确实需要构建非活动产品时，可使用底层CLI：

```bash
PYTHONPATH="$PWD/WIT_ros2" \
python3 -m wit_ros2 build --product dm_rebot_v1
```

每次命令都会先构建 `workspaces/common`，再构建所选产品。只构建某些产品包可增加
`--packages-select <包名...>`；公共工作区仍会先完整构建。

## 4. 启动入口

用户入口包括 `display`、`moveit`、`runtime`、`gravity`、`mit` 和 `posvel`。

### 4.1 纯模型显示

```bash
python WIT_ros2/run.py display
```

把产品改为 `dm_rebot_v1` 可显示达妙版本。输入来自关节状态滑块；预期 RViz 中模型随滑块
变化，但没有 `move_group`、轨迹控制器或物理仿真。

### 4.2 MoveIt MockSystem

```bash
python WIT_ros2/run.py moveit
```

`--entrypoint fake` 与 `moveit` 当前启动同一个 `demo.launch.py`。预期节点包括
`robot_state_publisher`、`ros2_control_node`、`move_group`、RViz 和控制器 spawner。

仓库通过公共包 `wit_moveit_humble_compat` 启动 Humble 的 `move_group`，避免其已知的
Ctrl+C 析构段错误。该兼容层不参与运动学、规划或轨迹执行；退出时控制器和硬件仍先按
ROS2 的正常生命周期停机。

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
python WIT_ros2/run.py runtime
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

### 5.1 Panthera 应用 Demo

Panthera 只安装会规划并执行运动的 MoveIt 应用 Demo。查看当前清单：

```bash
./WIT_ros2/scripts/panthera_ht.sh examples
```

运行时使用完整编号名称：

```bash
./WIT_ros2/scripts/panthera_ht.sh example 04_run_move_home
```

完整功能表和 ROS2 运行方式见 [ROS2 应用 Demo](EXAMPLES_ZH.md)。

## 6. 自动测试

仓库级测试：

```bash
python3 -m pytest WIT_ros2/tests -q
```

colcon 测试会先测试 common，再测试产品工作区：

```bash
python WIT_ros2/run.py test
```

## 7. 退出与常见问题

- 在启动终端按一次 `Ctrl+C`，等待 launch 子进程退出后再切换入口。
- `run.py` 会自动定位模块和项目Python；不要从安装目录复制该文件单独运行。
- 缺少 `install/setup.bash`：先执行对应产品的 `build`。
- `display` 找不到滑块包：安装第 1 节的两个 ROS 包，无需重新构建。
- `/joint_states` 有多个发布者：上一轮入口尚未退出；不要同时运行 display、Mock 和 runtime。
- ROS2、MuJoCo 和 Isaac Sim 各自使用模块入口，仓库根目录不设置含义模糊的统一快捷脚本。
- 当前没有 `--entrypoint mujoco`，不要照旧文档输入该参数。

上层程序的命令和效果见 [ROS2 示例程序运行与验证](EXAMPLES_ZH.md)。

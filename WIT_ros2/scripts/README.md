# Panthera-HT ROS2运行脚本

所有命令都可以从仓库内外的任意目录执行；脚本会自动定位仓库根目录、加载
ROS2 Humble，并设置项目所需的`PYTHONPATH`。

```bash
# 首次使用或源码修改后构建
./WIT_ros2/scripts/panthera_ht.sh build

# 只显示模型，用关节滑块控制姿态
./WIT_ros2/scripts/panthera_ht.sh display

# MockSystem仿真：MoveIt规划并执行，不连接真实机械臂
./WIT_ros2/scripts/panthera_ht.sh moveit

# 真机：必须先在另一个终端启动witd --serve
./WIT_ros2/scripts/panthera_ht.sh runtime
```

其他命令：

```bash
./WIT_ros2/scripts/panthera_ht.sh validate
./WIT_ros2/scripts/panthera_ht.sh test
./WIT_ros2/scripts/panthera_ht.sh help
```

## C++示例

不为每个示例生成重复的启动脚本，统一通过`example`子命令运行。先在终端1启动
MoveIt：

```bash
./WIT_ros2/scripts/panthera_ht.sh moveit
```

终端2列出或运行示例：

```bash
./WIT_ros2/scripts/panthera_ht.sh examples
./WIT_ros2/scripts/panthera_ht.sh example 02_status_forward_kinematics
./WIT_ros2/scripts/panthera_ht.sh example 14_run_draw_heart
./WIT_ros2/scripts/panthera_ht.sh example 03_status_record_joint_trajectory --ros-args \
  -p duration:=10.0 -p output_path:=/tmp/wit_demo.csv
```

清单只包含 17 个去重后的独立示例目标，不包含公共实现 `example_support.*`、
`shape_drawing.*`，旧 `test_*` 和 `commander_template` 也不再安装为 ROS 可执行入口。

`display`、`moveit`和`runtime`共用单实例锁。同一时间只能运行一个入口；如需
切换，请先在旧终端按`Ctrl+C`，再启动新入口。这可以避免多套控制器同时发布
`/joint_states`导致模型在不同位姿之间跳动。

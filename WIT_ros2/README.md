# WIT ROS2

本目录管理同一套 **ReBot机械臂平台** 的ROS2适配。`达妙`与`Panthera-HT`只区分runtime后端；ROS2不加载厂商SDK、不打开串口/CAN，真机统一由`WIT_runtime/witd`拥有。

产品专用消息、MoveIt和显示包放在`workspaces/<product_id>/src/`；共享描述安装器和`witd`桥接放在`workspaces/common/src/`。不要提交`build/`、`install/`、`log/`、厂商SDK或嵌套`.git/`。

| 产品标识 | 机械臂平台 | 电机版本 | 工作区 | ROS包数 |
|---|---|---|---|---:|
| `panthera_ht_rebot_v1` | ReBot机械臂 | Panthera-HT电机 | `workspaces/panthera_ht_rebot_v1/` | 3 |
| `dm_rebot_v1` | ReBot机械臂 | 达妙电机 | `workspaces/dm_rebot_v1/` | 4 |

公共工作区包含两个薄适配包：

- `wit_description_ros`：从顶层`WIT_description`安装唯一模型资产；
- `wit_runtime_ros2_control`：把`ros2_control`位置接口适配到本机`WIT_RPC/1`。

## 统一命令

在仓库根目录 `/path/to/WIT_rebot` 执行：

Panthera-HT常用操作也可以直接使用统一脚本（可从任意目录执行）：

```bash
./WIT_ros2/scripts/panthera_ht.sh build
./WIT_ros2/scripts/panthera_ht.sh display
./WIT_ros2/scripts/panthera_ht.sh moveit
./WIT_ros2/scripts/panthera_ht.sh runtime
```

脚本会自动加载ROS2环境，并防止同一产品的多个启动实例互相冲突。完整说明见
[`scripts/README.md`](scripts/README.md)。

```bash
# 查看产品、包角色和启动入口
PYTHONPATH="$PWD/WIT_ros2${PYTHONPATH:+:$PYTHONPATH}" python3 -m wit_ros2 list

# 不依赖ROS环境的结构校验
PYTHONPATH="$PWD/WIT_ros2${PYTHONPATH:+:$PYTHONPATH}" python3 -m wit_ros2 validate --product all

# 加载ROS2 Humble后分别构建
source /opt/ros/humble/setup.bash
PYTHONPATH="$PWD/WIT_ros2${PYTHONPATH:+:$PYTHONPATH}" python3 -m wit_ros2 build --product panthera_ht_rebot_v1
PYTHONPATH="$PWD/WIT_ros2${PYTHONPATH:+:$PYTHONPATH}" python3 -m wit_ros2 build --product dm_rebot_v1
```

活动工作区不包含真机SDK，因此构建ROS2不会引入串口或CAN依赖。

构建后启动示例：

```bash
# 不弹出电机选择菜单，直接使用默认的Panthera-HT版本
source /opt/ros/humble/setup.bash
PYTHONPATH="$PWD/WIT_ros2${PYTHONPATH:+:$PYTHONPATH}" python3 -m wit_ros2 run --entrypoint moveit

# 脚本运行时仍可明确指定产品
source WIT_ros2/workspaces/panthera_ht_rebot_v1/install/setup.bash
PYTHONPATH="$PWD/WIT_ros2${PYTHONPATH:+:$PYTHONPATH}" python3 -m wit_ros2 run --product panthera_ht_rebot_v1 --entrypoint moveit

source WIT_ros2/workspaces/dm_rebot_v1/install/setup.bash
PYTHONPATH="$PWD/WIT_ros2${PYTHONPATH:+:$PYTHONPATH}" python3 -m wit_ros2 run --product dm_rebot_v1 --entrypoint moveit
```

MoveIt与MuJoCo不再直接连接。MoveIt只使用MockSystem或`witd`真机运行时；
MuJoCo的模型、动作与仿真循环在顶层`WIT_mujoco`中独立运行。

连接真机时先单独启动`witd --serve`，再运行`runtime`入口。ROS2进程退出或
RPC连接中断时，`witd`按统一策略立即失能。

详细说明：

- [目录规范](docs/ARCHITECTURE_ZH.md)
- [构建与运行](docs/BUILD_AND_RUN_ZH.md)
- [示例程序运行、输入与验证](docs/EXAMPLES_ZH.md)

MuJoCo模型、动作测试和仿真循环由顶层 `WIT_mujoco` 管理，本目录不再保存MuJoCo模型或仿真包。Gazebo后端也不属于本目录。

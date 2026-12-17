# WIT Visualization

从仓库根目录运行 `./Wit_Rebot_setup.sh runtime`，可加 `--check` 仅检查环境。参见[修改记录](CHANGELOG.md)。

WIT 的可选可视化工具层。目前提供 Python MeshCat 查看器，用于显示 URDF、
FK/IK 结果和离线轨迹。它不拥有串口/CAN，也不进入 200 Hz 实机控制循环。
`wit_visualization.reference_trajectory` 保存仅供显示与算法对照的 Python
测地线/CLIK 实现；生产轨迹插值继续由 `WIT_control` C++ 提供。

依赖方向：

```text
WIT_visualization
        -> WIT_pinocchio Python reference API
        -> WIT_description / configs robot facts
```

`WIT_core`、`WIT_control`、`WIT_runtime` 和 `WIT_pinocchio` C++ 生产链路均不得
反向依赖本包。

开发环境安装：

```bash
pip install -e WIT_pinocchio
pip install -e WIT_visualization
```

直接从仓库运行：

```bash
python WIT_visualization/wit_visualization/meshcat/fk_viewer.py
python WIT_visualization/wit_visualization/meshcat/frame_viewer.py
python WIT_visualization/wit_visualization/meshcat/ik_viewer.py
python WIT_visualization/wit_visualization/meshcat/trajectory_viewer.py
```

`frame_viewer.py` 会在模型上显示 `base_link`、`joint1`～`joint6` 和
`tcp_link`：红色为 `+X`、绿色为 `+Y`、蓝色为 `+Z`。它支持在终端输入六个
机械臂关节角以及可选的第七个夹爪电机角度（度），并同步更新坐标轴。添加
`--include-gripper` 可显示 J7 对应的左右夹指移动关节。该工具只执行离线正运动学，
不访问串口、CAN 或电机。

物理仿真不属于本包：接触、摩擦和控制器闭环响应分别由 `WIT_mujoco` 或
`WIT_isaac_sim` 承担。

# WIT_description 修改记录

## 2026-12-17 · HT J4 限位

原对称限位会排除部分负角度并放宽正角度。HT 的 URDF 和 Xacro 同步 J4 为 −120°～+90°。离线运行 `python -m pytest -q WIT_description/tests` 核对产品配置和模型。未做实机验证。

## 2026-12-17

HT 安装 D405 后，原观察位等三个姿态报告 `link5` 与 `camera_link` 相交。
旧 CAD 将 J6 输出法兰归入 `link5`，且 SDK 相机支架与 WIT 腕部的安装参考面相差 1.63 mm。
将法兰的 2,856 个三角面按原零位装配位置移至 `link6`，D405 网格沿 `link6` 的 +X 平移
1.63 mm，同步更新腕部和相机的简化碰撞盒。Gemini 305 单独保留原占位网格。
关节原点、TCP、手眼外参、动力学参数和碰撞规则保持原值。

从仓库根目录运行 `miniforge3/envs/wit-rebot/bin/python -m pytest -q WIT_description/tests`。
独立检查显示与碰撞几何，并在 J6 的 −2.5 至 +2.5 rad 范围采样 501 点。
`link5` 与 D405 的最小模型间隙约 1.00 mm，仍能检出相机与底座相交的反例。
ROS 2 复测见 `WIT_ros2/CHANGELOG.md`。MuJoCo 完成 100 步无界面仿真，
Isaac 仅校验生成的 USD，Gazebo 仅检查资源。未验证实物间隙。

## 2026-12-16

仿真相机固定为 63 g 时会与现装配不符。现在 MJCF 与 Isaac 转换共用相机、指环和手柄配置。模型来源、安装孔位和架构说明已合入 README。

验证时切换三种相机及拆除状态，检查几何、质量和安装父帧。

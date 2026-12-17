# WIT_mujoco 修改记录

## 2026-12-17 · 连续绘图时 J7 再次启用失败

连续运行 12、13 号时，仿真夹爪可能停在柔性限位外少许。旧逻辑在重新启用时复用上一轮位置参考，
或从越界的模拟开度初始化参考，导致下一次保持失败。重新启用 POS_VEL 时按当前反馈初始化，
仅将 J7 内部参考约束到 0 至 2 rad，保留原始位置、反馈和外部命令校验。

`python -m pytest -q WIT_mujoco/tests/actions/test_control_server.py` 通过 11 项，包含两个开度边界。
启动 `python WIT_ros2/run.py mujoco --headless` 后在同一会话按[绘图教程](../WIT_ros2/docs/EXAMPLES_ZH.md)
依次执行竖直爱心、WIT 文字、水平爱心和 SVG。四次都确认回零并停用仿真组件。未连接实机。

## 2026-12-17 · HT J4 限位

HT 场景沿用旧对称范围会与控制器不一致。J4 改为 −120°～+90°。离线运行 `python -m pytest -q WIT_mujoco/tests/test_registry.py`，另通过注册表加载 HT scene 核对 joint4.range。未做实机验证。

## 2026-12-16

HT 的 MJCF 在编译前注入已选配件，07 和 08 从部署文件选择 witd。

验证时验证模型步进、附件选择和本机仿真电机反馈。08 包含真实机械臂，离线验证不运行它。

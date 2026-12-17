# WIT_tasks 修改记录

## 2026-12-17 · 抽出可复用的绘图计算

爱心和字形生成原来与 MoveIt 执行写在一个源文件中，难以单独检查笔顺和画布。`drawing/`
现在独立计算二维笔画、画布坐标系、轨迹时间倍率和反馈到目标折线的距离。保留原字形，
增加受限 SVG 路径及六笔 WIT 示例。抽取前后对照的 149 笔共 1777 个采样点逐字节相同。

构建后执行 `ctest --test-dir WIT_ros2/workspaces/Wit_Rebot_HT/build/wit_rebot_ht_moveit_commander -R '^drawing_' --output-on-failure`。
画布、图形与定时 3 项通过，覆盖退化路径、错误 SVG、转弯和反馈统计。测试不连接硬件。

## 2026-12-17

旧网页终端曾让 14、16、17、18 号复用网页的 ROS 控制会话。移除网页抓取接口后，
这些任务统一按相机就绪、控制台启动、受控退出、关闭预览的顺序执行。
保留独立 `--moveit` 规划。检测到旧会话变量会在选择控制模式及探测 USB 前停止。
从仓库根目录运行 `miniforge3/envs/wit-rebot/bin/python -m pytest -q WIT_tasks/tests/test_routes.py`。
离线覆盖四个编号及两个旧变量的拒绝路径，未连接机械臂。

18 号在单一裁剪范围内找不到可用姿态时会提前停止。现在预加载和离线重新识别均
传入 `--adaptive-context`，无合格候选时报告尝试过的半径并拒绝执行。16、17 保留
原有算法。完整记录可用 `python WIT_commissioning/demos/Wit_Rebot_HT/18_Wit_rebot_graspnet_pick_banana_to_box.py --replay --record <记录目录>`
复算。缺少历史计划的失败帧另用原图及对应 CSV 观察位稳定段末次反馈离线验证。
运行 `PYTHONPATH=.:WIT_vision miniforge3/envs/wit-rebot/bin/python -m pytest -q WIT_tasks/tests WIT_vision/tests/test_grasp_plan.py`
通过 26 项。未启动硬件。

14、16、17、18 在规划前写入 `preview.stop`，导致抓取时看不到视频。现由会话退出时统一回收预览。
17、18 在相机就绪后预加载一次 GraspNet。仅当确认帧发布完成后才触发推理，取消时回收子进程。
从根目录运行 `python -m pytest -q WIT_tasks/tests` 验证确认与取消。用 17 号历史记录
`banana_19_bqiag` 离线复算，路径复查 1,644 个采样点通过。未下发实机命令。

## 2026-12-16

抓取和入盒曾通过子脚本转发参数。现在统一选择检测、放置和执行后端，历史场景不能进入实机分支。

验证时对四个编号复算旧帧，检查相机身份、路径复检和后端互斥。

MuJoCo 的折叠起点在保持后 J4 约为 -0.00512 rad，首帧 link2 与 link5 的模型重叠约
0.14 mm。原先检查了没有实际执行的起点直达预抓点。独立仿真现在先检查到观察位的轨迹，
只在各轴距零位小于 0.01 rad 时沿用观察位首帧最多 0.5 mm 的容差，后续采样仍拒绝重叠。
复测方法见 README。17 号在默认空场景到达抓取点，仿真反馈位置误差 1.009 mm，
夹爪报告 EMPTY 后取消抬升并回零。未验证真实物体的夹持。

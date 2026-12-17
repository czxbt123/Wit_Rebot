# WIT_vision 修改记录

## 2026-12-17

旧网页终端下线后，抓取执行器仍保留网页 REST 控制适配，香蕉预览还会按约 10 Hz 写入 JPEG。
已删除这两条路径。独立控制台按原流程受控回零。观察位和抓取入口检测到旧会话变量时拒绝启动。
运行 `miniforge3/envs/wit-rebot/bin/python -m pytest -q WIT_vision/tests/test_grasp_session.py` 验证拒绝和模拟控制台退出，
运行 `PYTHONPATH=.:WIT_vision WIT_vision/graspnet/env/bin/python -m pytest -q WIT_vision/tests/test_banana_live_preview.py`
验证锁帧后仍刷新且不再编码 JPEG。未连接硬件。

用相同的 1280×720 合成 RGB 图像（随机种子 17）循环 150 帧，模拟 30 Hz 时间戳，在独立进程中仅切换
旧 JPEG 写入路径。两次均向模拟显示器提交 150 帧，主循环耗时从 0.464 s 降至 0.229 s，
进程峰值 RSS 从 428328 KiB 变为 423868 KiB。未运行 YOLO 或实际显示器，不能据此推算实机帧率。

独立实时入口曾同时引用 Gemini 305 的标定、Gemini Pro Plus 的旧版 SDK 和已迁移的
`wit-pinocchio`。现在 YOLO、GraspNet、观察位和规划预演默认读取 HT 配件选择，
只在载入旧款适配器时引入 v1 Python SDK，观察位控制台和预演统一用 `wit-rebot`。
独立窗口按 G 后只锁定推理输入，画面继续刷新。快照补齐深度内参与深度到彩色的变换，
离线分析优先使用计划记录的外参与快照变换。

在仓库根目录运行 `PYTHONPATH=.:WIT_vision WIT_vision/graspnet/env/bin/python -m pytest -q WIT_vision/tests/test_standalone_vision_camera.py`。
已离线验证默认选择、禁用拒绝、显式覆盖、历史帧回放和模拟实时画面。
两个启动器均已分别构造三款相机的适配器，未启动相机数据流、桌面窗口或机械臂。

18 号在目标较小时常出现 60 mm 裁剪无有效候选，前置去重还会淘汰可达姿态。
按目标点云半径自适应裁剪并按需补充相邻尺度，同一帧复用模型与 150 mm 碰撞点云。
用已通过整机验碰的姿态做去重。复现时在仓库根目录运行
`WIT_CAMERA_ROOT="$PWD/WIT_vision/camera/realsense_d405" WIT_vision/graspnet/Wit_Rebot_run.sh "$PWD/WIT_vision/graspnet/tools/Wit_Rebot_infer.py" --input "$PWD/WIT_vision/graspnet/records/banana_p2g59e8t/confirmed_rgbd.npz" --target-class banana --adaptive-context --output /tmp/wit18.json`。
去掉自适应参数可对照单尺度输出。视觉环境下 test_graspnet_geometry.py 和
test_ordinary_grasp_geometry.py 共 35 项通过。

12 月 17 日 11:15 至 11:20 的七帧 D405 数据在 RTX 4060 Laptop 上各批加载一次模型。
单尺度 8.45 s，峰值 RSS 1418904 KiB，七帧输出与旧版一致。多尺度 14.46 s，
峰值 RSS 1654080 KiB，有候选帧从 1 增至 6。使用每轮 CSV 观察位稳定段末帧、
当前外参及同帧盒子定位离线规划，完整通过从 0 增至 4。新增六帧规划批次
29.80 s，峰值 RSS 513556 KiB。2dth4eno 无候选，mgjglx3o、zzz_n35k 指爪间隙
未过检查。以上仅为历史失败样本复算，未验证实机。

香蕉抓取原先等确认后才加载 GraspNet。现在支持先加载权重，通过标准输入接收一次确认信号。
锁帧后预览停止发起 YOLO 请求，独立刷新彩色画面，深度中断不再影响彩色预览。
支持自动布局的桌面可将 Open3D 与视频并排显示。
运行 `PYTHONPATH=.:WIT_vision WIT_vision/graspnet/env/bin/python -m pytest -q WIT_vision/tests/test_banana*.py`
检查锁帧、刷新和窗口位置。用 `banana_19_bqiag/confirmed_rgbd.npz` 在 RTX 4060 Laptop 上离线对照，
原单次推理 4.16 秒，预加载 1.98 秒，触发后 2.16 秒。推理进程峰值 RSS 从 1,416,916 KiB 变为
1,425,872 KiB，6 个候选一致。模拟 30 FPS 输入并运行 YOLO 和 GraspNet 时，推理期间
2.48 秒刷新 74 帧。显示调用由计数器代替，未验证实际桌面和实机帧率。

手眼采集在等待 `WIT> ` 时遇到底层进程退出，原先 pexpect 只展示帮助信息的末尾。
共享执行器改用项目的 wit-rebot 环境启动运动控制台，将启动全过程写到本轮
`console_startup.log`，提前退出或超时时优先输出 `witd` 错误行。启动成功后解除日志绑定。
从仓库根目录运行 `PYTHONPATH=WIT_vision WIT_vision/graspnet/env/bin/python -m pytest -q WIT_vision/tests/test_hand_eye*.py`。
已验证模拟控制台正常启动和带长帮助文本的异常退出，未连接实机。

## 2026-12-16

逐候选加载碰撞模型导致耗时与内存升高。现在只在同一请求内顺序复用，并重置支撑平面、障碍、夹爪开度与余量。补齐推理 API 兼容层。

验证时对比同一输入下的完整计划，并用碰撞样本验证复用前后的拒绝结果。

# YOLOE 目标分割

本模块使用 `yoloe-26l-seg.pt` 对[当前相机](../README.md#独立视觉入口)的彩色图像做开放词汇检测和
实例分割。它与 GraspNet 共用 `WIT_vision/graspnet/env`，不会重复安装 PyTorch
和 CUDA，也不直接访问机械臂控制接口。

```text
yolo/
├── config/yoloe.yaml       # 模型、提示词和阈值
├── models/                 # YOLOE与MobileCLIP权重，不提交Git
├── records/                # 标注图与检测JSON，不提交Git
├── tools/Wit_Rebot_detect.py         # 图片/相机单帧检测
├── tools/Wit_Rebot_observe_and_detect.py # 到固定观察位后启动识别
├── wit_yolo/runtime.py     # YOLOE适配器
└── Wit_Rebot_run.sh                  # 复用GraspNet GPU环境
```

只读相机测试：

```bash
cd "$(git rev-parse --show-toplevel)/WIT_vision/yolo"
./Wit_Rebot_run.sh tools/Wit_Rebot_detect.py --live --class cup --class banana
```

持续实时窗口：

```bash
./Wit_Rebot_run.sh tools/Wit_Rebot_live_viewer.py --target-class banana
```

窗口按键：

- `G` 锁定当前 RGB-D 帧并在后台运行一次 GraspNet。窗口继续刷新实时画面和耗时，保存的结果对应按键时的帧。
- `V`：按需查看最近一次完成的 GraspNet 3D 候选；该窗口会等待手动关闭。
- `M`：显示或隐藏彩色掩膜；只改变画面，后台抓取计算仍使用掩膜。
- `S`：保存当前 YOLOE 画面。
- `Q`/`Esc`：退出；如果后台推理尚未完成，会在窗口保持响应的同时等待其安全清理。

GraspNet 完成后不会自动打开阻塞式 3D 窗口。按 `V` 后，3D窗口中灰色为场景，黄色
为目标点云；关闭3D窗口后会返回实时识别。
3D窗口默认使用相机观察方向，并只显示目标附近的场景区域。GraspNet 输入采用目标
附近 6 cm 的局部环境和 25% 目标加权采样；候选还会经过碰撞、目标距离和 NMS 去重。
绿色短线表示检测到的支撑面法向。
如果没有候选通过全部安全约束，窗口会用橙色显示 NMS 后的诊断候选；橙色姿态仅用于
检查网络输出和过滤原因，明确不可直接发送给机械臂执行。

推荐通过统一入口先移动到已验证观察位，再打开单视角识别：

```bash
cd "$(git rev-parse --show-toplevel)/WIT_vision/yolo"
./Wit_Rebot_run.sh tools/Wit_Rebot_observe_and_detect.py --target-class banana
```

程序默认使用 POS_VEL 和 `graspnet/config/graspnet.yaml` 中保存的
`banana_demo.observation_joints_rad`，可用 `--control-mode mit` 切换控制模式。
按终端提示输入 `y` 确认前往观察位。到位后自动打开实时窗口。按
`G` 等待候选保存完成后，直接按 `Q`/`Esc` 即可进入 MeshCat 规划。关闭规划后按现有
安全流程回零并失能。换用另一处工作区时，可通过 `--pose` 指向另一份
经过实机验证且包含 `ready_joints_rad` 的姿态文件。

只检查姿态和即将发送的关节命令，不使能电机：

```bash
./Wit_Rebot_run.sh tools/Wit_Rebot_observe_and_detect.py --target-class banana --dry-run
```

指定本次选择的目标：

```bash
./Wit_Rebot_run.sh tools/Wit_Rebot_detect.py --live \
  --class "blue coffee cup" \
  --class "water bottle" \
  --target-class "blue coffee cup"
```

输出为 `records/*.png` 和同名 JSON。类别是运行时文本提示，修改配置或命令行
不需要重新训练。模型只负责感知，不代表目标可达或抓取安全。

与 GraspNet 联合生成指定物体的抓取候选：

```bash
cd "$(git rev-parse --show-toplevel)/WIT_vision/graspnet"
./Wit_Rebot_run.sh tools/Wit_Rebot_infer.py --live \
  --target-class banana \
  --yolo-class banana \
  --yolo-class cup \
  --preview
```

共享环境位于 `WIT_vision/graspnet/env/`；模型权重位于
`WIT_vision/yolo/models/`。这两个大目录均被 `.gitignore` 排除，不会意外上传 Git。

# GraspNet 抓取候选生成

这里集成官方 **GraspNet Baseline（PointNet++）**，使用面向 RealSense
数据的 `checkpoint-rs.tar`。抓取候选来自[当前相机](../README.md#独立视觉入口)的深度点云。

该模块只生成候选抓取位姿，不直接连接 `witd`、不使能电机，也不会执行抓取。
当前已经提供只读的 `Wit_Rebot_grasp_plan_preview.py`，用于完成手眼坐标变换、三段 IK 和
MeshCat 预演；它仍不是执行器，不能把生成的 JSON 直接发送给机械臂。

## 目录

```text
graspnet/
├── config/graspnet.yaml       # 模型、工作空间和后处理参数
├── checkpoints/               # 权重，不提交 Git
├── env/                       # 独立 Python/CUDA 环境，不提交 Git
├── records/                   # 输入快照和候选结果，不提交 Git
├── tools/Wit_Rebot_infer.py             # 单帧离线/实机推理入口
├── tools/Wit_Rebot_grasp_plan_preview.py# 安全候选的只读 IK/MeshCat 预演
├── vendor/graspnet-baseline/  # 固定版本官方源码，不提交 Git
├── vendor/graspnetAPI/        # 固定版本官方 API，不提交 Git
├── wit_graspnet/              # WIT 坐标和运行时适配层
└── Wit_Rebot_run.sh                     # 固定环境启动器
```

## 当前相机几何

推理在 `depth_optical_frame` 中进行，单位为米：X 向右、Y 向下、Z 向前。
程序按实际深度帧的分辨率缩放当前相机的深度内参。候选随后通过厂家 `depth_to_color` 外参转换到
`color_optical_frame`，以便继续使用现有手眼标定。

## 使用

官方示例数据（不会打开相机）：

```bash
cd "$(git rev-parse --show-toplevel)/WIT_vision/graspnet"
./Wit_Rebot_run.sh tools/Wit_Rebot_infer.py --example
```

当前相机的单帧只读推理

```bash
./Wit_Rebot_run.sh tools/Wit_Rebot_infer.py --live
```

指定物体的完整链路（YOLOE 分割 → RGB-D 掩膜映射 → GraspNet）：

```bash
./Wit_Rebot_run.sh tools/Wit_Rebot_infer.py --live \
  --target-class banana \
  --yolo-class banana \
  --yolo-class cup \
  --yolo-class bottle \
  --preview
```

`--target-class` 会自动加入提示词；额外的 `--yolo-class` 用于同时观察其他物体。
`--preview` 会在推理完成后弹出 Open3D 三维结果。深度点通过当前相机的
`depth_to_color` 外参和带畸变彩色内参投影到 RGB 图像，场景与目标显示真实颜色；
橙色包围框标出目标，同时显示 GraspNet 夹爪候选。只有按 `Enter` 才接受本轮候选；
按 `Q`、`Esc` 或直接关闭窗口都会取消，后续不会进入机械臂规划。二维检测投影仍保存
为 `.preview.png`，但不再用它代替三维候选审核。

绿色夹爪是已通过全部安全过滤的候选。若最终候选为零，窗口仍会用橙色显示 NMS 后的
预测姿态，帮助判断是网络没有预测还是安全过滤过严；橙色姿态只用于诊断，不能通过
Enter 授权执行。语义占用检查使用单独的 10 mm 目标关联容差，吸收 RGB 掩膜和深度
投影在曲面边缘的毫米级错位；网络碰撞点云、真实指尖 STL 和支撑面检查仍保留原来的
更严格阈值。

若要在实时窗口中按键触发GraspNet：

```bash
cd "$(git rev-parse --show-toplevel)/WIT_vision/yolo"
./Wit_Rebot_run.sh tools/Wit_Rebot_live_viewer.py --target-class banana
```

按 `G` 将当前帧交给后台 GraspNet，窗口继续显示实时画面和累计耗时。推理完成后
结果自动保存但不会隐式阻塞流程；按 `V` 可选择打开3D候选窗口，关闭后继续实时识别。
如果目标是进入后续 MeshCat 规划，则无需按 `V`，直接按 `Q`/`Esc`。
按 `M` 可隐藏或显示彩色掩膜，隐藏后仍会使用掩膜提取目标点云。
目标必须同时处在彩色与深度有效视场内，否则程序会拒绝空点云，而不是生成错误抓取。

需要机械臂先到预定观察位时，使用：

```bash
cd "$(git rev-parse --show-toplevel)/WIT_vision/yolo"
./Wit_Rebot_run.sh tools/Wit_Rebot_observe_and_detect.py --target-class banana
```

该入口只在运动学控制台人工确认后移动机械臂，到位后使用当前单帧 RGB-D 生成候选。
在实时窗口中按 `G` 生成安全候选，再按 `Q`/`Esc` 关闭窗口；程序随后会自动读取
J1--J6 的静止反馈，把安全候选转换为以下三个 TCP 位姿并打开 MeshCat：

1. 沿抓取接近轴后退 80 mm 的预抓取位姿。
2. 以两指尖中央为 TCP 的抓取位姿。
3. 沿支撑面法向抬升 80 mm 的位姿。

规划器会按 rank 遍历全部安全候选，并尝试夹爪绕接近轴相差 180° 的两个对称姿态。
如果所有 GraspNet 原始姿态都不可达，它会保持 TCP 抓取位置不变，在配置允许的
45° 范围内搜索附近的夹爪姿态。调整后的姿态必须重新通过支撑面角度、真实指尖 STL
间隙、目标点占用和局部环境点云碰撞检查，之后才会尝试三段完整位姿 IK。最终只保留
完整可达且关节路径代价较小的一组。规划结果保存在同名的 `.plan.json` 文件中，并明确带有
`execution_permitted: false`。当前轨迹没有做机械臂全身/环境碰撞检测，也没有控制
7 号夹爪电机，因此只允许查看，不能执行。

MeshCat 模型加载完成后，需要在终端按 `Enter` 才开始播放。轨迹播放结束后输入 `R`
可以重复播放；输入 `Q` 或直接按 `Enter` 关闭本次预演。该交互只控制仿真画面，不会
向真实机械臂发送命令。

也可以对已有结果单独预演：

```bash
cd "$(git rev-parse --show-toplevel)"
miniforge3/envs/wit-rebot/bin/python \
  WIT_vision/graspnet/tools/Wit_Rebot_grasp_plan_preview.py \
  --input WIT_vision/graspnet/records/live_grasp_YYYYMMDD_HHMMSS.json
```

如果本次只需要识别、不打开轨迹预演：

```bash
cd "$(git rev-parse --show-toplevel)/WIT_vision/yolo"
./Wit_Rebot_run.sh tools/Wit_Rebot_observe_and_detect.py --target-class banana --skip-plan-preview
```

当前不是把“纯目标点云”直接重复到固定点数。流程会截取目标中心 6 cm 范围的局部
环境、剔除统计离群点，再组成 30000 点输入，其中 25% 明确采自目标点云。这样既保留
桌面和邻近障碍信息，又不会让小物体被大面积桌面淹没。碰撞检测使用局部环境与完整
目标点云的并集。

### 前景深度过滤

彩色与深度传感器存在物理间距，物体边缘可能混入被彩色相机遮挡、但深度相机
能够看到的背景。当前流程会先轻微收缩YOLOE掩膜，再检测目标点云深度直方图中的
前景—背景谷值，只把最近的连续深度层作为目标。目标附近的局部场景用于网络推理和
碰撞过滤，完整目标点云会额外并入碰撞点云。

相关参数位于：

```text
../yolo/config/yoloe.yaml                 # mask_erosion_px
config/graspnet.yaml                      # foreground_depth_filter
```

不要为某个固定物体写死深度阈值；`foreground_depth_filter` 会按每帧数据自适应选择
截止深度。若没有检测到第二个显著背景层，则保持原目标点云不变。

候选随后依次经过分数、夹爪宽度、碰撞、目标表面距离和 NMS 去重过滤。NMS 使用项目内
NumPy 实现，不依赖额外的 `grasp_nms` 编译扩展。局部半径、目标采样比例、NMS 阈值及
最多保留数量都在 `config/graspnet.yaml` 中调节。

### 通用场景策略

`support_surface.mode` 支持三种策略，不依赖具体类别名称：

- `auto`：检测到可靠支撑面时启用顶部方向、夹爪间隙约束；否则保留通用 6D 候选。
- `tabletop`：适用于桌面、盒子、托盘和料箱，找不到可靠支撑面就拒绝结果。
- `free_space`：适用于悬挂或手持目标，不强制顶部方向。

三种模式都会把目标点云和环境点云分开：两指之间必须有目标点，同时不能夹入环境点。
支撑面场景还会使用当前机械夹爪的保守尺寸检查手指最低点，避免只靠稀疏平面的体积
占用比例判断碰撞。更换夹爪或指尖后必须重新核对 `finger_*_m` 参数。

当前按 `tcp_link` 位于两指尖中央的 TCP 定义，使用真实黑色夹指 STL 的前端 20 mm
轮廓检查支撑面，并允许最多 3 mm 的名义接触，用于吸收深度噪声、平面拟合误差和
轻触；这不等于允许撞击或压入箱体。GraspNet 建议的插入深度若过大，会自动缩短。
后方滑块与基座由实测场景点云做碰撞检查，夹爪内部也不能包含环境点。支撑面法向
只是安全参考，不要求垂直向下；
普通斜向抓取会被保留，仅过滤与支撑面接近水平或反向进入的高风险姿态（当前上限
75°）。

语义环境检查会忽略拟合支撑面上方 5 mm 以内的平面带，因为轻触抓取时箱面自然可能
位于两指之间；高于该平面带的箱壁、边缘和其他物体仍作为硬障碍处理。

实时候选当前使用 `clearance_policy: strict`：夹爪真实指尖轮廓低于拟合支撑面的候选
会被删除，并允许最多 3 mm 的名义轻触余量；真实点云碰撞和环境点占用仍然是硬过滤。
拟合平面是无限平面，可能横跨箱体真实开口或凹槽，所以这层检查仍不能替代包含箱体
几何或环境点云的完整机械臂运动碰撞检查。

默认 `auto` 适合开发和可视化；后续自动执行抓取任务时，应由任务层明确选择
`tabletop` 或 `free_space`，不能把自动回退结果直接发送给机械臂。

离线 NPZ 必须包含 `depth_mm` 和 3×3 的 `intrinsic`，可选包含 4×4 的
`color_from_depth`：

```bash
./Wit_Rebot_run.sh tools/Wit_Rebot_infer.py --input records/capture.npz
```

结果同时保存 JSON 与 NPZ，并明确列出 `depth_optical_frame` 和
`color_optical_frame` 两套候选。修改工作距离、空间裁剪、最大夹爪宽度、碰撞阈值
时编辑 `config/graspnet.yaml`，无需编译 C++。

## 限制

- 官方 GraspNet Baseline 代码及预训练模型仅限非商业用途，商用前必须另行确认授权。
- 支持全场景无类别抓取，也支持由 YOLOE 开放词汇实例分割指定目标。
- Gemini Pro Plus 固件不提供硬件帧同步，运动中的物体可能产生 RGB-D 时间差；抓取前应在静止画面采集。
- 模型分数不是机械臂可达性，也不是无碰撞保证。

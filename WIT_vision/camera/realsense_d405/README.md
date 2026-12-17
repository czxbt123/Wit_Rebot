# Intel RealSense D405

本目录是 WIT reBot 的 D405 RGB-D 后端。相机使用官方 `pyrealsense2`，但复用
`WIT_vision/graspnet/env`，不再复制一套 CUDA、YOLO 和 GraspNet 环境。

## 当前实机配置

- 仓库中的序列号是示例值，请先按下方步骤导出本机内参并完成手眼标定。
- USB：3.2
- 彩色：`1280×720 @ 30 fps, BGR8`
- 深度：`1280×720 @ 30 fps, Z16`
- 深度在 SDK 中对齐到彩色光学坐标系
- 固定曝光：`20000 us`，增益 `16`，50 Hz 防频闪

## 检查与预览

```bash
# 在仓库根目录执行
WIT_vision/camera/realsense_d405/Wit_Rebot_run.sh \
  WIT_vision/camera/realsense_d405/tools/Wit_Rebot_device_info.py

WIT_vision/camera/realsense_d405/Wit_Rebot_run.sh \
  WIT_vision/camera/realsense_d405/tools/Wit_Rebot_rgbd_preview.py
```

## 标定顺序

1. 导出本机 D405 出厂 RGB-D 内参与对齐关系。
2. 使用当前实际分辨率完成彩色 ChArUco 内参标定。
3. 相机支架固定后，运行 25 姿态 Eye-in-Hand 标定。
4. 只有 `intrinsics.yaml` 与 `hand_eye.yaml` 均生成并验收后，才测试抓香蕉。

```bash
WIT_vision/camera/realsense_d405/Wit_Rebot_run.sh \
  WIT_vision/camera/realsense_d405/tools/Wit_Rebot_export_factory_calibration.py

WIT_vision/camera/realsense_d405/Wit_Rebot_run.sh \
  WIT_vision/camera/realsense_d405/tools/Wit_Rebot_intrinsics_capture.py \
  --auto --target-count 30

WIT_vision/camera/realsense_d405/Wit_Rebot_run.sh \
  WIT_vision/camera/realsense_d405/tools/Wit_Rebot_intrinsics_solve.py \
  --maximum-view-rms 0.8

python WIT_commissioning/demos/Wit_Rebot_HT/15_Wit_rebot_hand_eye_calibration.py \
  --control-mode posvel --promote
```

抓香蕉入口保持不变：

```bash
python WIT_commissioning/demos/Wit_Rebot_HT/14_Wit_rebot_pick_banana.py
```

如果更换 D405，需要先修改 `config/camera.yaml` 的序列号并重新完成全部标定。

# WIT vision

从仓库根目录运行 `./Wit_Rebot_setup.sh vision`，可加 `--check` 仅检查环境。参见[修改记录](CHANGELOG.md)。

视觉模块只输出图像、标定结果、检测/抓取候选、置信度、时间戳和坐标系，不直接发送电机命令。

## 目录边界

- `wit_vision/camera/`：相机通用接口与 RGB-D 标定数据结构。
- `wit_vision/calibration/`：ChArUco、相机内参、Eye-in-Hand 解算和机械臂位姿只读采集。
- `wit_vision/geometry/`：坐标变换、深度反投影和深度对齐到彩色图。
- `camera/<camera_name>/`：具体相机的 SDK、环境、驱动适配、配置与标定结果。
- `wit_vision/grasping/`：将安全候选转换为 TCP 预抓取、抓取和抬升位姿。
- `graspnet/tools/Wit_Rebot_grasp_plan_preview.py`：只读状态、求解 IK 并在 MeshCat 预演；
  当前不允许执行真实抓取，也不绕过 WIT 运行时安全边界。

新增相机时实现 `wit_vision.camera.CameraBackend`，不需复制标定与坐标变换算法。HT 通过 `WIT_description/urdf/Wit_Rebot_HT_accessories.yaml` 选择 D405、Gemini 305 或 Gemini Pro Plus。更换相机后重新检查 SDK、内参与手眼标定。

## 独立视觉入口

YOLO 单帧、实时预览、GraspNet、观察位程序和规划预演默认跟随 HT 配件中的 `camera.model`。
`camera.enabled: 0` 时，默认实时入口会在打开设备或启动运动控制台前退出。
修改配件后重启程序。观察位和规划使用 `wit-rebot` 环境，视觉推理由启动脚本切换到共享的 `graspnet/env`。

在仓库根目录检查观察位、相机配置路径和控制模式。以下命令不会启动相机或电机。

```bash
miniforge3/envs/wit-rebot/bin/python WIT_vision/yolo/tools/Wit_Rebot_observe_and_detect.py --target-class banana --dry-run
```

离线图片使用 YOLO 的 `--image`，深度快照使用 GraspNet 的 `--input`。
旧快照如需彩色投影，应通过 `WIT_CAMERA_ROOT` 指定采集时的相机目录，规划时可用 `--hand-eye` 指定当时的外参。
独立推理也兼容自定义 YAML 的 `camera.config`，相对路径以对应的 `yolo/` 或 `graspnet/` 为基准。
`WIT_CAMERA_ROOT` 优先于自定义 YAML，会同时指定相机配置、RGB-D 标定与彩色内参。

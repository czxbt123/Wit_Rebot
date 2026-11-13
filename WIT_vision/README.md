# WIT vision

视觉模块只输出图像、标定结果、检测/抓取候选、置信度、时间戳和坐标系，不直接发送电机命令。

## 目录边界

- `wit_vision/camera/`：相机通用接口与 RGB-D 标定数据结构。
- `wit_vision/calibration/`：ChArUco、相机内参、Eye-in-Hand 解算和机械臂位姿只读采集。
- `wit_vision/geometry/`：坐标变换、深度反投影和深度对齐到彩色图。
- `camera/<camera_name>/`：具体相机的 SDK、环境、驱动适配、配置与标定结果。
- `grasp_coordinator/`：将视觉结果转换为抓取任务；仍不绕过 WIT 运行时安全边界。

新增相机时实现 `wit_vision.camera.CameraBackend`，不需复制标定与坐标变换算法。Gemini Pro Plus 的实现位于 `camera/geminiproplus/`。

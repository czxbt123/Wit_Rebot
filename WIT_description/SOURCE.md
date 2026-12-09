# DM B601 model source

- Product: Seeed reBot Arm B601-DM
- Upstream: https://github.com/Seeed-Projects/reBotArm_control_py
- Upstream path: `urdf/DM`
- Imported commit: `6415d43130d1e143c70dc106096a857ac5556f81`
- Local URDF: `urdf/Wit_Rebot_DM.urdf`
- License: see `LICENSE-CERN-OHL-W-2.0.txt`

J1--J3 使用 J4340P，J4--J7 使用 J4310。电机 ID、反馈 ID、量程和实例标定
统一维护在根目录 `configs/`，部署与控制器必须在实机验证后才能解除保护。

# Wit_Rebot_HT 模型
本机采用 2026-12-04 SolidWorks 导出的供应商原始包 `Panthera-HT-2.zip`。其中 `base_link`（629.22454 g）和 `link3`（669.17784 g）的质量、局部质心及质心惯量取自 12 月 3 日实机测试包 `Panthera-HT_URDF_2026-12-03.zip` 内的 `Panthera_HT_kinematics.urdf`。
源包 SHA-256 为 `f642fc2774756b32d2b75bfeb5b02d8eccf3981ffe9332d13c4540c775931f09`。
运行模型在 `urdf/Wit_Rebot_HT.urdf`，同版几何分件在 `meshes/Wit_Rebot_HT/cad2/`。
六个转动关节使用 CAD 原点和轴向，软件限位沿用机器人配置。
J7 电机、滑轨和夹指的总质量已计入 link6（436.53 g）。六轴实时模型将夹指固定显示在闭合位置。
夹爪开度的零点由 CAD 两个夹指内表面确定，指尖中心距 link6 原点 172.681 mm。

相机总成固定在 `camera_link`。Gemini Pro Plus 使用实测质量 63 g，
质心和惯量沿用 CAD 在该坐标系下的估计值。实机补偿与 ROS 模型都通过
`urdf/Wit_Rebot_HT_accessories.yaml` 读取相机配置，每份动力学模型只计入一次。

D405 和支架总成来自 [HighTorque Python SDK V1.1.0 的 follower URDF](https://github.com/HighTorque-Robotics/Panthera-HT_SDK/blob/c3c2831ea7f3779d5f5d4fce562440b5731aed44/panthera_python/Panthera-HT_description_V1.1.0/urdf/Panthera-HT_description_V1.1.0_follower.urdf#L259-L283)。
沿用官方 80 g、局部质心、惯量和相对 `link6` 的安装位姿。
官方 `meshes/stl/camera_link.STL`、质心和质心惯量统一改用 WIT 的 `camera_link` 坐标表达。
转换后的网格及 MIT 许可位于 `meshes/Wit_Rebot_HT/accessories/`。
显示网格按 SDK 的 `meshes/visual/camera_link.glb` 分成银色机身和黑色前盖及支架，使用同一安装变换。
该安装位置采用官方支架与 WIT 共用腕部参考面的假设，实装相机外参以手眼标定为准。

可选装的指环和长握把来自 [HT 官方总装 STEP](https://github.com/HighTorque-Robotics/Panthera-HT_Model/blob/0d81e76ccad34c7587c810b9410076606d1ece12/2_STEP/Panthera-HT.STEP)
中的 `gripper_connect_L`、`gripper_connect_R` 和 `Gripper_Connect_F`。
指环对照 SDK V1.1.0 左右夹指的轮廓定位。长握把的总装变换通过官方 D405 支架参考面对齐到 WIT 腕部。
指环总质量为实测 25.5 g，按两侧各 12.75 g 分配。长握把采用说明中的参考值 60 g。
质心和惯量按 CAD 实体与均匀密度计算，参数位于 `urdf/Wit_Rebot_HT_accessories.yaml` 的 `parts`。
实机重力补偿用六轴模型的闭合夹指坐标合并选装负载，ROS 2 模型中的指环随相应夹指运动。

ROS/MoveIt 使用同一批网格和可动夹指。MuJoCo 的 MJCF 与 Isaac 的 USD 是同版物理仿真格式。
CAD 只提供夹爪总成的整体惯量。物理仿真按夹指几何和等效密度 1050 kg/m³ 估算每侧移动部分，
按平行轴定理从总成扣除，保证在 CAD 导出开度下还原给定的质量、质心和惯量。
Isaac 的网格和物理关节可通过 `WIT_isaac_sim/tools/convert_Wit_Rebot_HT_visuals.py` 从 MJCF 和 STL 再生成。

底座黑罩和补装螺钉的来源、安装面与朝向见[补装孔位表](Wit_Rebot_HT_FASTENER_LOCATIONS_ZH.md)。

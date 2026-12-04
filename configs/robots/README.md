# Robot profiles

`Wit_Rebot_DM_v1.yaml` 记录 DM 产品的七轴拓扑、J4340P/J4310 分配、机械限位、
线协议量程和 DM URDF 引用。

`Wit_Rebot_HT_v1.yaml` 是高擎 Panthera-HT 产品配置，型号、ID、机械限位
和串口板拓扑来自官方 SDK/Host（审查提交见文件内 `hardware_profile.source`）。
其方向、零偏、5047_36 力矩系数硬件版本和夹爪映射仍需逐台实机确认。

实例方向与零偏放在 `../calibrations/`，控制参数放在
`../controllers/`。

Python FK、IK、MeshCat 和 C++ 构建均由 `../active.yaml` 的
`robot_profile` 选择当前产品；Python 可用 `WIT_ROBOT_PROFILE` 临时覆盖。

`hardware_profile.validated: false` 表示本工程尚未完成对应产品的实机闭环
验证，禁止依据该配置自动使能。

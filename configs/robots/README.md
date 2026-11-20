# Robot profiles

`dm_rebot_v1.yaml` 是当前产品事实来源，记录七轴拓扑、J4340P/J4310 分配、
机械限位、线协议量程和 DM URDF 引用。实例方向与零偏放在
`../calibrations/dm_arm.yaml`，控制参数放在 `../controllers/`。

`hardware_profile.validated: false` 表示本工程尚未完成 DM 实机闭环验证，禁止
依据该配置自动使能。

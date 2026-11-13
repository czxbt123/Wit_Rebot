# Robot profiles

`wit_rebot_v1.yaml` 是 WIT_REBOT_V1 的唯一产品事实来源，包括七轴拓扑、
BT0511/BT0405 分配、机械与线协议限位、传动比、使能顺序和描述文件引用。

实例方向与零偏放在 `../calibrations/`；控制增益放在 `../controllers/`；设备路径
与运行频率放在 `../deployments/`。

`dm_rebot_v1.yaml` 描述 Seeed reBot Arm B601-DM，引用独立的DM URDF，并记录
J4340P/J4310分配以及CAN/Master ID。`validated=false` 表示DM backend尚未完成
WIT runtime实机闭环验证，因此不得自动使能；实例方向与零偏仍应放在
`../calibrations/`，不能写回产品模型。

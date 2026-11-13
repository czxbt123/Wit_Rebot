# grasp coordinator

预留：候选筛选与抓取任务状态机。

共享坐标变换、RGB-D 对齐与手眼标定已放在
`WIT_vision/wit_vision/`，不应在此处重复实现。该层将来只消费已标定的相机数据和
`gripper_from_camera`，并通过 WIT runtime 提交受安全约束的任务，不直接写电机。

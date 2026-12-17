# WIT LeRobot 集成

从仓库根目录运行 `./Wit_Rebot_setup.sh lerobot`，可加 `--check` 仅检查环境。参见[修改记录](CHANGELOG.md)。

`WIT_lerobot` 提供 Wit_Rebot_HT 与 LeRobot 0.7.0 的适配层。

```text
LeRobot 0.7.0
      │
wit_panthera_lerobot
      │ WIT_RPC/1
      ▼
witd（唯一硬件所有者）
      │
Panthera-HT J1～J7
```

当前支持：

- 主臂自由、阻尼或速度锁定重力补偿。
- 从臂标准 `witd` 七轴原子 MIT 跟随。
- 目标速度前馈与 WITD 内部 Pinocchio 重力前馈。
- J1～J7 观测和动作。
- LeRobot 遥操作、数据集录制和回放入口。
- OpenCV/LeRobot 相机配置。
- ACT 数据集训练脚本。

仓库只维护 WIT 适配器，不复制完整 LeRobot 上游源码。安装、双臂启动和实机
许可步骤见 [适配器说明](panthera_lerobot/README.md)。

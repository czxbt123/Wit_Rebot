# Platform profiles

每个包拥有自己的 `platform/*.yaml`，根目录的 `active.yaml` 只负责组合它们。

`platform` 保存实现语言、算法后端、通信后端、服务地址和功能开关；它不是实验
参数仓库。频率也属于具体部署，不能复制到算法包的 `platform` 文件中。以下内容
必须分别保存：

- 控制参数：`configs/controllers/`
- 实机零位、方向和已验证的电机内部参数：`configs/calibrations/`
- 设备、波特率、控制频率和日志目录：`configs/deployments/`
- 产品电机与关节事实：`configs/robots/wit_rebot_v1.yaml`
- URDF、Mesh 和惯性参数：`WIT_description/`

例如 `WIT_control/platform/control.yaml` 只声明使用 C++、Pinocchio 和 host 执行；
它不得再出现 `kp`、`kd`、`tau_scale`、`torque_limit`、串口或控制频率。

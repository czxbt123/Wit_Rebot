# Controller profiles

控制器配置是构建期 C++ profile 的唯一参数来源：

- `gravity.yaml`：重力控制增益、比例和力矩限制
- `mit.yaml`：MIT 轨迹参数
- `posvel.yaml`：POS_VEL 主机侧补偿
- `friction.yaml`：摩擦前馈
- `safety.yaml`：温度、速度和位置容差

当前 DM 产品尚未验证，厂商相关输出参数默认关闭。完成逐轴验证后才能提交新的
参数集。

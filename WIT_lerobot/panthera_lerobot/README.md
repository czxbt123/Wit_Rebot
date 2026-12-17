# WIT Panthera-HT × LeRobot

该适配器把两台 Wit_Rebot_HT 接入 LeRobot 0.7.0。主臂由标准 `witd`
运行自由重力补偿，从臂由另一标准 `witd` 使用 MIT 跟随。Python 进程只通过
本机 `WIT_RPC/1` 通信，不直接打开串口。

## 安装

在仓库根目录执行：

```bash
bash WIT_lerobot/setup_uv_env.sh
source WIT_lerobot/panthera_lerobot/build/venv-lerobot070/bin/activate
python -m pip install -e './WIT_lerobot/panthera_lerobot[test]'
python -m pytest WIT_lerobot/panthera_lerobot/tests
```

适配器从 PyPI 安装固定版本 `lerobot[core_scripts]==0.7.0`，仓库不复制上游
LeRobot 源码。

## 启动双臂 Runtime

主、从臂必须使用不同串口和 RPC 端口。下面的二进制路径按实际构建目录替换：

```bash
# 终端 1：主臂，只进入失能 ready 状态
./build/wit-rebot-ht/WIT_runtime/witd \
  --serve --instance-id panthera_leader --backend high_torque \
  --device /dev/ttyACM1 \
  --vendor-config configs/vendors/high_torque/Wit_Rebot_HT_follower_sdk.yaml \
  --rpc-host 127.0.0.1 --rpc-port 8766
```

```bash
# 终端 2：从臂，只进入失能 ready 状态
./build/wit-rebot-ht/WIT_runtime/witd \
  --serve --instance-id panthera_follower --backend high_torque \
  --device /dev/ttyACM0 \
  --vendor-config configs/vendors/high_torque/Wit_Rebot_HT_follower_sdk.yaml \
  --rpc-host 127.0.0.1 --rpc-port 8767
```

若两台机械臂的实例零位不同，应分别用各自 calibration profile 构建 `witd`，
不能共用一份零位配置。

先执行只读诊断：

```bash
python -m wit_panthera_lerobot.diagnose
```

## MIT 双臂遥操作

实机运行前托住两台机械臂，确认零位、方向、限位、急停和工作区。下面的
`control_confirmed=true` 是明确的实机控制许可：

```bash
wit-panthera-teleoperate \
  --teleop.type=wit_panthera_leader \
  --teleop.port=8766 \
  --teleop.control_confirmed=true \
  --robot.type=wit_panthera_follower \
  --robot.port=8767 \
  --robot.control_confirmed=true \
  --fps=20 \
  --display_data=false
```

从臂第一次接收动作时执行以下安全交接：

1. 读取 J1～J7 最新失能反馈。
2. 使用当前位置建立完整 MIT 保持，避免跳向缓存目标。
3. 对每帧目标执行关节限位、单步限幅和目标速度滤波。
4. 通过一条 `FOLLOW_MIT` 原子更新 J1～J7。
5. WITD 根据活动 URDF、负载和 MIT 配置计算 J1～J6 重力前馈。
6. RPC 断开、动作被拒绝或反馈异常时请求全臂失能。

第二阶段支持 60 Hz LeRobot 目标输入；WITD 在 200 Hz 控制循环中持续发送
最近一帧 MIT 目标。Python 只计算经过限幅和低通的目标速度，模型重力矩始终由
WITD 内部 Pinocchio 计算。该链路已通过模拟双臂和 Runtime 测试，正式使用前仍需
进行两台实机的低速跟随、方向映射、急停和工作区验证。

## 录制 LeRobot 数据集

复制并修改 `configs/leader_follower_record.json`，尤其是相机
`index_or_path`、数据集任务与输出路径，然后运行：

```bash
wit-lerobot-record \
  --config_path=WIT_lerobot/panthera_lerobot/configs/leader_follower_record.json \
  --robot.control_confirmed=true \
  --teleop.control_confirmed=true
```

训练脚本按需使用：

```bash
bash WIT_lerobot/panthera_lerobot/run_act_train.sh \
  local/panthera_act_demo \
  outputs/datasets/panthera_act_demo \
  20
```

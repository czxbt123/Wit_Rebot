# WTZN Motion Studio

`WIT_web` 是纯上位机客户端，不直接打开 CAN、串口或加载 DM/高擎
电机 SDK。它只连接本机 `witd`：

```text
WIT_web
   │ WIT_RPC/1
   ▼
witd (DM / HighTorque / 其他后端)
   │ 由后端选择硬件传输
   ▼
J1 ... J7
```

## 单机械臂

先启动唯一硬件所有者。DM 例子：

```bash
./build/cpp-pinocchio-fresh/WIT_runtime/witd \
  --serve --instance-id dm_arm --backend dm \
  --device /dev/ttyACM0 --rpc-host 127.0.0.1 --rpc-port 8765
```

再启动 Web：

```bash
cd WIT_web
./Wit_Rebot_start_ubuntu.sh
```

浏览器打开 <http://127.0.0.1:8088>。服务启动只进入 `ready`，不会自动使能。

## 多机械臂 / 多厂家后端

每台机械臂启动独立 `witd`，使用不同 RPC 端口。Web 通过环境变量发现它们：

```bash
export WITD_ENDPOINTS='dm_arm=127.0.0.1:8765,panthera_ht=127.0.0.1:8766'
cd WIT_web
./Wit_Rebot_start_ubuntu.sh
```

在“连接与诊断”页选择 runtime。界面使用 `HELLO/SNAPSHOT` 返回的
`backend`、`motion_protocol` 和 `vendor_extension` 显示真实后端，不根据串口名
猜测电机厂家。切换时 Web 会断开上一个 runtime 连接，但安全状态和硬件
所有权始终由各自 `witd` 管理。

高擎产品接入、配置来源和实机验证步骤见
[`docs/vendors/high_torque/Wit_Rebot_HT_ADAPTER_ZH.md`](../docs/vendors/high_torque/Wit_Rebot_HT_ADAPTER_ZH.md)。

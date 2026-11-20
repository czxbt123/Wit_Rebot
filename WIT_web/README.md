# WTZN Motion Studio

`WIT_web` 是纯上位机客户端，不直接打开 CAN、串口或加载电机 SDK。当前链路：

```text
WIT_web / ROS2 / Python tools
             │ WIT_RPC/1
             ▼
          witd(DM)
             │ DM compact motion protocol
             ▼
          J1 ... J7
```

先启动唯一硬件所有者：

```bash
./build/cpp-pinocchio-fresh/WIT_runtime/witd \
  --serve --instance-id dm_arm --backend dm \
  --device /dev/ttyACM0 --rpc-host 127.0.0.1 --rpc-port 8765
```

再启动 Web：

```bash
cd WIT_web
./start_ubuntu.sh
```

浏览器打开 <http://127.0.0.1:8088>。服务启动只进入 `ready`，不会自动使能。

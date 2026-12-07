# 本机配置模板

`configs/local/` 已被 Git 忽略，用于保存某一台机械臂的零位、串口、相机外参或
尚未完成验证的参数。不要把未经审核的逐机参数覆盖成产品默认值。

使用方法：

```bash
mkdir -p configs/local
cp configs/local.example/Wit_Rebot_HT_arm.yaml configs/local/Wit_Rebot_HT_arm.yaml
```

调试 Python 时可通过 `WIT_CALIBRATION_PROFILE` 指定该文件；构建 `witd` 时必须把
同一文件传给 CMake，确保 Python、FK/IK 和底层 runtime 使用同一零位：

```bash
export WIT_CALIBRATION_PROFILE="$PWD/configs/local/Wit_Rebot_HT_arm.yaml"
cmake -S . -B build/wit-rebot-ht-local \
  -DWIT_CALIBRATION_PROFILE="$WIT_CALIBRATION_PROFILE"
```

完整 HT 构建还需要产品、控制器、部署和 Pinocchio 参数，按
`docs/BUILD_CPP_ZH.md` 的 HT 命令补齐。标定确认后再决定是否把数值合入
`configs/calibrations/`。

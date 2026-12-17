# WIT_core 修改记录

## 2026-12-17

Web 查询固件和整机设零时，旧后端无法声明对应能力，仿真镜像包装也会把批量操作拆成逐轴写入。
现在 HT 驱动从已打开的 SDK 缓存读取各电机固件。构建时从 SDK 获取版本，无法确定时留空。
镜像模式让主后端处理版本查询和整机设零。DM 和纯仿真均不声明 HT 的固件、广播设零能力。
Release 构建原本会跳过测试中的 `assert`。仅对 `wit_core_test` 恢复断言，保留库的编译设置。

在仓库根运行 `python tools/build_runtime.py`，再运行
`ctest --test-dir build/wit-rebot-ht-check -R 'wit_core_test|wit_runtime_test' --output-on-failure`。
HT SDK 4.6.0 编译通过。模拟后端验证固件、整组调用、异常回读和镜像隔离，未连接实机或写入硬件。

## 2026-12-16

DM 兼容接口原本默认读取 DM 文件，切到 HT 后产品信息可能不一致。现在跟随活动配置，拒绝跨产品标定。

验证时运行 WIT_core/tests，检查 HT 默认选择、显式 DM 和交叉标定拒绝。

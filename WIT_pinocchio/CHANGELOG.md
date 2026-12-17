# WIT_pinocchio 修改记录

## 2026-12-17

Release 编译过去会略过模型测试中的 `assert`，并且只覆盖 DM 文件。
现仅在测试目标恢复断言，加入 HT 的正向 J2、J3 初始姿态，使用两款产品各自的 URDF，
在同一组测试中检查 XML 与文件输入、FK、IK、雅可比、重力及负载回归。

从仓库根运行 `cmake --build build/wit-rebot-ht-check --target wit_pinocchio_test`，
然后运行 `ctest --test-dir build/wit-rebot-ht-check -R wit_pinocchio --output-on-failure`。
两项模型测试通过，未连接硬件。

## 2026-12-16

重复解析活动 YAML 影响规划延迟。按路径和文件版本缓存，原子替换配置后失效，对外返回副本。

验证时测试同一进程内替换配置后读取新版本，确认调用方不能改坏缓存。

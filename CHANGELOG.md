# WIT reBot 修改记录

## 2026-12-18 · Miniforge 下载中断后续传

新机运行 `./Wit_Rebot_setup.sh web` 时，连接在 91% 中断并返回 curl 56。
原来 curl 默认重试未覆盖这个错误，进程退出时临时目录随即删除。现在将安装包按版本保存到
`~/.cache/wit_rebot/`，下载失败时最多自动重试 3 次，每次从当前文件长度续传。
重新执行同一命令也能续传。服务器不支持续传或拼接后校验失败时重新下载，SHA256 不匹配
绝不运行。下载与安装加锁，安装成功后移除安装包。

在仓库根目录执行 `miniforge3/envs/wit-rebot/bin/python -m pytest -q WIT_runtime/tests/python/test_active_setup.py`。
本地 HTTP 测试在 116727739 字节处模拟连接重置，curl 56 后收到 206，补齐文件并通过校验。
另测重试耗尽后启动新进程，从 GitHub 续传同一位置并安装成功，得到 Conda 26.9.4。

在 Ubuntu 22.04 的干净工作树和隔离 HOME 下从零安装 runtime 和 Web，未复用原项目环境或构建。
本机无法使用 sudo，测试时仅替换 apt 步骤，核对已有系统包并将下载的 libserialport 包解到
临时目录，使用本机已有的 Ruckig。安装、Pinocchio 和可视化共 47 项 Python 测试及 11 项
C++ 测试通过。`./Wit_Rebot_setup.sh --check web` 通过，启动后首页和 `/api/status`
均返回 HTTP 200。未验证全新系统的 apt 安装，未连接实机。

## 2026-12-18 · 新机安装 Miniforge 时校验文件返回 404

在尚无项目内 Conda 的 Ubuntu 22.04 x86_64 机器上运行 `./Wit_Rebot_setup.sh web`，
旧脚本下载完安装包后会请求不存在的 `Miniforge3-Linux-x86_64.sh.sha256`，导致 runtime 中断。
安装器现固定使用 [Miniforge 26.9.4-2](https://github.com/conda-forge/miniforge/releases/tag/26.9.4-2)
及该版本官方 SHA256，校验通过才执行，已有项目内 Conda 继续复用。

旧校验地址已复现 HTTP 404。在临时空目录实测下载、校验、安装和二次复用，得到 Conda 26.9.4。
运行 `miniforge3/envs/wit-rebot/bin/python -m pytest -q WIT_runtime/tests/python/test_active_setup.py`
通过 18 项测试，包含损坏安装包拒绝执行。已有环境 `./Wit_Rebot_setup.sh --check web` 通过。
未在全新系统完成整套 Web 安装，未连接实机。

## 2026-12-17 · HT Demo 12、13 绘图和安装依赖

绘图共用二维几何和运行端检查。新环境编译需要 Eigen、FreeType、libxml2 和 JsonCpp，
已补入 ROS 2 安装流程。用 `./Wit_Rebot_setup.sh ros2 --dry-run` 核对依赖清单。
已在现有环境构建和测试，未做全新系统安装。见[绘图说明](WIT_ros2/docs/EXAMPLES_ZH.md)
和[仿真测量记录](WIT_commissioning/CHANGELOG.md)。

## 2026-12-17 · HT 夹爪反馈容差

J7 的旧容差 0.05 rad 会拒绝越过端点约 2.86° 到 5° 的反馈。仅将 HT safety.yaml 的
joint7 反馈容差改为 5°，指令仍为 0～2 rad。运行 `cmake --build build/wit-rebot-ht-check --parallel 2`
和 `ctest --test-dir build/wit-rebot-ht-check --output-on-failure`，11 项通过。
另用离线输入验证两端越界 5° 时反馈截到端点，再多 0.000001 rad 则拒绝。未驱动实机。

## 2026-12-17 · HT J4 限位

HT 的 J4 原限位 ±1.6 rad 与指定行程不符。产品配置改为 −120°～+90°，同步模型和 LeRobot。运行 `cmake --build build/wit-rebot-ht-check --parallel 2` 和 `ctest --test-dir build/wit-rebot-ht-check --output-on-failure`，11 项通过。用 `build/wit-rebot-ht-check/WIT_runtime/witd --fk-preview --joints 0,0,0,-2.095,0,0` 复核，两个边界均通过，−2.095 和 1.571 rad 均被拒绝。未做实机验证。

## 2026-12-17 · Web 普通连接与新机安装

- 新用户只运行旧 Web 安装脚本时会缺少普通连接依赖的 `witd`。Web 和根目录入口现在
  共用 `tools/setup.py`，默认先按活动部署构建并检查 runtime。使用已有网关或只看界面
  可加 `--web-only`。Web 应用和绘图依赖保留在独立环境。
- 旧启动脚本写死了上位机版本，更新后可能复用旧服务。启动时改为从当前应用读取
  版本并核对前端构建指纹、协议和网页模式。仅网页模式不自动启动 `witd`。自检加载实际应用并检查
  首页引用的脚本和样式是否存在。
- Windows 首次下载使用[高擎 SDK 固定版本](https://github.com/HighTorque-Robotics/Panthera-HT_SDK/blob/24014d2c38b1ed7f96ae7b48da449602dd9f743a/panthera_cpp/motor_cpp/CMakeLists.txt)，
  保留已有 SDK 工作目录。产品和控制器从活动配置读取，部署采用 HT Windows 配置。
  PowerShell 启动脚本只检查可执行文件，点击普通连接时才由 Web 请求启动硬件网关。
- 快速入门区分 Web 普通连接和 ROS 2 联调，统一仓库目录大小写、安装入口和项目
  Python 路径。只适用于包含根目录安装脚本的完整源码版本。
- 在仓库根目录执行 `./Wit_Rebot_setup.sh --dry-run web` 查看计划，
  `./WIT_web/Wit_Rebot_setup_ubuntu.sh --web-only --check` 检查 Web，
  `./Wit_Rebot_setup.sh --check web` 同时检查本机 runtime。
  离线回归见 `WIT_runtime/tests/python/test_active_setup.py`，覆盖依赖选择、入口、
  构建资源缺失和旧版本拒绝。未在空白系统安装，未验证 Windows 和实机。

## 2026-12-16 · HT 教程准备

- 统一构建、安装和检查入口。新安装请从 [README](README.md) 选择应用。
- 14、16、17、18 复用 [WIT_tasks](WIT_tasks/README.md)，支持历史记录复算、MoveIt 和本机模拟器路由。
- 统一仿真附件选择，保留静态示例和上游来源。各模块的原因、改动与回归方法见各自的 CHANGELOG。
- 以同一份 D405 的 17 号记录测量无界面规划子进程。修改前单次为 9.36 秒、924280 KiB，
  修改后为 4.23 秒、510360 KiB。剔除生成时间后计划一致。未计入相机、模型推理、等待操作员与电机动作。
- 本机改动前快照为 `802d814`，本地标签为 `backup/pre-consolidation-20261216`。
  如需独立对照，可在仓库根目录执行以下命令。不会切换当前工作区。

```bash
git worktree add --detach ../WIT_rebot_before backup/pre-consolidation-20261216
```

Git 不包含各机器的虚拟环境、模型权重、现场记录或硬件零位。切回旧版后仍需按该版本的配置重新编译。

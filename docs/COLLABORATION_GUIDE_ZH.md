# WIT reBot 协作开发指南

本文档面向参与 WIT reBot 架构调整和代码开发的协作者。仓库是私有 monorepo，
所有 WIT 自研模块在同一个仓库中统一管理。

## 1. 接受仓库邀请

1. 登录被邀请的 GitHub 账号。
2. 在 GitHub 通知或邮件中打开仓库邀请。
3. 点击 `Accept invitation`。
4. 确认可以访问 <https://github.com/czxbt123/czx>。

请不要共享 GitHub 密码、两步验证码或 Personal Access Token。

## 2. 克隆完整仓库

仓库包含 Orbbec SDK submodule，必须递归克隆：

```bash
git clone --recurse-submodules https://github.com/czxbt123/czx.git
cd czx
```

如果已经用普通 `git clone` 下载，补充执行：

```bash
git submodule update --init --recursive
```

检查当前状态：

```bash
git status
git submodule status
```

## 3. 了解 monorepo 边界

```text
WIT_core/           协议、传输和基础接口
WIT_description/    URDF、Mesh 和模型事实
WIT_pinocchio/      FK、IK、动力学和重力模型
WIT_control/        控制律和轨迹算法
WIT_runtime/        实时运行时、硬件所有权和安全状态机
WIT_commissioning/  调试、标定和实验工具
WIT_web/            Web 上位机
WIT_vision/         相机、标定、检测和抓取协调
WIT_ros2/           ROS 2 集成边界
WIT_visualization/  可视化
WIT_mujoco/         MuJoCo 仿真边界
WIT_isaac_sim/      Isaac Sim 仿真边界
configs/            产品、标定、控制器和部署配置
configs/active.yaml 当前配置的组合入口
docs/               架构、构建与协作文档
```

修改架构前请先阅读：

- [`README.md`](../README.md)
- [`ARCHITECTURE_ZH.md`](ARCHITECTURE_ZH.md)
- [`BUILD_CPP_ZH.md`](BUILD_CPP_ZH.md)

基本边界：Web、ROS 2、视觉和仿真不直接拥有串口/CAN；`witd` 是实机硬件的唯一所有者。

## 4. 建立自己的工作分支

不要直接在 `main` 上开发。先同步主分支，再创建功能分支：

```bash
git switch main
git pull --ff-only origin main
git submodule update --init --recursive
git switch -c architecture/<short-name>
```

分支名建议：

```text
architecture/<name>  架构调整
feature/<name>       新功能
fix/<name>           缺陷修复
docs/<name>          文档修改
```

## 5. 修改与自检

开始修改前：

```bash
git status
```

只修改任务范围内的文件，不要覆盖其他人尚未提交的变更。修改后至少完成与变更相关的
构建或测试。C++ 通用构建方式见 `docs/BUILD_CPP_ZH.md`。

视觉通用算法测试：

```bash
PYTHONPATH=WIT_vision:WIT_pinocchio \
  WIT_vision/camera/geminiproplus/env/bin/python \
  -m unittest discover -s WIT_vision/tests -v
```

没有安装相机环境时，可以先做源码架构调整，但需在 Pull Request 中注明哪些测试未运行。

## 6. 提交代码

先检查差异：

```bash
git status
git diff
```

分批添加文件，不建议在未检查时直接使用 `git add .`：

```bash
git add <files-or-directories>
git diff --cached
git commit -m "architecture: describe the change"
git push -u origin HEAD
```

一个提交应尽量只表达一个逻辑变更。

## 7. 创建 Pull Request

1. 在 GitHub 打开已推送的分支。
2. 点击 `Compare & pull request`。
3. Base 选择 `main`，Compare 选择自己的分支。
4. 说明修改动机、模块边界变化、验证方法和已知风险。
5. 等待审查，不要自行直接合并到 `main`。

Pull Request 建议模板：

```markdown
## 修改目的

## 主要变更

## 架构边界影响

## 测试与验证

## 未完成项/风险
```

## 8. 同步主分支

开发期间如果 `main` 已经更新：

```bash
git fetch origin
git rebase origin/main
git push --force-with-lease
```

不要使用 `git push --force`；需要更新已发布的个人分支时，只使用 `--force-with-lease`。

## 9. 不得提交的内容

以下内容只属于本机或实验过程，不得上传：

- Conda/venv 环境，例如 `miniforge3/`、`env/`、`.venv/`。
- `build/`、`dist/`、`__pycache__/` 等生成产物。
- 日志、临时目录、大型采集图像和点云。
- GitHub Token、密码、私钥、`.env` 和任何设备密钥。
- 未确认来源和许可证的第三方代码。

Gemini Pro Plus 的 Orbbec SDK 是 submodule。不要直接在 SDK 目录中提交本地编译产物，
也不要随意更改 submodule commit。如确实需要升级 SDK，请单独提交并说明版本变化。

## 10. 遇到问题时提供的信息

提交 Issue 或询问时，请提供：

```bash
git status --short --branch
git log -1 --oneline
git submodule status
```

同时说明操作系统、Python/CMake 版本、执行的完整命令和错误输出。不要粘贴任何密钥或访问凭据。

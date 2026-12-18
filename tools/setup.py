"""Ubuntu setup and offline health checks. The entry point needs only Python 3.10."""
import argparse
import hashlib
import os
from pathlib import Path
import platform
import re
import shlex
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
# The unversioned installer alias has no matching .sha256 asset.
# Update these together using the versioned Linux x86_64 release checksum.
MINIFORGE_VERSION = "26.9.4-2"
MINIFORGE_BYTES = 128272241
MINIFORGE_SHA256 = "bbaf16b3897da24c4be50315934ba74848f617b4495982841d6a0a60e0edbbdf"
FORGE = ROOT / "miniforge3"
CONDA = FORGE / "bin/conda"
PY = FORGE / "envs/wit-rebot/bin/python"
ISAAC = ROOT / "WIT_isaac_sim/env/bin/python"
LEROBOT = ROOT / "WIT_lerobot/panthera_lerobot"
LEPY = LEROBOT / "build/venv-lerobot070/bin/python"
WEB = ROOT / "WIT_web"
VISION = ROOT / "WIT_vision/graspnet"
GPU = VISION / "env/bin/python"
ROS = Path("/opt/ros/humble")
CACHE = Path.home() / ".cache/wit_rebot"
DEPENDENCIES = {
    "runtime": (), "web": ("runtime",), "ros2": ("runtime",), "gazebo": ("ros2",),
    "mujoco": ("runtime",), "isaac": ("runtime",), "vision": ("runtime",),
    "lerobot": ("runtime",),
}
MODELS = {
    "graspnet/checkpoints/checkpoint-rs.tar": (
        "60680087c61cba2b6791614fef1519071e294f6dcaf99b3f581bb95f7c51a868",
        "1hd0G8LN6tRpi4742XOTEisbTXNZ-1jmk"),
    "yolo/models/yoloe-26l-seg.pt": (
        "a612d2d505f24e14d87ec82d688b823b6cb600646664f16125ce6c84ce360da9",
        "https://github.com/ultralytics/assets/releases/download/v8.4.0/yoloe-26l-seg.pt"),
    "yolo/models/mobileclip2_b.ts": (
        "35d7f213e4d75f38514e4656ad3cb91158bd33e3805d8ac349f23b186f66982f",
        "https://github.com/ultralytics/assets/releases/download/v8.4.0/mobileclip2_b.ts"),
}


def resolve(names, *, web_only=False):
    result = []
    def visit(name):
        if name not in result:
            if not (web_only and name == "web"):
                for dep in DEPENDENCIES[name]:
                    visit(dep)
            result.append(name)
    for name in names:
        visit(name)
    return result


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def check_web_python():
    if not (3, 10) <= sys.version_info[:2] < (3, 13):
        sys.exit("Web 需要 Python 3.10～3.12，已有环境请改用 WTZN_VENV 指定新目录")


def check_web_assets(static):
    html = (static / "index.html").read_text(encoding="utf-8")
    assets = re.findall(r"""(?:src|href)=["']/static/(assets/[^"']+)["']""", html)
    if not any(asset.endswith(".js") for asset in assets):
        raise ValueError("Web 首页缺少前端入口，请核对 WIT_web/static 构建产物")
    for asset in assets:
        if not (static / asset).is_file():
            raise FileNotFoundError(f"Web 首页引用了缺失的构建文件 {static / asset}")


def check_web():
    """Check the actual ASGI entry in the Web interpreter without starting it."""
    check_web_python()
    os.chdir(WEB)
    sys.path[0] = str(WEB)
    import app, matplotlib, numpy, uvicorn, xacro, yaml

    check_web_assets(app.STATIC)
    print("Motion Studio", app.APP_VERSION)


class Setup:
    def __init__(self, dry=False):
        self.dry = dry
        self.updated = False
        self.web_venv = ROOT / (os.environ.get("WTZN_VENV") or WEB / ".venv")
        self.web_python = self.web_venv / "bin/python"

    def run(self, *args, **env):
        print("+", shlex.join(map(str, args)), flush=True)
        if not self.dry:
            clean = {k: v for k, v in os.environ.items() if k not in ("PYTHONPATH", "PYTHONHOME")}
            subprocess.run(args, cwd=ROOT, env={**clean, **env}, check=True)

    def apt(self, *packages):
        if not self.updated:
            self.run("sudo", "apt-get", "update")
            self.updated = True
        self.run("sudo", "apt-get", "install", "-y", *packages)

    def checkout(self, path, repo, revision):
        if not path.exists():
            self.run("git", "clone", "--no-checkout", "https://github.com/" + repo + ".git", path)
            self.run("git", "-C", path, "checkout", "--detach", revision)
        if not self.dry:
            actual = subprocess.check_output(["git", "-C", path, "rev-parse", "HEAD"], text=True)
            if actual.strip() != revision:
                raise ValueError(f"{path} 已存在且版本不匹配，需 {revision}，保留现有目录")

    def download_miniforge(self, url, installer):
        # Start a new curl process per attempt so -C - sees the latest file length.
        for attempt in range(4):
            offset = installer.stat().st_size if not self.dry and installer.is_file() else 0
            if offset >= MINIFORGE_BYTES:
                if sha256(installer) == MINIFORGE_SHA256:
                    return
                installer.unlink()
                offset = 0
            if offset:
                print(f"续传 Miniforge，已下载 {offset / 2**20:.1f} MiB", flush=True)
            try:
                self.run("curl", "-fL", "--connect-timeout", "30", "--speed-limit", "1",
                         "--speed-time", "60", "-C", "-", url, "-o", installer)
            except subprocess.CalledProcessError as exc:
                if offset and exc.returncode == 33:  # server ignored Range
                    installer.unlink(missing_ok=True)
                elif exc.returncode not in (5, 6, 7, 16, 18, 22, 28, 35, 52, 55, 56, 92):
                    raise
                if attempt == 3:
                    raise ValueError(f"Miniforge 下载失败 (curl {exc.returncode})，"
                                     "请检查网络后重新执行原安装命令，已有下载进度可续传") from exc
                print(f"Miniforge 下载中断 (curl {exc.returncode})，将自动重试", flush=True)
            else:
                if self.dry or sha256(installer) == MINIFORGE_SHA256:
                    return
                installer.unlink()
                if not offset or attempt == 3:
                    raise ValueError(f"Miniforge {MINIFORGE_VERSION} SHA256 校验失败，未执行安装包")
                print("Miniforge 续传文件校验失败，将重新下载", flush=True)
            time.sleep(2 ** attempt)

    def bootstrap(self):
        if CONDA.is_file():
            return
        name = f"Miniforge3-{MINIFORGE_VERSION}-Linux-x86_64.sh"
        url = f"https://github.com/conda-forge/miniforge/releases/download/{MINIFORGE_VERSION}/{name}"
        # Miniforge's own entry point requires a .sh suffix.
        installer = CACHE / name
        if self.dry:
            self.download_miniforge(url, installer)
            self.run("bash", installer, "-b", "-p", FORGE)
            return
        import fcntl
        CACHE.mkdir(parents=True, exist_ok=True)
        with (CACHE / "miniforge.lock").open("a") as lock:
            fcntl.flock(lock, fcntl.LOCK_EX)
            if not CONDA.is_file():
                self.download_miniforge(url, installer)
                self.run("bash", installer, "-b", "-p", FORGE)
                installer.unlink()

    def runtime(self):
        self.apt("linux-libc-dev", "build-essential", "cmake", "git", "curl", "libyaml-cpp-dev",
                 "libserialport-dev", "libeigen3-dev", "liburdfdom-headers-dev", "libboost-dev")
        self.bootstrap()
        if not PY.exists():
            self.run(CONDA, "create", "-y", "-p", PY.parents[1], "python=3.11", "pip")
        self.run(PY, "-m", "pip", "install", "PyYAML>=6,<7", "pexpect==4.9.0", "pin==4.1.0",
                 "meshcat==0.3.2", "matplotlib>=3.8", "pytest>=8", "pyserial>=3.5", "scipy>=1.13",
                 "-e", "./WIT_pinocchio", "-e", "./WIT_core", "-e", "./WIT_visualization")
        self.run(PY, ROOT / "tools/build_runtime.py", *(["--dry-run"] if self.dry else []))

    def web(self):
        if not self.web_python.is_file():
            base = os.environ.get("WTZN_PYTHON") or "/usr/bin/python3"
            if base == "/usr/bin/python3":
                self.apt("python3-venv")
            self.run(base, "-B", "-c", "from tools.setup import check_web_python; check_web_python()")
            self.run(base, "-m", "venv", self.web_venv)
        elif not (self.web_venv / "pyvenv.cfg").is_file():
            raise ValueError(f"{self.web_venv} 并非 Web 虚拟环境，请指定独立的 WTZN_VENV")
        self.run(self.web_python, "-B", "-c", "from tools.setup import check_web_python; check_web_python()")
        self.run(self.web_python, "-m", "pip", "install", "-r", WEB / "requirements.txt")

    def ros2(self):
        if not (ROS / "setup.bash").is_file():
            self.apt("curl", "ca-certificates", "software-properties-common")
            self.run("sudo", "add-apt-repository", "-y", "universe")
            self.run("/usr/bin/python3", "tools/ros_source.py")
            self.updated = False
        self.apt("libeigen3-dev", "libfreetype6-dev", "libxml2-dev", "libjsoncpp-dev",
                 "ros-humble-desktop", "python3-colcon-common-extensions", "python3-rosdep",
                 "ros-humble-moveit", "ros-humble-moveit-kinematics", "ros-humble-ros2-control",
                 "ros-humble-ros2-controllers", "ros-humble-joint-state-publisher-gui")
        self.run(PY, "WIT_ros2/run.py", "build")

    def gazebo(self):
        self.apt("ros-humble-ros-gz-sim", "ros-humble-gz-ros2-control",
                 "ros-humble-effort-controllers", "ros-humble-position-controllers")

    def mujoco(self):
        self.apt("libgl1", "libglfw3", "libegl1")
        self.run(PY, "-m", "pip", "install", "-e", "./WIT_mujoco[test]")

    def isaac(self):
        if not ISAAC.exists():
            self.run(CONDA, "create", "-y", "-p", ISAAC.parents[1], "python=3.12", "pip")
        self.run(ISAAC, "-m", "pip", "install", "--timeout", "300", "--extra-index-url",
                 "https://pypi.nvidia.com", "isaacsim[all,extscache]==6.2.0.0", "PyYAML")

    def lerobot(self):
        self.apt("ffmpeg", "libgl1", "libglib2.0-0")
        self.run("bash", "WIT_lerobot/setup_uv_env.sh", PATH=str(FORGE / "bin") + os.pathsep + os.environ["PATH"])
        self.run(LEPY, "-m", "pip", "install", "-e", str(LEROBOT) + "[test]")

    def vision(self):
        self.apt("libgl1", "libglib2.0-0", "libusb-1.0-0-dev", "libopencv-dev")
        self.env(GPU, VISION)
        self.checkout(VISION / "vendor/graspnet-baseline", "graspnet/graspnet-baseline",
                      "280c215129f759ed8649cb4e89fc5dfee55f4f80")
        self.checkout(VISION / "vendor/graspnetAPI", "graspnet/graspnetAPI",
                      "eb57dd2092d8dbe05312a29c3d0c22f3226efbfc")
        self.run(GPU, "-c", "import torch; assert torch.cuda.is_available(), 'GraspNet 需要 CUDA'")
        self.run(GPU, "-m", "pip", "install", "--no-build-isolation", "--no-deps",
                 VISION / "vendor/graspnet-baseline/knn", VISION / "vendor/graspnet-baseline/pointnet2",
                 CUDA_HOME=str(GPU.parents[1]), MAX_JOBS="2",
                 PATH=str(GPU.parent) + os.pathsep + os.environ["PATH"])
        self.run(PY, "tools/setup_camera.py")
        self.models(download=True)

    def env(self, python, module):
        action = "update" if python.is_file() else "create"
        self.run(CONDA, "env", action, "-p", python.parents[1], "-f", module / "environment.yml",
                 CONDA_ALWAYS_YES="true")

    def models(self, download=False):
        for relative, (expected, url) in MODELS.items():
            target = VISION.parent / relative
            if not target.exists() and download:
                if not self.dry:
                    target.parent.mkdir(parents=True, exist_ok=True)
                tmp = target.with_suffix(".partial")
                if url.startswith("https://"):
                    self.run("curl", "-fL", "--retry", "3", url, "-o", tmp)
                else:
                    self.run(GPU, "-m", "gdown", url, "-O", tmp)
                if self.dry:
                    continue
                if sha256(tmp) != expected:
                    raise ValueError(f"{tmp} 文件 SHA256 不匹配，未启用")
                tmp.replace(target)
            elif not self.dry and (not target.is_file() or sha256(target) != expected):
                raise ValueError(f"缺少或版本不符，保留原文件 {target}，期望 SHA256 {expected}")

    def check(self, name):
        if name == "runtime":
            self.run(PY, "tools/build_runtime.py", "--check")
        elif name == "web":
            self.run(self.web_python, "-B", "-c", "from tools.setup import check_web; check_web()")
        elif name == "vision":
            self.models()
            self.run("bash", VISION / "Wit_Rebot_run.sh", "-c",
                     "import torch,cv2,wit_yolo,graspnetAPI,pointnet2._ext; "
                     "from knn_pytorch import knn_pytorch; from graspnet import GraspNet")
            self.run(PY, "tools/setup_camera.py", "--check")
        elif name == "mujoco":
            self.run(PY, "-m", "wit_mujoco", "validate", "--product", "wit_rebot_ht_v1",
                     PYTHONPATH=str(ROOT / "WIT_mujoco"))
        elif name == "isaac":
            self.run(ISAAC, "-c", "import yaml, importlib.metadata as m; print(m.version('isaacsim-core'))")
            self.run(ISAAC, "-m", "wit_isaac_sim", "validate",
                     PYTHONPATH=str(ROOT / "WIT_isaac_sim"))
        elif name == "lerobot":
            self.run(LEPY, "-c", "import wit_panthera_lerobot, lerobot; import importlib.metadata as m; "
                     "assert m.version('lerobot') == '0.7.0'")
        elif name in ("ros2", "gazebo"):
            self.run(PY, "WIT_ros2/run.py", "validate")
            packages = (["ros_gz_sim", "gz_ros2_control", "wit_gazebo"] if name == "gazebo" else
                        ["moveit_ros_move_group", "wit_runtime_ros2_control", "moveit_kinematics"])
            self.run(PY, "-c", "from WIT_commissioning.common.moveit_demo import active_demo_product; "
                     "from WIT_ros2.wit_ros2.cli import workspace_environment; import subprocess; "
                     "env = workspace_environment(active_demo_product()); "
                     f"[subprocess.run(['ros2','pkg','prefix',p],env=env,check=True) for p in {packages!r}]")


def main():
    parser = argparse.ArgumentParser(description="按需安装 WIT reBot 模块或离线自检")
    parser.add_argument("modules", nargs="*", metavar="模块", help=", ".join(DEPENDENCIES))
    parser.add_argument("--web-only", action="store_true", help="只装或检查 Web，跳过本机 runtime")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--dry-run", action="store_true", help="只显示计划")
    mode.add_argument("--check", action="store_true", help="只检查已安装模块")
    args = parser.parse_args()
    names = args.modules
    if not names:
        if not sys.stdin.isatty():
            parser.error("请指定模块名")
        names = input("选择模块，可用空格分隔 (" + ", ".join(DEPENDENCIES) + ") > ").split()
    if not names or set(names).difference(DEPENDENCIES):
        parser.error("可用模块 " + ", ".join(DEPENDENCIES))
    if args.web_only and set(names) != {"web"}:
        parser.error("--web-only 仅适用于单独指定 web 模块")
    if not (args.check or args.dry_run):
        osinfo = platform.freedesktop_os_release()
        if (osinfo.get("ID"), osinfo.get("VERSION_ID"), platform.machine()) != ("ubuntu", "22.04", "x86_64"):
            parser.error("当前安装脚本支持 Ubuntu 22.04 x86_64")
    setup = Setup(args.dry_run)
    failures = []
    web_only = args.web_only or os.environ.get("WTZN_SKIP_RUNTIME") == "1"
    for name in resolve(names, web_only=web_only):
        print(f"\n[{name}]", flush=True)
        try:
            if not args.check:
                getattr(setup, name)()
            setup.check(name)
            print("计划完成" if args.dry_run else "检查通过", name)
        except (ValueError, OSError, subprocess.CalledProcessError) as exc:
            print(f"{name} 失败，{exc}", file=sys.stderr)
            failures.append(name)
            if not args.check:
                break
    return int(bool(failures))


if __name__ == "__main__":
    sys.exit(main())

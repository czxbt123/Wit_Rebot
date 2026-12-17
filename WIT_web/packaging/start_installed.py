"""Bootstrap WIT_web/dist/WTZN Motion Studio.exe from its installed checkout."""

import ctypes
import os
from pathlib import Path
import subprocess
import sys


def launch(executable: Path, arguments: list[str]) -> int:
    # Never look in the working directory or the temporary PyInstaller tree.
    dist = executable.resolve().parent
    web = dist.parent
    if dist.name != "dist" or web.name != "WIT_web":
        raise RuntimeError("请将启动器保留在项目 WIT_web\\dist 目录中，可创建桌面快捷方式。")
    launcher = web / "Wit_Rebot_launcher.py"
    for path in (launcher, web / "app.py", web.parent / "configs/active.yaml"):
        if not path.is_file():
            raise FileNotFoundError(f"项目源码不完整，缺少 {path}")
    state = web / ".windows"
    marker = state / "environment.txt"
    if not marker.is_file():
        raise FileNotFoundError("请先运行 WIT_web\\Wit_Rebot_setup_windows.ps1")
    prefix = Path(marker.read_text(encoding="utf-8-sig").strip())
    python = prefix / "python.exe"
    if not prefix.is_absolute() or not python.is_file():
        raise FileNotFoundError(f"Windows 安装环境不可用，请重新运行安装脚本。缺少 {python}")

    env = os.environ.copy()
    env.pop("PYTHONHOME", None)
    env.pop("PYTHONPATH", None)
    env["PATH"] = os.pathsep.join((str(prefix / "Library/bin"), str(prefix / "Scripts"),
                                   str(prefix), env.get("PATH", "")))
    if sys.platform == "win32" and getattr(sys, "frozen", False):
        # The external interpreter must load its own Python and Conda DLLs.
        if not ctypes.windll.kernel32.SetDllDirectoryW(None):
            raise ctypes.WinError()
    log = state / "desktop.log"
    with log.open("ab") as output:
        result = subprocess.run(
            [str(python), "-E", "-s", "-X", "utf8", str(launcher), *arguments],
            cwd=web, env=env, stdin=subprocess.DEVNULL, stdout=output, stderr=subprocess.STDOUT,
            creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
        )
    if result.returncode:
        raise RuntimeError(f"桌面服务启动失败，退出码 {result.returncode}。请查看 {log}")
    return 0


if __name__ == "__main__":
    try:
        sys.exit(launch(Path(sys.executable), sys.argv[1:]))
    except Exception as error:
        ctypes.windll.user32.MessageBoxW(None, str(error), "WTZN Motion Studio", 0x10)
        sys.exit(1)

from __future__ import annotations

import asyncio
from datetime import datetime
import os
from pathlib import Path
import signal
from typing import Any


class DiagnosticRecording:
    """Own one ROS/witd CSV recorder and create offline PNG reports."""

    def __init__(self, repository: Path):
        self.repository = repository
        configured_directory = os.environ.get("WIT_WEB_RECORD_DIRECTORY", "").strip()
        self.record_directory = (
            Path(configured_directory).expanduser()
            if configured_directory
            else repository / "logs" / "WIT_web"
        )
        self.recorder = repository / "WIT_ros2/wit_ros2/Wit_Rebot_record_tracking.py"
        self.plotter = repository / "WIT_commissioning/analysis/Wit_Rebot_plot_motion_csv.py"
        self.process: asyncio.subprocess.Process | None = None
        self.current_csv: Path | None = None
        self.last_csv: Path | None = None
        self.last_png: Path | None = None
        self.last_error: str | None = None
        self._lock = asyncio.Lock()

    def status(self) -> dict[str, Any]:
        active = self.process is not None and self.process.returncode is None
        return {
            "active": active,
            "directory": str(self.record_directory),
            "current_csv": self.current_csv.name if active and self.current_csv else None,
            "last_csv": self.last_csv.name if self.last_csv else None,
            "last_png": self.last_png.name if self.last_png else None,
            "error": self.last_error,
        }

    async def start(self) -> dict[str, Any]:
        async with self._lock:
            if self.process is not None and self.process.returncode is None:
                raise RuntimeError("CSV 正在记录，请先停止并保存")
            if not self.recorder.is_file():
                raise RuntimeError("ROS CSV 记录脚本不存在")
            self.record_directory.mkdir(parents=True, exist_ok=True)
            stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
            self.current_csv = self.record_directory / f"wit_web_{stamp}.csv"
            self.last_error = None
            setups = (
                Path("/opt/ros/humble/setup.bash"),
                self.repository / "WIT_ros2/workspaces/common/install/setup.bash",
                self.repository / "WIT_ros2/workspaces/Wit_Rebot_HT/install/setup.bash",
            )
            command = (
                'source "$1" && source "$2" && source "$3" && '
                'exec /usr/bin/python3 "$4" "$5" --rate-hz 20'
            )
            self.process = await asyncio.create_subprocess_exec(
                "bash", "-c", command, "wit-web-record",
                *(str(path) for path in setups),
                str(self.recorder), str(self.current_csv),
                cwd=self.repository,
                stdout=asyncio.subprocess.PIPE,
                stderr=asyncio.subprocess.PIPE,
                start_new_session=True,
            )
            await asyncio.sleep(0.35)
            if self.process.returncode is not None:
                _, error = await self.process.communicate()
                message = error.decode("utf-8", "replace").strip() or "CSV 记录器启动失败"
                self.last_error = message
                self.process = None
                raise RuntimeError(message)
            return self.status()

    async def stop(self) -> dict[str, Any]:
        async with self._lock:
            process = self.process
            if process is None or process.returncode is not None:
                self.process = None
                return self.status()
            try:
                os.killpg(process.pid, signal.SIGINT)
                stdout, stderr = await asyncio.wait_for(process.communicate(), timeout=8.0)
            except asyncio.TimeoutError:
                process.terminate()
                stdout, stderr = await process.communicate()
            self.process = None
            if process.returncode not in (0, 130, -signal.SIGINT):
                self.last_error = (
                    stderr.decode("utf-8", "replace").strip()
                    or stdout.decode("utf-8", "replace").strip()
                    or f"CSV 记录器异常退出：{process.returncode}"
                )
                raise RuntimeError(self.last_error)
            if self.current_csv and self.current_csv.is_file():
                self.last_csv = self.current_csv
            self.current_csv = None
            self.last_error = None
            return self.status()

    def resolve(self, name: str, suffix: str | None = None) -> Path:
        if Path(name).name != name:
            raise FileNotFoundError("无效的诊断文件名")
        path = self.record_directory / name
        if suffix and path.suffix.lower() != suffix:
            raise FileNotFoundError("诊断文件类型不正确")
        if not path.is_file():
            raise FileNotFoundError("诊断文件不存在")
        return path

    async def plot(self, csv_name: str | None = None) -> dict[str, Any]:
        if self.process is not None and self.process.returncode is None:
            raise RuntimeError("请先停止记录并保存 CSV，再生成分析图")
        source = self.resolve(csv_name, ".csv") if csv_name else self.last_csv
        if source is None or not source.is_file():
            raise FileNotFoundError("还没有可分析的 CSV 记录")
        output = source.with_name(f"{source.stem}_motion.png")
        process = await asyncio.create_subprocess_exec(
            "/usr/bin/python3", str(self.plotter), str(source),
            "--output", str(output), "--joint-unit", "rad",
            stdout=asyncio.subprocess.PIPE,
            stderr=asyncio.subprocess.PIPE,
            cwd=self.repository,
        )
        try:
            stdout, stderr = await asyncio.wait_for(process.communicate(), timeout=90.0)
        except asyncio.TimeoutError as exc:
            process.kill()
            await process.wait()
            raise RuntimeError("CSV 分析图生成超时") from exc
        if process.returncode:
            message = stderr.decode("utf-8", "replace").strip() or "CSV 分析图生成失败"
            self.last_error = message
            raise RuntimeError(message)
        self.last_png = output
        self.last_error = None
        return {
            **self.status(),
            "summary": stdout.decode("utf-8", "replace").strip(),
        }

    async def shutdown(self) -> None:
        if self.process is not None and self.process.returncode is None:
            try:
                await self.stop()
            except RuntimeError:
                pass

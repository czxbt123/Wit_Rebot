from __future__ import annotations

import asyncio
import csv
from datetime import datetime
import math
import os
from pathlib import Path
import sys
import time
from typing import Any
from collections.abc import Callable


class DiagnosticRecording:
    """Own one ROS/witd CSV recorder and create offline PNG reports."""

    def __init__(
        self,
        repository: Path,
        snapshot_provider: Callable[[], dict[str, Any]] | None = None,
    ):
        self.repository = repository
        configured_directory = os.environ.get("WIT_WEB_RECORD_DIRECTORY", "").strip()
        self.record_directory = (
            Path(configured_directory).expanduser()
            if configured_directory
            else repository / "logs" / "WIT_web"
        )
        self.plotter = repository / "WIT_commissioning/analysis/Wit_Rebot_plot_motion_csv.py"
        self.snapshot_provider = snapshot_provider
        self.task: asyncio.Task[None] | None = None
        self.stop_event: asyncio.Event | None = None
        self.current_csv: Path | None = None
        self.last_csv: Path | None = None
        self.last_png: Path | None = None
        self.last_error: str | None = None
        self._lock = asyncio.Lock()

    def status(self) -> dict[str, Any]:
        active = self.task is not None and not self.task.done()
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
            if self.task is not None and not self.task.done():
                raise RuntimeError("CSV 正在记录，请先停止并保存")
            if self.snapshot_provider is None:
                raise RuntimeError("当前 Web 没有可用的实机反馈记录源")
            snapshot = self.snapshot_provider()
            if not snapshot.get("motors"):
                raise RuntimeError("请先连接机械臂并确认已有实时反馈，再开始 CSV 记录")
            self.record_directory.mkdir(parents=True, exist_ok=True)
            stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
            self.current_csv = self.record_directory / f"wit_web_{stamp}.csv"
            self.last_error = None
            self.stop_event = asyncio.Event()
            self.task = asyncio.create_task(
                self._record_direct(self.current_csv, self.stop_event),
                name="wit-web-csv-recorder",
            )
            await asyncio.sleep(0)
            return self.status()

    @staticmethod
    def _number(value: Any) -> float:
        try:
            number = float(value)
        except (TypeError, ValueError):
            return math.nan
        return number if math.isfinite(number) else math.nan

    async def _record_direct(self, output: Path, stop_event: asyncio.Event) -> None:
        signals = (
            "target_rad", "command_rad", "actual_rad",
            "target_velocity_rad_s", "actual_velocity_rad_s",
            "feedback_age_ms", "torque_nm",
        )
        header = ["elapsed_s", "stamp_s", "state", "rpc_ms", *(
            f"j{axis}_{signal}" for axis in range(1, 8) for signal in signals
        )]
        started = time.monotonic()
        rows = 0
        try:
            with output.open("x", newline="", encoding="utf-8") as stream:
                writer = csv.writer(stream)
                writer.writerow(header)
                while not stop_event.is_set():
                    sample_started = time.monotonic()
                    snapshot = self.snapshot_provider() if self.snapshot_provider else {}
                    motors = {
                        int(item.get("motor_id", 0)): item
                        for item in snapshot.get("motors", [])
                    }
                    if motors:
                        now = time.time()
                        row: list[Any] = [
                            time.monotonic() - started,
                            now,
                            snapshot.get("state", "witd"),
                            (time.monotonic() - sample_started) * 1000.0,
                        ]
                        for axis in range(1, 8):
                            motor = motors.get(axis, {})
                            target = self._number(motor.get("target_position"))
                            actual = self._number(motor.get("position"))
                            row.extend((
                                target,
                                target,
                                actual,
                                self._number(motor.get("target_velocity")),
                                self._number(motor.get("velocity")),
                                self._number(motor.get("feedback_age_ms")),
                                self._number(motor.get("torque")),
                            ))
                        writer.writerow(row)
                        rows += 1
                        if rows == 1 or rows % 20 == 0:
                            stream.flush()
                    try:
                        await asyncio.wait_for(stop_event.wait(), timeout=0.05)
                    except asyncio.TimeoutError:
                        pass
                stream.flush()
        except Exception as exc:
            self.last_error = str(exc)
            raise

    async def stop(self) -> dict[str, Any]:
        async with self._lock:
            task = self.task
            if task is None:
                return self.status()
            if self.stop_event is not None:
                self.stop_event.set()
            try:
                await asyncio.wait_for(task, timeout=2.0)
            except asyncio.TimeoutError:
                task.cancel()
                await asyncio.gather(task, return_exceptions=True)
            except Exception as exc:
                self.last_error = str(exc)
                raise RuntimeError(self.last_error) from exc
            finally:
                self.task = None
                self.stop_event = None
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
        if self.task is not None and not self.task.done():
            raise RuntimeError("请先停止记录并保存 CSV，再生成分析图")
        source = self.resolve(csv_name, ".csv") if csv_name else self.last_csv
        if source is None or not source.is_file():
            raise FileNotFoundError("还没有可分析的 CSV 记录")
        output = source.with_name(f"{source.stem}_motion.png")
        process = await asyncio.create_subprocess_exec(
            sys.executable, str(self.plotter), str(source),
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
        if self.task is not None and not self.task.done():
            try:
                await self.stop()
            except RuntimeError:
                pass

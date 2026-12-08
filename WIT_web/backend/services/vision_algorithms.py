from __future__ import annotations

import asyncio
from collections import deque
from datetime import datetime
import os
from pathlib import Path
import signal
import subprocess
import threading
import time
import uuid


class VisionAlgorithmControl:
    """Run the repository's read-only YOLOE and GraspNet entry points.

    This service deliberately exposes only perception/candidate generation.  It
    never invokes the observe-and-detect helper because that helper can move the
    real robot to an observation pose.
    """

    MODES = {
        "detect": {
            "label": "YOLOE 检测与分割",
            "runner": "WIT_vision/yolo/Wit_Rebot_run.sh",
            "tool": "tools/Wit_Rebot_detect.py",
            "records": "WIT_vision/yolo/records",
            "suffix": ".png",
            "requires": (
                "WIT_vision/graspnet/env/bin/python",
                "WIT_vision/yolo/config/yoloe.yaml",
                "WIT_vision/yolo/models/yoloe-26l-seg.pt",
                "WIT_vision/yolo/models/mobileclip2_b.ts",
                "WIT_vision/camera/geminiproplus/config/camera.yaml",
                "WIT_vision/camera/geminiproplus/vendor/OrbbecSDK/lib/linux_x64/libOrbbecSDK.so.1.10.37",
            ),
        },
        "grasp": {
            "label": "YOLOE + GraspNet 抓取候选",
            "runner": "WIT_vision/graspnet/Wit_Rebot_run.sh",
            "tool": "tools/Wit_Rebot_infer.py",
            "records": "WIT_vision/graspnet/records",
            "suffix": ".json",
            "requires": (
                "WIT_vision/graspnet/env/bin/python",
                "WIT_vision/graspnet/config/graspnet.yaml",
                "WIT_vision/yolo/models/yoloe-26l-seg.pt",
                "WIT_vision/yolo/models/mobileclip2_b.ts",
                "WIT_vision/graspnet/checkpoints/checkpoint-rs.tar",
                "WIT_vision/camera/geminiproplus/config/camera.yaml",
                "WIT_vision/camera/geminiproplus/calibration/factory_rgbd.yaml",
                "WIT_vision/camera/geminiproplus/calibration/intrinsics.yaml",
                "WIT_vision/camera/geminiproplus/vendor/OrbbecSDK/lib/linux_x64/libOrbbecSDK.so.1.10.37",
            ),
        },
    }

    def __init__(self, repository: Path) -> None:
        self.repository = repository.resolve()
        self._lock = threading.RLock()
        self._process: subprocess.Popen[str] | None = None
        self._reader: threading.Thread | None = None
        self._state = "idle"
        self._mode: str | None = None
        self._target_class: str | None = None
        self._classes: list[str] = []
        self._started_at: float | None = None
        self._finished_at: float | None = None
        self._return_code: int | None = None
        self._error: str | None = None
        self._logs: deque[str] = deque(maxlen=120)
        self._result: Path | None = None
        self._preview: Path | None = None
        self._result_token: str | None = None

    def capabilities(self) -> list[dict]:
        result = []
        camera_issues = self._camera_issues()
        for mode, spec in self.MODES.items():
            runner = self.repository / spec["runner"]
            missing = [
                str(self.repository / path)
                for path in spec["requires"]
                if not (self.repository / path).is_file()
            ]
            if not runner.is_file() or not os.access(runner, os.X_OK):
                missing.insert(0, str(runner))
            result.append({
                "mode": mode,
                "label": spec["label"],
                "available": not missing and not camera_issues,
                "missing": missing,
                "issues": list(camera_issues),
            })
        return result

    def _camera_issues(self) -> list[str]:
        """Preflight the libusb node required by live RGB-D inference."""

        sysfs = Path("/sys/bus/usb/devices")
        if not sysfs.is_dir():
            return ["系统没有 /sys/bus/usb/devices，无法枚举 RGB-D 相机"]
        nodes: list[Path] = []
        for device in sysfs.iterdir():
            try:
                vendor = (device / "idVendor").read_text().strip().lower()
                product = (device / "idProduct").read_text().strip().lower()
                if (vendor, product) != ("2bc5", "0614"):
                    continue
                bus = int((device / "busnum").read_text().strip())
                number = int((device / "devnum").read_text().strip())
                nodes.append(Path(f"/dev/bus/usb/{bus:03d}/{number:03d}"))
            except (FileNotFoundError, OSError, ValueError):
                continue
        if not nodes:
            return ["未枚举到 Orbbec RGB-D 深度设备 (USB 2bc5:0614)"]
        denied = [str(node) for node in nodes if not os.access(node, os.R_OK | os.W_OK)]
        if denied:
            installer = (
                self.repository
                / "WIT_vision/camera/geminiproplus/Wit_Rebot_install_udev.sh"
            )
            return [
                "Orbbec SDK 没有读写权限: "
                f"{', '.join(denied)}；请执行 sudo {installer} 后重新插拔相机"
            ]
        return []

    def status(self) -> dict:
        with self._lock:
            process_alive = self._process is not None and self._process.poll() is None
            elapsed = None
            if self._started_at is not None:
                end = time.monotonic() if process_alive else (self._finished_at or time.monotonic())
                elapsed = round(end - self._started_at, 1)
            result_url = None
            if self._result_token and self._preview:
                result_url = f"/api/vision/algorithm/result/{self._result_token}"
            return {
                "state": self._state,
                "running": process_alive,
                "mode": self._mode,
                "target_class": self._target_class,
                "classes": list(self._classes),
                "elapsed_seconds": elapsed,
                "return_code": self._return_code,
                "error": self._error,
                "logs": list(self._logs),
                "result_name": self._result.name if self._result else None,
                "result_url": result_url,
                "safety": "vision only; no robot command is issued",
                "capabilities": self.capabilities(),
            }

    @staticmethod
    def _clean_text(value: str, field: str) -> str:
        value = " ".join(value.split()).strip()
        if not value:
            raise ValueError(f"{field} 不能为空")
        if len(value) > 80:
            raise ValueError(f"{field} 不能超过 80 个字符")
        return value

    def _command(self, mode: str, target_class: str, classes: list[str], output: Path) -> list[str]:
        spec = self.MODES[mode]
        runner = self.repository / spec["runner"]
        if not runner.is_file():
            raise RuntimeError(f"缺少算法启动器: {runner}")
        if not os.access(runner, os.X_OK):
            raise RuntimeError(f"算法启动器不可执行: {runner}")
        missing = [
            str(self.repository / path)
            for path in spec["requires"]
            if not (self.repository / path).is_file()
        ]
        if missing:
            raise RuntimeError(f"算法运行环境不完整，缺少: {', '.join(missing)}")
        command = [str(runner), spec["tool"], "--live", "--target-class", target_class]
        flag = "--class" if mode == "detect" else "--yolo-class"
        for name in classes:
            command.extend([flag, name])
        command.extend(["--output", str(output)])
        return command

    def _read_process(self, process: subprocess.Popen[str], expected_result: Path) -> None:
        assert process.stdout is not None
        try:
            for line in process.stdout:
                line = line.rstrip()
                if line:
                    with self._lock:
                        if process is self._process:
                            self._logs.append(line)
            code = process.wait()
            with self._lock:
                if process is not self._process:
                    return
                self._return_code = code
                self._finished_at = time.monotonic()
                if code == 0 and expected_result.is_file():
                    self._state = "completed"
                    self._result = expected_result
                    preview = (
                        expected_result if expected_result.suffix.lower() in {".png", ".jpg", ".jpeg"}
                        else expected_result.with_suffix(".preview.png")
                    )
                    if not preview.is_file() and expected_result.suffix.lower() == ".json":
                        preview = expected_result.with_suffix(".target.png")
                    self._preview = preview if preview.is_file() else None
                    self._result_token = uuid.uuid4().hex
                    self._error = None
                elif code == 0:
                    self._state = "failed"
                    self._error = "算法进程结束，但没有生成预期结果文件"
                elif self._state != "stopped":
                    self._state = "failed"
                    self._error = self._logs[-1] if self._logs else f"算法进程退出码 {code}"
        except Exception as exc:  # noqa: BLE001
            with self._lock:
                if process is self._process:
                    self._state = "failed"
                    self._error = str(exc)
                    self._finished_at = time.monotonic()

    def _start_sync(self, mode: str, target_class: str, classes: list[str]) -> dict:
        if mode not in self.MODES:
            raise ValueError("不支持的视觉算法")
        target_class = self._clean_text(target_class, "目标类别")
        cleaned: list[str] = []
        for item in classes:
            name = self._clean_text(item, "检测类别")
            if name.casefold() not in {entry.casefold() for entry in cleaned}:
                cleaned.append(name)
        if target_class.casefold() not in {entry.casefold() for entry in cleaned}:
            cleaned.insert(0, target_class)
        if len(cleaned) > 12:
            raise ValueError("检测类别最多 12 个")

        with self._lock:
            if self._process is not None and self._process.poll() is None:
                raise RuntimeError("已有视觉算法正在运行")
            spec = self.MODES[mode]
            records = self.repository / spec["records"]
            records.mkdir(parents=True, exist_ok=True)
            stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
            output = records / f"web_{mode}_{stamp}{spec['suffix']}"
            command = self._command(mode, target_class, cleaned, output)
            self._state = "starting"
            self._mode = mode
            self._target_class = target_class
            self._classes = cleaned
            self._started_at = time.monotonic()
            self._finished_at = None
            self._return_code = None
            self._error = None
            self._logs.clear()
            self._result = None
            self._preview = None
            self._result_token = None
            process = subprocess.Popen(
                command,
                cwd=self.repository,
                stdin=subprocess.DEVNULL,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                bufsize=1,
                start_new_session=True,
            )
            self._process = process
            self._state = "running"
            self._reader = threading.Thread(
                target=self._read_process, args=(process, output), daemon=True
            )
            self._reader.start()
        return self.status()

    async def start(self, mode: str, target_class: str, classes: list[str]) -> dict:
        return await asyncio.to_thread(self._start_sync, mode, target_class, classes)

    def _stop_sync(self) -> dict:
        with self._lock:
            process = self._process
            if process is None or process.poll() is not None:
                return self.status()
            self._state = "stopping"
        try:
            os.killpg(process.pid, signal.SIGTERM)
            process.wait(timeout=5)
        except (ProcessLookupError, subprocess.TimeoutExpired):
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=2)
        with self._lock:
            if process is self._process:
                self._state = "stopped"
                self._finished_at = time.monotonic()
                self._return_code = process.returncode
        return self.status()

    async def stop(self) -> dict:
        return await asyncio.to_thread(self._stop_sync)

    async def shutdown(self) -> None:
        await self.stop()

    def result(self, token: str) -> Path:
        with self._lock:
            if token != self._result_token or self._preview is None or not self._preview.is_file():
                raise FileNotFoundError("算法结果不存在或已过期")
            return self._preview

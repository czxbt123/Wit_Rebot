from __future__ import annotations

import asyncio
import os
from pathlib import Path
import struct
import subprocess
import sys
import threading
import time
from typing import AsyncIterator


class CameraPreview:
    """Single-owner, read-only color preview for the installed Gemini camera."""

    # Gemini Pro Plus exposes its RGB UVC function as the generic Sonix
    # "USB 2.0 Camera" on current firmware.  Match by Orbbec's USB IDs rather
    # than by the human-readable product name, which differs across firmware.
    COLOR_VENDOR_ID = "2bc5"
    COLOR_PRODUCT_ID = "0511"
    SDK_PRODUCT_ID = "0614"
    SDK_ID_PREFIX = "orbbec-sdk://"

    def __init__(self, repository: Path) -> None:
        self.repository = repository
        self.helper = repository / (
            "WIT_vision/camera/geminiproplus/tools/Wit_Rebot_web_color_stream.py"
        )
        self.camera_runner = repository / (
            "WIT_vision/camera/geminiproplus/Wit_Rebot_run.sh"
        )
        self._lock = threading.RLock()
        self._operation_lock = asyncio.Lock()
        self._process: subprocess.Popen[bytes] | None = None
        self._reader: threading.Thread | None = None
        self._stderr_reader: threading.Thread | None = None
        self._first_frame = threading.Event()
        self._frame: bytes | None = None
        self._sequence = 0
        self._last_frame_at = 0.0
        self._state = "disconnected"
        self._error: str | None = None
        self._device: str | None = None
        self._selected_device: str | None = None

    @staticmethod
    def _read_exact(stream, size: int) -> bytes:
        chunks = bytearray()
        while len(chunks) < size:
            chunk = stream.read(size - len(chunks))
            if not chunk:
                break
            chunks.extend(chunk)
        return bytes(chunks)

    def scan(self) -> dict:
        """List supported color devices without opening them."""
        by_id = Path("/dev/v4l/by-id")
        devices = []
        ignored = []
        paths = sorted(by_id.glob("*-video-index0")) if by_id.is_dir() else []
        for path in paths:
            try:
                target = path.resolve(strict=True)
            except (FileNotFoundError, OSError):
                continue
            properties = self._udev_properties(target)
            vendor_id = properties.get("ID_VENDOR_ID", "").lower()
            product_id = properties.get("ID_MODEL_ID", "").lower()
            if (vendor_id, product_id) != (
                self.COLOR_VENDOR_ID, self.COLOR_PRODUCT_ID
            ):
                ignored.append({
                    "node": str(target),
                    "vendor_id": vendor_id or None,
                    "product_id": product_id or None,
                })
                continue
            accessible = os.access(target, os.R_OK | os.W_OK)
            holders = self._device_holders(target)
            serial = properties.get("ID_SERIAL_SHORT")
            devices.append({
                "id": str(path),
                "path": str(path),
                "node": str(target),
                "label": (
                    f"Orbbec Gemini Pro Plus ({serial})"
                    if serial else "Orbbec Gemini Pro Plus"
                ),
                "model": "Orbbec Gemini Pro Plus",
                "backend": "uvc",
                "serial": serial,
                "usb_id": f"{vendor_id}:{product_id}",
                "accessible": accessible,
                "occupied": bool(holders),
                "holders": holders,
                "error": None if accessible else f"没有访问 {target} 的权限，请检查 video 组权限",
            })
        # Some Gemini firmware exposes color through both a generic UVC
        # function (0511) and the main OpenNI/SDK device (0614).  The UVC
        # function can disappear after an SDK session even though the camera
        # and its color sensor remain healthy.  Keep UVC as the preferred
        # lightweight path, but expose the SDK device as a real connectable
        # fallback instead of retaining a stale /dev/v4l/by-id selection.
        if not devices:
            devices.extend(self._sdk_devices())
        if not devices:
            return {
                "state": "not_found", "devices": [],
                "error": (
                    "未识别到 Orbbec Gemini Pro Plus（未发现彩色 UVC "
                    f"{self.COLOR_VENDOR_ID}:{self.COLOR_PRODUCT_ID} 或 SDK主设备 "
                    f"{self.COLOR_VENDOR_ID}:{self.SDK_PRODUCT_ID}）"
                ),
                "ignored_video_nodes": ignored,
            }
        return {
            "state": "found", "devices": devices, "error": None,
            "ignored_video_nodes": ignored,
        }

    def _sdk_devices(self) -> list[dict]:
        devices = []
        for vendor_path in sorted(Path("/sys/bus/usb/devices").glob("*/idVendor")):
            try:
                device_dir = vendor_path.parent
                vendor_id = vendor_path.read_text(encoding="ascii").strip().lower()
                product_id = (device_dir / "idProduct").read_text(
                    encoding="ascii"
                ).strip().lower()
                if (vendor_id, product_id) != (
                    self.COLOR_VENDOR_ID, self.SDK_PRODUCT_ID
                ):
                    continue
                bus = int((device_dir / "busnum").read_text(encoding="ascii"))
                number = int((device_dir / "devnum").read_text(encoding="ascii"))
                node = Path(f"/dev/bus/usb/{bus:03d}/{number:03d}")
                serial_path = device_dir / "serial"
                serial = (
                    serial_path.read_text(encoding="utf-8", errors="replace").strip()
                    if serial_path.is_file() else None
                ) or None
                accessible = node.exists() and os.access(node, os.R_OK | os.W_OK)
                holders = self._device_holders(node) if node.exists() else []
                devices.append({
                    "id": f"{self.SDK_ID_PREFIX}{device_dir.name}",
                    "path": f"{self.SDK_ID_PREFIX}{device_dir.name}",
                    "node": str(node),
                    "label": (
                        f"Orbbec Gemini Pro Plus SDK ({serial})"
                        if serial else "Orbbec Gemini Pro Plus SDK"
                    ),
                    "model": "Orbbec Gemini Pro Plus",
                    "backend": "sdk",
                    "serial": serial,
                    "usb_id": f"{vendor_id}:{product_id}",
                    "accessible": accessible,
                    "occupied": bool(holders),
                    "holders": holders,
                    "error": None if accessible else (
                        f"没有访问 {node} 的权限，请重新安装 Gemini udev 规则"
                    ),
                })
            except (FileNotFoundError, OSError, ValueError):
                continue
        return devices

    @staticmethod
    def _udev_properties(node: Path) -> dict[str, str]:
        try:
            result = subprocess.run(
                ["udevadm", "info", "--query=property", f"--name={node}"],
                check=False,
                capture_output=True,
                text=True,
                timeout=2,
            )
        except (OSError, subprocess.TimeoutExpired):
            return {}
        if result.returncode != 0:
            return {}
        return {
            key: value
            for line in result.stdout.splitlines()
            if "=" in line
            for key, value in [line.split("=", 1)]
        }

    @staticmethod
    def _device_holders(node: Path) -> list[dict]:
        """Return visible processes with this video node open."""
        holders = []
        target = str(node.resolve())
        for process in Path("/proc").glob("[0-9]*"):
            try:
                pid = int(process.name)
                found = any(
                    os.path.realpath(fd) == target
                    for fd in (process / "fd").iterdir()
                )
                if not found:
                    continue
                command = (process / "comm").read_text(
                    encoding="utf-8", errors="replace"
                ).strip()
                holders.append({"pid": pid, "command": command})
            except (FileNotFoundError, PermissionError, OSError, ValueError):
                continue
        return sorted(holders, key=lambda item: item["pid"])

    def _find_device(self, requested: str | None = None) -> dict:
        scan = self.scan()
        devices = scan["devices"]
        if not devices:
            raise RuntimeError(scan["error"])
        requested = requested or self._selected_device
        if requested:
            match = next((item for item in devices if item["id"] == requested), None)
            if match is None:
                raise RuntimeError("此前选择的相机已拔出，请重新扫描或选择设备")
        elif len(devices) > 1:
            raise RuntimeError("发现多台同型号 Gemini 相机，请先选择机械臂上的设备")
        else:
            match = devices[0]
        if not match["accessible"]:
            raise PermissionError(match["error"])
        return match

    def status(self) -> dict:
        with self._lock:
            process_alive = self._process is not None and self._process.poll() is None
            age_ms = (
                round((time.monotonic() - self._last_frame_at) * 1000, 1)
                if self._last_frame_at else None
            )
            state = self._state
            if state == "previewing" and (not process_alive or (age_ms or 0) > 1500):
                state = "failed"
                self._state = state
                self._error = self._error or "彩色画面已中断，正在等待相机恢复"
            return {
                "state": state,
                "connected": process_alive,
                "previewing": state == "previewing",
                "device": self._device,
                "model": "Orbbec Gemini Pro Plus",
                "frame_sequence": self._sequence,
                "frame_age_ms": age_ms,
                "error": self._error,
                "selected_device": self._selected_device,
            }

    def _read_frames(self, process: subprocess.Popen[bytes]) -> None:
        assert process.stdout is not None
        try:
            while process.poll() is None:
                header = self._read_exact(process.stdout, 4)
                if len(header) != 4:
                    break
                size = struct.unpack("!I", header)[0]
                if not 1024 <= size <= 8 * 1024 * 1024:
                    raise RuntimeError(f"相机帧长度异常: {size}")
                frame = self._read_exact(process.stdout, size)
                if len(frame) != size:
                    break
                with self._lock:
                    if process is not self._process:
                        break
                    self._frame = frame
                    self._sequence += 1
                    self._last_frame_at = time.monotonic()
                    self._state = "previewing"
                    self._error = None
                    self._first_frame.set()
        except Exception as exc:  # noqa: BLE001
            with self._lock:
                if process is self._process:
                    self._state = "failed"
                    self._error = str(exc)
                    self._first_frame.set()
        finally:
            with self._lock:
                if process is self._process and self._state != "disconnected":
                    self._state = "failed"
                    self._error = self._error or "相机采集进程已停止"
                    self._first_frame.set()

    def _read_stderr(self, process: subprocess.Popen[bytes]) -> None:
        assert process.stderr is not None
        for line in iter(process.stderr.readline, b""):
            message = line.decode("utf-8", errors="replace").strip()
            if message:
                with self._lock:
                    if process is self._process:
                        self._error = message

    def _start_sync(self, requested_device: str | None = None) -> dict:
        with self._lock:
            process_alive = self._process is not None and self._process.poll() is None
            already_previewing = process_alive and self.status()["previewing"]
        if already_previewing:
            return self.status()
        if process_alive:
            self._stop_sync("connecting")
        with self._lock:
            device = self._find_device(requested_device)
            if not self.helper.is_file():
                raise RuntimeError(f"缺少 Gemini Web 彩色预览适配器: {self.helper}")
            if device["backend"] == "sdk" and not self.camera_runner.is_file():
                raise RuntimeError(f"缺少 Gemini SDK 环境启动器: {self.camera_runner}")
            self._state = "connecting"
            self._error = None
            self._frame = None
            self._sequence = 0
            self._last_frame_at = 0.0
            self._device = str(device["id"])
            self._selected_device = str(device["id"])
            self._first_frame.clear()
            if device["backend"] == "sdk":
                command = [
                    str(self.camera_runner), str(self.helper),
                    "--backend", "sdk",
                ]
            else:
                command = [
                    sys.executable, str(self.helper),
                    "--backend", "uvc", "--device", str(device["path"]),
                ]
            command.extend([
                "--width", "640", "--height", "480",
                "--fps", "30", "--quality", "82",
            ])
            process = subprocess.Popen(
                command,
                stdin=subprocess.DEVNULL,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                bufsize=0,
            )
            self._process = process
            self._reader = threading.Thread(target=self._read_frames, args=(process,), daemon=True)
            self._stderr_reader = threading.Thread(
                target=self._read_stderr, args=(process,), daemon=True
            )
            self._reader.start()
            self._stderr_reader.start()
        if not self._first_frame.wait(timeout=6.0):
            self._stop_sync("failed")
            raise RuntimeError("连接 Gemini 超时，未收到彩色帧")
        status = self.status()
        if not status["previewing"]:
            error = status["error"] or "Gemini 未返回彩色画面"
            self._stop_sync("failed", error)
            raise RuntimeError(error)
        return status

    async def start(self, device: str | None = None) -> dict:
        async with self._operation_lock:
            return await asyncio.to_thread(self._start_sync, device)

    def _stop_sync(self, state: str = "disconnected", error: str | None = None) -> None:
        with self._lock:
            process = self._process
            self._process = None
            self._state = state
            self._error = error
            self._frame = None
            self._last_frame_at = 0.0
            self._first_frame.set()
        if process is not None and process.poll() is None:
            process.terminate()
            try:
                process.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=1.0)

    async def stop(self) -> dict:
        async with self._operation_lock:
            await asyncio.to_thread(self._stop_sync)
            return self.status()

    async def frames(self) -> AsyncIterator[bytes]:
        sequence = -1
        while True:
            with self._lock:
                frame = self._frame
                current = self._sequence
                active = self._process is not None and self._process.poll() is None
            if frame is not None and current != sequence:
                sequence = current
                yield b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + frame + b"\r\n"
            elif not active:
                return
            await asyncio.sleep(0.01)

    async def shutdown(self) -> None:
        await self.stop()

"""Pure upper-computer client for the C++ witd hardware owner."""

from __future__ import annotations

import json
import os
import socket
import struct
import threading
import time
from typing import Callable

from _monorepo import add_shared_packages

add_shared_packages()

from wit_core.config.robot import joint_config
from backend.parameter_catalog import WIT_PARAMETERS


PROTOCOL_NAME = "WIT_RPC/1"
TRANSPORT_NAME = "witd"

_FORMATS = {
    "u8": ("<B", 0x2F), "i8": ("<b", 0x2F),
    "u16": ("<H", 0x2B), "i16": ("<h", 0x2B),
    "u32": ("<I", 0x23), "i32": ("<i", 0x23),
    "f32": ("<f", 0x23),
}


class WitdClientController:
    """Expose the legacy Web controller surface without CAN ownership."""

    def __init__(self) -> None:
        self.interface = "witd"
        self.channel = os.environ.get("WITD_ENDPOINT", "127.0.0.1:8765")
        self.bitrate = 0
        self.arm_mode = False
        self.runtime_control_hz = 200.0
        self.telemetry_hz = 20.0
        self.instance_id = ""
        self.backend = ""
        self.motion_protocol = ""
        self.vendor_extension = ""
        self.private_object_access = False
        self.vendor_parameter_access = False
        self._socket: socket.socket | None = None
        self._reader = None
        self._stream = None
        self._lock = threading.RLock()
        self._stop = threading.Event()
        self._poller: threading.Thread | None = None
        self._listeners: list[Callable[[dict], None]] = []
        self._motors: dict[int, dict] = {}

    @property
    def connected(self) -> bool:
        return self._socket is not None

    def add_listener(self, callback: Callable[[dict], None]) -> None:
        self._listeners.append(callback)

    def _notify(self, message: dict) -> None:
        for callback in tuple(self._listeners):
            try:
                callback(message)
            except Exception:
                pass

    @staticmethod
    def _endpoint(channel: str) -> tuple[str, int]:
        value = channel if ":" in channel else os.environ.get("WITD_ENDPOINT", "127.0.0.1:8765")
        host, port = value.rsplit(":", 1)
        if host not in {"127.0.0.1", "localhost"}:
            raise ValueError("witd 只允许连接本机 127.0.0.1")
        return host, int(port)

    def adapters(self) -> list[dict]:
        return [{
            "interface": "witd",
            "channel": os.environ.get("WITD_ENDPOINT", "127.0.0.1:8765"),
            "description": "本机 C++ witd（唯一硬件所有者）",
            "recommended": True,
        }]

    def connect(self, interface: str = "witd", channel: str = "127.0.0.1:8765",
                bitrate: int = 0) -> None:
        del bitrate
        if interface != "witd":
            raise ValueError("Web 已迁移为纯 witd 客户端，不再直接打开 CAN/串口")
        self.disconnect()
        host, port = self._endpoint(channel)
        sock = socket.create_connection((host, port), timeout=2.0)
        sock.settimeout(3.0)
        self._socket = sock
        self._reader = sock.makefile("r", encoding="utf-8", newline="\n")
        self._stream = sock.makefile("w", encoding="utf-8", newline="\n")
        self.interface = "witd"
        self.channel = f"{host}:{port}"
        self._apply_metadata(self._rpc("HELLO"))
        self._apply_snapshot(self._rpc("SNAPSHOT"))
        self._stop.clear()
        self._poller = threading.Thread(target=self._poll_loop, name="witd-web-poll", daemon=True)
        self._poller.start()

    def disconnect(self) -> None:
        self._stop.set()
        poller = self._poller
        self._poller = None
        sock = self._socket
        self._socket = None
        if sock:
            try:
                sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            sock.close()
        if poller and poller is not threading.current_thread():
            poller.join(timeout=0.5)
        self._reader = None
        self._stream = None
        self.arm_mode = False
        for motor in self._motors.values():
            motor["enabled_hint"] = False

    def _rpc(self, command: str) -> dict:
        with self._lock:
            if not self._socket or not self._reader or not self._stream:
                raise RuntimeError("尚未连接 witd")
            self._stream.write(command + "\n")
            self._stream.flush()
            line = self._reader.readline()
            if not line:
                raise ConnectionError("witd 已断开")
            response = json.loads(line)
            if not response.get("ok"):
                raise RuntimeError(response.get("error", "witd 请求失败"))
            return response

    def _normalise_motor(self, raw: dict) -> dict:
        motor_id = int(raw["motor_id"])
        joint = dict(joint_config(motor_id))
        joint["position_min"] = float(raw.get("position_min", joint["position_min"]))
        joint["position_max"] = float(raw.get("position_max", joint["position_max"]))
        motor = dict(raw)
        motor["joint"] = joint
        motor["limits"] = {
            "pmax": float(joint["wire_limits"]["position_abs_max"]),
            "vmax": float(joint["wire_limits"]["velocity_abs_max"]),
            "tmax": float(joint["wire_limits"]["torque_abs_max"]),
        }
        motor["last_seen"] = time.time() if motor.get("online") else 0.0
        motor["mode_verified"] = bool(motor.get("control_mode"))
        motor["mode_compatibility"] = "witd-owned"
        if "mos_temperature" in motor:
            motor["mos_temp"] = motor.pop("mos_temperature")
        if "motor_temperature" in motor:
            motor["motor_temp"] = motor.pop("motor_temperature")
        status = int(motor.get("status_code", 0))
        motor["status_name"] = {0: "DISABLED", 1: "ENABLED"}.get(status, f"STATUS_0x{status:X}")
        return motor

    def _apply_metadata(self, response: dict) -> None:
        self.instance_id = str(response.get("instance_id", self.instance_id))
        self.backend = str(response.get("backend", self.backend))
        self.motion_protocol = str(
            response.get("motion_protocol", self.motion_protocol)
        )
        self.vendor_extension = str(
            response.get("vendor_extension", self.vendor_extension)
        )
        self.private_object_access = bool(
            response.get("private_object_access", self.private_object_access)
        )
        self.vendor_parameter_access = bool(
            response.get("vendor_parameter_access", self.vendor_parameter_access)
        )

    def _apply_snapshot(self, response: dict) -> list[dict]:
        self._apply_metadata(response)
        previous = self._motors
        self._motors = {
            int(item["motor_id"]): self._normalise_motor(item)
            for item in response.get("motors", [])
        }
        self.arm_mode = bool(self._motors) and all(
            item.get("enabled_hint") for item in self._motors.values()
        )
        for motor_id, motor in self._motors.items():
            if previous.get(motor_id) != motor:
                self._notify({"type": "state", "motor": motor})
        fault = response.get("fault")
        if fault:
            self._notify({"type": "error", "message": f"witd: {fault}"})
        return self.motors()

    def _poll_loop(self) -> None:
        while not self._stop.wait(0.05):
            try:
                self._apply_snapshot(self._rpc("SNAPSHOT"))
            except Exception as exc:
                if not self._stop.is_set():
                    self._notify({"type": "error", "message": f"witd 状态同步失败: {exc}"})
                break

    def motors(self) -> list[dict]:
        return [dict(self._motors[key]) for key in sorted(self._motors)]

    def set_telemetry_focus(self, motor_id: int | None, scope: str = "joint") -> dict:
        return {"scope": scope, "motor_id": motor_id}

    def scan(self, start_id: int, end_id: int, feedback_offset: int = 0x10,
             timeout_ms: int = 300) -> list[dict]:
        del feedback_offset
        return self._apply_snapshot(self._rpc(f"SCAN {start_id} {end_id} {timeout_ms}"))

    def prepare_mode(self, motor_id: int, mode: str) -> dict:
        response = self._rpc(f"PREPARE {int(motor_id)} {mode}")
        motor = self._normalise_motor(response["motor"])
        self._motors[int(motor_id)] = motor
        return motor

    def command(self, motor_id: int, action: str, velocity_limit: float = 0.2) -> dict:
        response = self._rpc(f"COMMAND {int(motor_id)} {action} {float(velocity_limit):.12g}")
        motor = self._normalise_motor(response["motor"])
        self._motors[int(motor_id)] = motor
        return motor

    def move(self, motor_id: int, mode: str, values: dict) -> dict:
        response = self._rpc(
            "MOVE {} {} {:.12g} {:.12g} {:.12g} {:.12g} {:.12g} {:.12g}".format(
                int(motor_id), mode, float(values.get("position", 0.0)),
                float(values.get("velocity", 0.0)),
                float(values.get("velocity_limit", 0.5)),
                float(values.get("kp", 0.0)), float(values.get("kd", 0.0)),
                float(values.get("torque", 0.0)),
            )
        )
        motor = self._normalise_motor(response["motor"])
        self._motors[int(motor_id)] = motor
        return {"motor": motor, "arbitration_id": None}

    def set_software_limits(self, motor_id: int, minimum: float, maximum: float) -> dict:
        response = self._rpc(f"LIMIT {int(motor_id)} {float(minimum):.12g} {float(maximum):.12g}")
        motor = self._normalise_motor(response["motor"])
        self._motors[int(motor_id)] = motor
        return motor

    def hold_arm(self, velocity_limit: float = 0.2) -> list[dict]:
        self.arm_mode = True
        return self._apply_snapshot(self._rpc(f"HOLD {float(velocity_limit):.12g}"))

    def release_arm(self) -> list[dict]:
        self.arm_mode = False
        return self._apply_snapshot(self._rpc("RELEASE"))

    def safe_exit(self, policy: str = "home", velocity_limit: float = 0.2) -> dict:
        """Request an explicit controlled exit from the hardware-owning runtime.

        A transport disconnect is intentionally not treated as a home request:
        witd immediately disables on disconnect because communication state is
        no longer trustworthy.
        """
        if policy not in {"home", "disable"}:
            raise ValueError("退出策略必须是 home 或 disable")
        command = "EXIT disable" if policy == "disable" else (
            f"EXIT home {float(velocity_limit):.12g}"
        )
        response = self._rpc(command)
        self.arm_mode = False
        self._apply_snapshot(response)
        return response

    def read_dm_diagnostics(self, motor_id: int, timeout_ms: int = 500) -> dict:
        del timeout_ms
        motor = self._motors.get(int(motor_id))
        if not motor:
            raise ValueError("尚未扫描到该电机")
        return {"motor": motor, "diagnostics": {}, "source": "witd"}

    @staticmethod
    def _parameter(key: str) -> dict:
        try:
            return next(item for item in WIT_PARAMETERS if item["key"] == key)
        except StopIteration as exc:
            raise ValueError(f"未知对象字典项: {key}") from exc

    def read_parameters(self, motor_id: int, timeout_ms: int = 500,
                        keys: list[str] | None = None) -> dict:
        if not self.private_object_access:
            raise RuntimeError(
                f"{self.backend or '当前'} backend 不支持 WIT 私有对象字典"
            )
        del timeout_ms
        selected = WIT_PARAMETERS if keys is None else [self._parameter(key) for key in keys]
        values = []
        for item in selected:
            entry = dict(item)
            try:
                response = self._rpc(
                    f"PARAM_READ {int(motor_id)} {int(item['index'])} {int(item['subindex'])}"
                )
                raw = bytes.fromhex(response["raw"])
                fmt = _FORMATS[item["type"]][0]
                entry["value"] = struct.unpack(fmt, raw[:struct.calcsize(fmt)])[0]
            except Exception as exc:
                entry["value"] = None
                entry["read_error"] = str(exc)
            values.append(entry)
        return {"values": values, "source": "witd-private-sdo", "interface": "witd"}

    def write_parameter(self, motor_id: int, key: str, value: float) -> dict:
        if not self.private_object_access:
            raise RuntimeError(
                f"{self.backend or '当前'} backend 不支持 WIT 私有对象字典"
            )
        item = self._parameter(key)
        if not item.get("generic_write_allowed"):
            raise ValueError(f"{key} 写入策略为 {item.get('write_policy')}，不能从通用参数页写入")
        fmt, command = _FORMATS[item["type"]]
        converted = float(value) if item["type"] == "f32" else int(value)
        payload = struct.pack(fmt, converted).ljust(4, b"\0").hex()
        self._rpc(
            f"PARAM_WRITE {int(motor_id)} {int(item['index'])} {int(item['subindex'])} {command} {payload}"
        )
        readback = self.read_parameters(motor_id, keys=[key])["values"][0]
        return {"key": key, "value": readback.get("value"), "parameter": readback}

"""Pure upper-computer client for the C++ witd hardware owner."""

from __future__ import annotations

import json
import os
import socket
import threading
import time
from typing import Callable

from backend.profile import joint_config


PROTOCOL_NAME = "WIT_RPC/1"
TRANSPORT_NAME = "witd"
DEFAULT_RPC_TIMEOUT_S = 3.0
ZERO_MAINTENANCE_TIMEOUT_S = 30.0

BACKEND_LABELS = {
    "dm": "DM",
    "mujoco": "MuJoCo 仿真",
    "gazebo": "Gazebo 仿真",
    "isaac": "Isaac Sim 仿真",
    "high_torque": "高擎 Panthera-HT",
    "panthera_ht": "高擎 Panthera-HT",
}


def backend_display_name(backend: str) -> str:
    """Return a stable UI label without coupling Web to a vendor SDK."""
    key = str(backend or "").strip()
    return BACKEND_LABELS.get(key, key or "等待连接")


class WitdClientController:
    """Expose the legacy Web controller surface without CAN ownership."""

    def __init__(self) -> None:
        self.interface = "witd"
        self.channel = os.environ.get("WITD_ENDPOINT", "127.0.0.1:8765")
        self.bitrate = 0
        self.arm_mode = False
        self.runtime_control_hz = 200.0
        # The runtime command watchdog is intentionally short. Keep the
        # owning WITD RPC lease alive at 100 Hz so normal Python scheduling
        # jitter cannot turn a latched POS_VEL waypoint into protective hold.
        self.telemetry_hz = 100.0
        self.features: frozenset[str] = frozenset()
        self.instance_id = ""
        self.backend = ""
        self.motion_protocol = ""
        self.vendor_extension = ""
        self.vendor_parameter_access = False
        self.temperature_feedback = True
        self.current_task: dict = {
            "kind": "idle", "mode": "", "active": False,
            "result": "", "error": "", "motor_ids": [],
            "csv_enabled": False,
        }
        self._socket: socket.socket | None = None
        self._receive_buffer = bytearray()
        self._pending_command: str | None = None
        self._lock = threading.RLock()
        self._lifecycle = threading.RLock()
        self._stop = threading.Event()
        self._poller: threading.Thread | None = None
        self._listeners: list[Callable[[dict], None]] = []
        self._motors: dict[int, dict] = {}

    @property
    def connected(self) -> bool:
        return self._socket is not None and not self._stop.is_set()

    @property
    def backend_label(self) -> str:
        return backend_display_name(self.backend)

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
        host, _, port = channel.rpartition(":")
        if host not in {"127.0.0.1", "localhost"}:
            raise ValueError("witd 只允许连接本机 127.0.0.1")
        if not port.isdecimal() or not 1 <= int(port) <= 65535:
            raise ValueError("witd 端口无效")
        return "127.0.0.1", int(port)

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
        with self._lifecycle:
            self._connect(channel)

    def _connect(self, channel: str) -> None:
        self.disconnect()
        self._open_transport(channel)
        self._stop.clear()
        self._poller = threading.Thread(target=self._poll_loop, name="witd-web-poll", daemon=True)
        self._poller.start()

    def _open_transport(self, channel: str) -> None:
        """Create and validate a fresh RPC stream."""
        self._close_transport()
        host, port = self._endpoint(channel)
        sock = socket.create_connection((host, port), timeout=2.0)
        sock.settimeout(DEFAULT_RPC_TIMEOUT_S)
        with self._lock:
            self._socket = sock
            self._receive_buffer.clear()
            self._pending_command = None
        self.interface = "witd"
        self.channel = f"{host}:{port}"
        try:
            hello = self._rpc("HELLO")
            if hello.get("protocol") != PROTOCOL_NAME or hello.get("service") != "witd":
                raise RuntimeError("端点未提供 WIT_RPC/1 witd 服务")
            if hello.get("read_only"):
                raise RuntimeError("当前端口是只读监视服务，请选择可控的 witd 端口")
            simulated = (
                hello.get("backend") in {"mujoco", "isaac", "gazebo"}
                and hello.get("motion_protocol") == "wit_simulator_motor_bridge"
            )
            if hello.get("product") != "WIT_REBOT_HT_V1" or (
                not simulated and hello.get("backend") not in {"high_torque", "panthera_ht"}
            ):
                raise RuntimeError("当前端点未确认 HT 产品和后端，请重新构建匹配的 witd")
            self.features = frozenset(hello.get("features", []))
            self._apply_metadata(hello)
            self._apply_snapshot(self._rpc("SNAPSHOT"))
        except Exception:
            self._close_transport()
            raise

    def _close_transport(self) -> None:
        """Close RPC I/O without changing the poll-thread lifecycle."""
        with self._lock:
            sock = self._socket
            self._socket = None
            self._receive_buffer.clear()
            self._pending_command = None
        if sock:
            try:
                sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
        if sock is not None:
            try:
                sock.close()
            except OSError:
                pass

    def disconnect(self) -> None:
        with self._lifecycle:
            self._disconnect()

    def _disconnect(self) -> None:
        self._stop.set()
        poller = self._poller
        self._poller = None
        self._close_transport()
        if poller and poller is not threading.current_thread():
            poller.join(timeout=0.5)
        self.arm_mode = False
        for motor in self._motors.values():
            motor["enabled_hint"] = False

    def _rpc(self, command: str) -> dict:
        with self._lock:
            sock = self._socket
            if not sock:
                raise RuntimeError("尚未连接 witd")
            method = command.partition(" ")[0]
            if method in {"ZERO_ALL", "ARM_PATH", "HARDWARE_INFO"} and method.lower() not in self.features:
                raise RuntimeError(f"当前 witd 缺少 {method} 能力，请更新并重新构建 HT Runtime")
            # If the previous read timed out, its response is still pending on
            # this ordered RPC stream. Consume it before sending another
            # command so a late SNAPSHOT can never be mistaken for a MOVE.
            if self._pending_command is not None:
                pending_command = self._pending_command
                response = self._receive_response_locked(sock)
                if pending_command == command:
                    return self._checked_response(response)
            sock.sendall((command + "\n").encode("utf-8"))
            self._pending_command = command
            response = self._receive_response_locked(sock)
            return self._checked_response(response)

    def _receive_response_locked(self, sock: socket.socket) -> dict:
        line = self._readline_locked(sock)
        self._pending_command = None
        return json.loads(line)

    @staticmethod
    def _checked_response(response: dict) -> dict:
        if not response.get("ok"):
            message = response.get("error", "witd 请求失败")
            if "protective hold is active" in message:
                message = (
                    "机械臂已进入保护持位，本次运动未执行。"
                    "请托住机械臂，先点击“失能”，再点击“使能并保持”后重试。"
                )
            raise RuntimeError(message)
        return response

    def _readline_locked(self, sock: socket.socket) -> str:
        """Read one newline-delimited response without ``socket.makefile``.

        A buffered ``makefile`` reader becomes permanently unusable after a
        socket timeout.  Keeping our own byte buffer lets a late SNAPSHOT
        response be consumed on the next poll without dropping the control
        connection (which would safely disable the arm).
        """
        while True:
            newline = self._receive_buffer.find(b"\n")
            if newline >= 0:
                line = bytes(self._receive_buffer[:newline])
                del self._receive_buffer[:newline + 1]
                return line.decode("utf-8")
            chunk = sock.recv(65536)
            if not chunk:
                raise ConnectionError("witd 已断开")
            self._receive_buffer.extend(chunk)
            if len(self._receive_buffer) > 8 * 1024 * 1024:
                raise ConnectionError("witd 响应超过 8 MiB 协议上限")

    def _rpc_with_timeout(self, command: str, timeout_s: float) -> dict:
        """Run one serialized RPC with an operation-specific socket timeout.

        Maintenance commands receive enough time for the runtime to finish
        hardware recovery and readback instead of triggering normal polling
        timeout recovery while a long operation is still in progress.
        """
        with self._lock:
            sock = self._socket
            if sock is None:
                raise RuntimeError("尚未连接 witd")
            previous_timeout = sock.gettimeout()
            sock.settimeout(float(timeout_s))
            try:
                return self._rpc(command)
            finally:
                if self._socket is sock:
                    sock.settimeout(previous_timeout)

    def _normalise_motor(self, raw: dict) -> dict:
        motor_id = int(raw["motor_id"])
        # The Python package contains the default product profile, while the
        # connected witd may own another product (for example Panthera-HT).
        # Treat runtime metadata as authoritative so a HighTorque arm is not
        # rendered with DM model names merely because Web was installed with
        # the default profile.
        joint = dict(joint_config(motor_id))
        if raw.get("joint_name"):
            joint["joint_name"] = str(raw["joint_name"])
            joint["name"] = str(raw["joint_name"])
        if raw.get("motor_model"):
            joint["motor_model"] = str(raw["motor_model"])
            joint["model"] = str(raw["motor_model"])
        joint["position_min"] = float(raw.get("position_min", joint["position_min"]))
        joint["position_max"] = float(raw.get("position_max", joint["position_max"]))
        motor = dict(raw)
        motor["joint"] = joint
        motor["limits"] = {
            "pmax": float(raw.get(
                "wire_position_max", joint["wire_limits"]["position_abs_max"]
            )),
            "vmax": float(raw.get(
                "wire_velocity_max", joint["wire_limits"]["velocity_abs_max"]
            )),
            "tmax": float(raw.get(
                "wire_torque_max", joint["wire_limits"]["torque_abs_max"]
            )),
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
        self.vendor_parameter_access = bool(
            response.get("vendor_parameter_access", self.vendor_parameter_access)
        )
        self.temperature_feedback = bool(
            response.get("temperature_feedback", self.temperature_feedback)
        )

    def _apply_snapshot(self, response: dict) -> list[dict]:
        self._apply_metadata(response)
        task = response.get("task")
        if isinstance(task, dict):
            self.current_task = dict(task)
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

    def rpc(self, command: str) -> dict:
        """Run one guarded high-level witd RPC on the shared Web connection."""
        response = self._rpc(command)
        # HARDWARE_INFO also contains a ``motors`` list, but those entries are
        # firmware records (motor_id + version), not live motor states.  Treating
        # them as a SNAPSHOT used to erase position, velocity and enable feedback
        # immediately after the user opened the firmware Demo.
        if "motors" in response and "state" in response:
            self._apply_snapshot(response)
        elif isinstance(response.get("task"), dict):
            self.current_task = dict(response["task"])
        return response

    def _poll_loop(self) -> None:
        consecutive_failures = 0
        while not self._stop.wait(1.0 / self.telemetry_hz):
            try:
                self._apply_snapshot(self._rpc("SNAPSHOT"))
                consecutive_failures = 0
            except Exception as exc:
                # A transient timeout is retried on the same raw socket.  Do
                # not reconnect here: losing the owning RPC connection makes
                # witd safely disable all active motors.
                consecutive_failures += 1
                recovered = False
                recovery_error = exc
                transport_lost = isinstance(exc, (ConnectionError, BrokenPipeError,
                                                  ConnectionResetError)) or (
                    isinstance(exc, OSError) and not isinstance(exc, TimeoutError)
                )
                if transport_lost and self._lifecycle.acquire(blocking=False):
                    try:
                        if not self._stop.is_set():
                            try:
                                self._open_transport(self.channel)
                                recovered = True
                            except Exception as reconnect_exc:
                                recovery_error = reconnect_exc
                    finally:
                        self._lifecycle.release()
                if recovered:
                    consecutive_failures = 0
                    self._notify({"type": "connection", "connected": True})
                    continue
                if consecutive_failures < 3 and not self._stop.wait(0.10):
                    continue
                if self._lifecycle.acquire(blocking=False):
                    try:
                        if not self._stop.is_set():
                            message = f"witd 状态同步失败: {recovery_error}"
                            self._notify({"type": "error", "message": message})
                            self._disconnect()
                            self._notify({
                                "type": "connection", "connected": False,
                                "message": message,
                            })
                    finally:
                        self._lifecycle.release()
                break

    def motors(self) -> list[dict]:
        motors = self._motors
        return [dict(motors[key]) for key in sorted(motors)]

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

    def move_arm(
        self,
        positions: list[float],
        *,
        mode: str,
        velocity_limit: float,
        kp: list[float] | None = None,
        kd: list[float] | None = None,
    ) -> dict:
        """Send one validated J1..J6 target through a single witd RPC."""
        q = [float(value) for value in positions]
        if len(q) != 6:
            raise ValueError("整臂目标必须包含 J1～J6")
        if mode == "pos_vel":
            limits = [float(velocity_limit)] * 6
            values = " ".join(f"{value:.12g}" for value in (*q, *limits))
            self._rpc(f"MOVE_ARM_POSVEL {values}")
        elif mode == "mit":
            gains_kp = [float(value) for value in (kp or [])]
            gains_kd = [float(value) for value in (kd or [])]
            if len(gains_kp) != 6 or len(gains_kd) != 6:
                raise ValueError("MIT 整臂目标需要 J1～J6 的 Kp/Kd")
            values = " ".join(
                f"{value:.12g}" for value in (*q, *gains_kp, *gains_kd)
            )
            self._rpc(f"MOVE_ARM_MIT {values}")
        else:
            raise ValueError("整臂控制模式必须是 POS_VEL 或 MIT")
        return {"ok": True, "mode": mode, "positions": q}

    def move_arm_path(
        self,
        points: list[list[float]],
        *,
        mode: str,
        velocity_limit: float,
        interval_s: float = 0.05,
    ) -> dict:
        """Upload one Cartesian-derived path for native witd execution.

        Python never clocks motor waypoints.  The complete validated path is
        handed to the C++ hardware owner once; witd interpolates it at its
        real-time control rate, so host scheduling and RPC latency cannot
        restart the drive's POS_VEL planner at every browser keyframe.
        """
        path = [[float(value) for value in point] for point in points]
        if len(path) < 2 or len(path) > 800 or any(len(point) != 6 for point in path):
            raise ValueError("TCP 轨迹必须包含 2～800 个 J1～J6 点")
        if mode != "pos_vel":
            raise ValueError("Web TCP 轨迹仅支持 POS_VEL")
        period = max(0.02, min(0.2, float(interval_s)))
        duration = (len(path) - 1) * period
        if duration > 30.0:
            raise ValueError("TCP 轨迹执行时间不能超过 30 秒")
        encoded_points = [
            ",".join(f"{value:.9g}" for value in point) for point in path
        ]
        command = " ".join((
            "ARM_PATH", "START", f"{period:.9g}",
            f"{float(velocity_limit):.9g}", str(len(path)), *encoded_points,
        ))
        if len(command.encode("utf-8")) > 60_000:
            raise ValueError("TCP 轨迹数据超过 witd 本地协议上限")
        self._rpc(command)
        deadline = time.monotonic() + duration + 10.0
        status: dict = {}
        try:
            while time.monotonic() < deadline:
                response = self._rpc("ARM_PATH STATUS")
                status = response.get("path", {})
                if not status.get("active", False):
                    result = status.get("result", "")
                    if result != "done":
                        raise RuntimeError(
                            status.get("error") or f"witd 原生轨迹异常结束：{result}"
                        )
                    break
                time.sleep(0.02)
            else:
                raise TimeoutError("witd 原生 TCP 轨迹执行超时")
        except Exception:
            try:
                self._rpc("ARM_PATH STOP")
            except Exception:
                pass
            raise
        return {
            "ok": True,
            "mode": mode,
            "point_count": len(path),
            "command_count": 1,
            "interval_s": period,
            "stream_interval_s": 1.0 / self.runtime_control_hz,
            "executor": "witd_native",
            "native_result": status.get("result", "done"),
            "positions": path[-1],
        }

    def set_software_limits(self, motor_id: int, minimum: float, maximum: float) -> dict:
        response = self._rpc(f"LIMIT {int(motor_id)} {float(minimum):.12g} {float(maximum):.12g}")
        motor = self._normalise_motor(response["motor"])
        self._motors[int(motor_id)] = motor
        return motor

    def hold_arm(
        self, velocity_limit: float = 0.2, *, mode: str = "pos_vel"
    ) -> list[dict]:
        if mode not in {"pos_vel", "mit"}:
            raise ValueError("整臂保持模式必须是 POS_VEL 或 MIT")
        motors = self._apply_snapshot(
            self._rpc(f"HOLD {float(velocity_limit):.12g} {mode}")
        )
        # Do not report the arm as enabled until the atomic runtime handoff has
        # succeeded. This prevents the Web UI from sending a stale target after
        # a failed or partial startup.
        self.arm_mode = True
        return motors

    def release_arm(self) -> list[dict]:
        self.arm_mode = False
        return self._apply_snapshot(self._rpc("RELEASE"))

    def set_all_motor_zeros(self) -> list[dict]:
        """Set the current disabled J1--J7 pose after J7 is fully closed."""
        if self.arm_mode:
            raise RuntimeError("设置电机零位前必须先将全部电机失能")
        return self._apply_snapshot(
            self._rpc_with_timeout("ZERO_ALL", ZERO_MAINTENANCE_TIMEOUT_S)
        )

    def safe_exit(self, policy: str = "home", velocity_limit: float = 0.2) -> dict:
        """Request an explicit controlled exit from the hardware-owning runtime.

        Only EXIT home requests a trajectory. Losing the transport does
        not confirm completion and may leave the runtime holding position.
        """
        if policy not in {"home", "disable"}:
            raise ValueError("退出策略必须是 home 或 disable")
        command = "EXIT disable" if policy == "disable" else (
            f"EXIT home {float(velocity_limit):.12g}"
        )
        if policy == "home":
            if not 0.05 <= velocity_limit <= 1.0:
                raise ValueError("回零速度应在 0.05 到 1 rad/s 之间")
            # A minimum-jerk move needs 1.875 * distance / velocity. Allow
            # for the full joint range and settling on this blocking RPC.
            limits = [joint_config(axis) for axis in range(1, 7)]
            distance = max(max(abs(j["position_min"]), abs(j["position_max"])) for j in limits)
            response = self._rpc_with_timeout(command, 1.875 * distance / velocity_limit + 10.0)
        else:
            response = self._rpc(command)
        self._apply_snapshot(response)
        if policy == "home" and (
            response.get("completed") is not True or response.get("accepted") is not True
            or response.get("state") != "ready"
        ):
            raise RuntimeError(
                f"回零未通过到位检查，状态 {response.get('state', 'unknown')}，"
                f"最大误差 {response.get('maximum_error_rad', 'unknown')} rad"
            )
        return response

    def read_dm_diagnostics(self, motor_id: int, timeout_ms: int = 500) -> dict:
        del timeout_ms
        motor = self._motors.get(int(motor_id))
        if not motor:
            raise ValueError("尚未扫描到该电机")
        return {"motor": motor, "diagnostics": {}, "source": "witd"}

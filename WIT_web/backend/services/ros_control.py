from __future__ import annotations

import asyncio
import json
import logging
import math
import os
from pathlib import Path
import signal
import time
from typing import Any, Callable
from uuid import uuid4


ROOT = Path(__file__).resolve().parents[3]
ROS_CLIENT = Path(__file__).with_name("web_control.py")
ROS_SETUP = Path("/opt/ros/humble/setup.bash")
COMMON_SETUP = ROOT / "WIT_ros2/workspaces/common/install/setup.bash"
PRODUCT_SETUPS = (
    ROOT / "WIT_ros2/workspaces/Wit_Rebot_HT/install/setup.bash",
    # Compatibility with an existing checkout/build from the Web baseline.
    ROOT / "WIT_ros2/workspaces/panthera_ht_rebot_v1/install/setup.bash",
)
LOGGER = logging.getLogger(__name__)

FEEDBACK_TIMEOUT = 1.0
HEARTBEAT_TIMEOUT = 10.0
DEMO_SAFE_HOME_VELOCITY_SCALING = 1.0
CONNECT_TIMEOUT = 7.0
OPERATION_TIMEOUT = 45.0
SAFE_HOME_TIMEOUT = 150.0
FOLLOW_SEND_INTERVAL = 0.05


class RosControlError(RuntimeError):
    pass


class RosConflictError(RosControlError):
    pass


class RosUnavailableError(RosControlError):
    def __init__(self, message: str, *, details: dict[str, Any] | None = None):
        super().__init__(message)
        self.details = dict(details or {})


class RosControlSession:
    """Own one isolated rclpy subprocess and its browser control lease."""

    def __init__(self, broadcaster: Callable[[dict[str, Any]], None] | None = None):
        self._broadcast = broadcaster or (lambda _message: None)
        self._lock = asyncio.Lock()
        self._ready = asyncio.Event()
        self._feedback_ready = asyncio.Event()
        self._process: asyncio.subprocess.Process | None = None
        self._reader_task: asyncio.Task[None] | None = None
        self._watchdog_task: asyncio.Task[None] | None = None
        self._session_id: str | None = None
        self._last_heartbeat = 0.0
        self._last_feedback = 0.0
        self._domain_id: int | None = None
        self._disconnect_in_progress = False
        self._operations: dict[str, asyncio.Future[dict[str, Any]]] = {}
        self._follow_task: asyncio.Task[None] | None = None
        self._follow_target: tuple[list[float], float] | None = None
        self._follow_active = False
        self._follow_last_send = 0.0
        self._demo_active = False
        self._status = self._empty_status()

    @staticmethod
    def _empty_status() -> dict[str, Any]:
        return {
            "state": "disconnected",
            "connected": False,
            "ros_session": False,
            "feedback_valid": False,
            "feedback_stale": False,
            "hardware_ready": False,
            "hardware_recoverable": False,
            "motors_enabled": False,
            "control_lease_valid": False,
            "web_control_authorized": False,
            "control_ready": False,
            "control_allowed": False,
            "motion_blocked": True,
            "witd_endpoint": None,
            "executing": False,
            "follow_active": False,
            "follow_pending": False,
            "measured_positions": None,
            "target_positions": None,
            "gripper_measured": None,
            "gripper_velocity": None,
            "gripper_effort": None,
            "gripper_target": None,
            "feedback_source": "/joint_states",
            "target_source": "/arm_controller/controller_state",
            "gripper_target_source": "/gripper_controller/controller_state",
            "safe_home_configured": False,
            "safe_home_positions": None,
            "last_failure_stage": None,
            "error": None,
        }

    @property
    def reserved(self) -> bool:
        return self._process is not None and self._process.returncode is None

    @property
    def session_id(self) -> str | None:
        return self._session_id

    def owns(self, session_id: str | None) -> bool:
        return bool(session_id and session_id == self._session_id and self.reserved)

    def _require_owner(self, session_id: str) -> None:
        if not self.owns(session_id):
            raise RosConflictError("ROS 控制会话不存在或已由其他页面持有")

    def status(self, session_id: str | None = None) -> dict[str, Any]:
        # A successful authenticated status poll proves that the browser is
        # alive just as strongly as the dedicated heartbeat request.  Treat it
        # as a lease renewal so one transient heartbeat failure cannot tear
        # down an otherwise healthy real-robot session.
        if self.owns(session_id):
            self._last_heartbeat = time.monotonic()
        result = dict(self._status)
        result["session_id"] = self._session_id if self.owns(session_id) else None
        result["control_lease_valid"] = self.owns(session_id)
        result["web_control_authorized"] = bool(
            result["control_lease_valid"] and result.get("control_allowed")
        )
        result["domain_id"] = self._domain_id
        if self.reserved and self._last_feedback:
            result["feedback_age_ms"] = round((time.monotonic() - self._last_feedback) * 1000)
            if result["feedback_age_ms"] > FEEDBACK_TIMEOUT * 1000:
                self._status.update(
                    state="feedback_timeout",
                    feedback_valid=False,
                    feedback_stale=True,
                    control_allowed=False,
                    motion_blocked=True,
                    web_control_authorized=False,
                    follow_active=False,
                    follow_pending=False,
                    error="/joint_states 反馈已过期，保留最后一帧并禁止运动",
                )
                self._follow_active = False
                self._follow_target = None
                result.update(self._status)
        else:
            result["feedback_age_ms"] = None
        return result

    @staticmethod
    def _environment(domain_id: int | None) -> dict[str, str]:
        environment = {
            key: value for key, value in os.environ.items()
            if key not in ("PYTHONPATH", "PYTHONHOME")
        }
        if domain_id is not None:
            environment["ROS_DOMAIN_ID"] = str(domain_id)
        return environment

    async def connect(self, domain_id: int | None) -> dict[str, Any]:
        async with self._lock:
            if self.reserved:
                raise RosConflictError("已有 ROS 控制会话，请先断开")
            if not ROS_SETUP.is_file() or not ROS_CLIENT.is_file():
                raise RosUnavailableError("ROS 2 Humble 或 Web ROS 客户端不可用")
            setups = [ROS_SETUP]
            if COMMON_SETUP.is_file():
                setups.append(COMMON_SETUP)
            product_setup = next((path for path in PRODUCT_SETUPS if path.is_file()), None)
            if product_setup is not None:
                setups.append(product_setup)
            source = " && ".join('source "$%d"' % (index + 1) for index in range(len(setups)))
            command = f"{source} && exec /usr/bin/python3 \"${len(setups) + 1}\""
            self._ready = asyncio.Event()
            self._feedback_ready = asyncio.Event()
            self._session_id = uuid4().hex
            self._domain_id = domain_id
            self._last_heartbeat = time.monotonic()
            self._last_feedback = 0.0
            self._status = self._empty_status()
            self._status.update(state="connecting", motion_blocked=True)
            try:
                self._process = await asyncio.create_subprocess_exec(
                    "bash", "-c", command, "wit-web-ros", *map(str, setups), str(ROS_CLIENT),
                    env=self._environment(domain_id), cwd=ROOT, start_new_session=True,
                    stdin=asyncio.subprocess.PIPE, stdout=asyncio.subprocess.PIPE,
                    stderr=asyncio.subprocess.DEVNULL,
                )
                self._reader_task = asyncio.create_task(self._read_events())
                await asyncio.wait_for(self._feedback_ready.wait(), timeout=CONNECT_TIMEOUT)
                if not self._status["feedback_valid"]:
                    raise RosUnavailableError(self._status.get("error") or "未收到完整 joint1～joint6 反馈")
                self._watchdog_task = asyncio.create_task(self._watchdog())
                return {**self.status(self._session_id), "session_id": self._session_id}
            except asyncio.TimeoutError as exc:
                await self._terminate("连接 ROS 超时：未收到完整 joint1～joint6 反馈")
                raise RosUnavailableError("连接 ROS 失败：未收到完整 joint1～joint6 反馈") from exc
            except Exception:
                await self._terminate()
                raise

    async def _read_events(self) -> None:
        process = self._process
        if process is None or process.stdout is None:
            return
        try:
            async for raw in process.stdout:
                try:
                    message = json.loads(raw).get("ros")
                except (ValueError, AttributeError):
                    continue
                if not isinstance(message, dict):
                    continue
                event = message.pop("event", "status")
                if event == "feedback":
                    self._last_feedback = time.monotonic()
                    # A feedback frame queued before the move must not clear the
                    # in-flight flag. Explicit motion status/error events settle it.
                    message.pop("executing", None)
                    self._status.update(
                        message,
                        connected=True,
                        ros_session=True,
                        feedback_valid=True,
                        feedback_stale=False,
                    )
                    if message.get("state") == "error":
                        self._status["control_allowed"] = False
                    self._feedback_ready.set()
                elif event == "ready":
                    self._status.update(message, connected=True, ros_session=True)
                    self._ready.set()
                elif event == "operation":
                    operation_id = str(message.pop("operation_id", ""))
                    future = self._operations.pop(operation_id, None)
                    self._status.update(message)
                    if future is not None and not future.done():
                        if message.get("ok"):
                            future.set_result(dict(message))
                        else:
                            future.set_exception(
                                RosUnavailableError(
                                    message.get("error") or "ROS 操作失败",
                                    details=message,
                                )
                            )
                elif event == "motion_error":
                    # A trajectory may be aborted by the existing controller
                    # protections (for example PATH_TOLERANCE_VIOLATED) while
                    # the ROS session and hardware remain healthy.  Stop that
                    # one motion and surface the failure, but do not silently
                    # change the user's Web-control authorization.  A real
                    # feedback/hardware/controller fault still revokes it.
                    self._handle_motion_error(message)
                elif event == "error":
                    self._follow_active = False
                    self._follow_target = None
                    self._status.update(
                        state="error",
                        error=message.get("error") or "ROS 会话错误",
                        control_allowed=False,
                        motion_blocked=True,
                        web_control_authorized=False,
                        executing=False,
                        follow_active=False,
                        follow_pending=False,
                    )
                    self._feedback_ready.set()
                else:
                    self._status.update(message)
                self._normalise_state()
                self._broadcast({"type": "ros_status", "ros": self.status()})
        except asyncio.CancelledError:
            raise
        finally:
            if process.returncode is None:
                await process.wait()
            if self._status["state"] not in {"disconnected", "error"}:
                self._status.update(state="error", connected=False, feedback_valid=False,
                                    ros_session=False, control_ready=False,
                                    control_allowed=False, motion_blocked=True,
                                    error="ROS 控制进程已退出")

    def _normalise_state(self) -> None:
        if self._status.get("state") in {"error", "feedback_timeout"}:
            return
        if self._status.get("executing"):
            self._status["state"] = "executing"
        elif self._status.get("connected") and self._status.get("feedback_valid"):
            self._status["state"] = (
                "control_ready" if self._status.get("control_ready") else "connected"
            )

    def _handle_motion_error(self, message: dict[str, Any]) -> None:
        """Settle one failed trajectory without treating it as a lost session."""
        healthy = bool(
            self._status.get("connected")
            and self._status.get("feedback_valid")
            and message.get(
                "hardware_ready", self._status.get("hardware_ready")
            )
            and message.get(
                "motors_enabled", self._status.get("motors_enabled")
            )
            and message.get(
                "control_ready", self._status.get("control_ready")
            )
        )
        self._status.update(message, executing=False)
        if self._follow_active:
            self._follow_active = False
            self._follow_target = None
            self._status.update(follow_active=False, follow_pending=False)
        if healthy:
            self._status.update(state="control_ready", motion_blocked=False)
        else:
            self._status.update(
                control_allowed=False,
                motion_blocked=True,
                web_control_authorized=False,
            )

    async def _send(self, command: dict[str, Any]) -> None:
        if not self.reserved or self._process is None or self._process.stdin is None:
            raise RosUnavailableError("ROS 控制进程未运行")
        self._process.stdin.write((json.dumps(command, allow_nan=False) + "\n").encode())
        await self._process.stdin.drain()

    async def _run_operation(
        self, command: str, timeout: float = OPERATION_TIMEOUT, **fields: Any
    ) -> dict[str, Any]:
        operation_id = uuid4().hex
        future = asyncio.get_running_loop().create_future()
        self._operations[operation_id] = future
        try:
            await self._send({
                "command": command, "operation_id": operation_id, **fields
            })
            return await asyncio.wait_for(future, timeout=timeout)
        except asyncio.TimeoutError as exc:
            raise RosUnavailableError(f"{command} 操作等待结果超时") from exc
        finally:
            self._operations.pop(operation_id, None)

    async def heartbeat(self, session_id: str) -> dict[str, Any]:
        self._require_owner(session_id)
        self._last_heartbeat = time.monotonic()
        return self.status(session_id)

    def _require_demo(self, session_id: str) -> dict[str, Any]:
        self._require_owner(session_id)
        if not self._demo_active:
            raise RosConflictError("14 号 Demo 未持有当前 ROS 控制租约")
        status = self.status(session_id)
        if not status.get("feedback_valid") or status.get("feedback_stale"):
            raise RosConflictError("ROS /joint_states 反馈无效或已过期")
        if not status.get("hardware_ready") or not status.get("motors_enabled"):
            raise RosConflictError("真机未就绪或电机未使能")
        if not status.get("control_ready"):
            raise RosConflictError("ROS POS_VEL/轨迹控制接口未就绪")
        return status

    async def reserve_demo(self, session_id: str) -> dict[str, Any]:
        """Move browser authorization into an internal, terminal-owned lease."""
        self._require_owner(session_id)
        status = self.status(session_id)
        if self._demo_active:
            raise RosConflictError("已有终端 Demo 持有 ROS 控制租约")
        if not status.get("control_allowed") or not status.get("control_lease_valid"):
            raise RosConflictError("网页运动尚未授权或控制租约已失效")
        if not status.get("feedback_valid") or status.get("feedback_stale"):
            raise RosConflictError("ROS /joint_states 反馈无效或已过期")
        if not status.get("hardware_ready") or not status.get("motors_enabled"):
            raise RosConflictError("真机未就绪或电机未使能")
        if not status.get("control_ready"):
            raise RosConflictError("ROS POS_VEL/轨迹控制接口未就绪")
        if status.get("executing") or status.get("follow_active"):
            await self.stop(session_id, tolerate_idle=True)
        self._demo_active = True
        # The ordinary Web surfaces become read-only.  Demo-only methods below
        # keep using the same ROS process and controller lease.
        self._status.update(
            control_allowed=False,
            web_control_authorized=False,
            motion_blocked=True,
            error=None,
        )
        return self.status(session_id)

    async def _wait_demo_motion(
        self, session_id: str, timeout: float = 120.0
    ) -> dict[str, Any]:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            status = self._require_demo(session_id)
            if not status.get("executing"):
                if status.get("error"):
                    raise RosUnavailableError(str(status["error"]))
                return status
            await asyncio.sleep(0.05)
        await self._send({"command": "stop"})
        self._status["executing"] = False
        raise RosUnavailableError("14 号 Demo 等待 ROS 轨迹完成超时，已请求停止")

    async def demo_move(
        self,
        session_id: str,
        positions: list[float] | None,
        velocity_scaling: float,
        gripper_position: float | None = None,
    ) -> dict[str, Any]:
        status = self._require_demo(session_id)
        if status.get("executing"):
            raise RosConflictError("上一条 Demo 轨迹仍在执行")
        if not 0.0 < velocity_scaling <= 1.0:
            raise ValueError("速度比例必须在 (0, 1] 范围内")
        if positions is None and gripper_position is None:
            raise ValueError("Demo 轨迹缺少机械臂或夹爪目标")
        if positions is not None and (
            len(positions) != 6 or not all(math.isfinite(value) for value in positions)
        ):
            raise ValueError("Demo 必须提供 joint1～joint6 的有限目标")
        limits = status.get("joint_limits") or {}
        for index, value in enumerate(positions or (), 1):
            bounds = limits.get(f"joint{index}")
            if bounds and not float(bounds[0]) - 0.001 <= value <= float(bounds[1]) + 0.001:
                raise ValueError(f"joint{index} Demo 目标超出 URDF 限位")
        gripper_bounds = limits.get("L_finger_joint")
        if gripper_position is not None and (
            not math.isfinite(gripper_position) or
            (gripper_bounds and not float(gripper_bounds[0]) - 0.0001 <=
             gripper_position <= float(gripper_bounds[1]) + 0.0001)
        ):
            raise ValueError("Demo 夹爪目标超出 URDF 限位")
        self._status.update(executing=True, state="executing", error=None)
        await self._send({
            "command": "demo_move",
            "positions": positions,
            "velocity_scaling": velocity_scaling,
            "gripper_position": gripper_position,
        })
        return await self._wait_demo_motion(session_id)

    async def demo_gripper_grasp(
        self, session_id: str, grip: str, minimum_travel_rad: float
    ) -> dict[str, Any]:
        self._require_demo(session_id)
        if grip not in {"soft", "standard"}:
            raise ValueError("夹爪模式必须为 soft 或 standard")
        if not math.isfinite(minimum_travel_rad) or minimum_travel_rad < 0.0:
            raise ValueError("夹爪最小闭合行程无效")
        result = await self._run_operation(
            "gripper_grasp",
            timeout=30.0,
            grip=grip,
            minimum_travel_rad=minimum_travel_rad,
        )
        if result.get("grasp_result") != "HELD":
            unmet = result.get("grasp_unmet_criteria") or []
            suffix = f"；未满足: {', '.join(map(str, unmet))}" if unmet else ""
            raise RosUnavailableError(
                f"J7 未确认夹持，状态为 {result.get('grasp_result', 'UNKNOWN')}"
                f"{suffix}",
                details=result,
            )
        return {**self.status(session_id), **result}

    async def finish_demo(
        self, session_id: str, *, safe_home: bool
    ) -> dict[str, Any]:
        self._require_owner(session_id)
        if not self._demo_active:
            return self.status(session_id)
        try:
            if self._status.get("executing") or not safe_home:
                await self._send({"command": "stop"})
                self._status["executing"] = False
                await asyncio.sleep(0.2)
            if safe_home:
                home = self._status.get("safe_home_positions")
                if not isinstance(home, list) or len(home) != 6:
                    raise RosConflictError("未配置 SRDF arm/home 安全零位")
                # Keep this as one controller-owned trajectory.  The previous
                # 0.1 scaling limited the real arm to roughly 0.05 rad/s; a
                # typical observation-to-home move then took about 31 s and
                # spent most of that time in the motor's low-speed
                # friction/encoder-quantisation region, which looked like
                # repeated start/stop motion.  Scaling 1.0 is still bounded by
                # the ROS hardware limit (0.5 rad/s) and the trajectory timing
                # helper accounts for the cubic peak.  It also matches the
                # already-reviewed speed used by the Demo's normal free-space
                # segments.
                await self.demo_move(
                    session_id,
                    list(map(float, home)),
                    DEMO_SAFE_HOME_VELOCITY_SCALING,
                )
                return await self.disable(session_id)
            # Cancel/failure/session shutdown can happen with the arm above the
            # table.  Keep the active ROS controllers holding the latest
            # measured pose; only revoke every Web/Demo motion entry point.
            # Disabling here would let gravity drop the mechanism.
            self._status.update(state="control_ready", error=None)
            return self.status(session_id)
        finally:
            self._demo_active = False
            self._status.update(
                control_allowed=False,
                web_control_authorized=False,
                motion_blocked=True,
            )

    async def set_control_allowed(self, session_id: str, allowed: bool) -> dict[str, Any]:
        self._require_owner(session_id)
        if allowed and self._demo_active:
            raise RosConflictError("终端 Demo 正在运行，不能恢复网页运动权限")
        if allowed:
            status = self.status(session_id)
            if not status["feedback_valid"]:
                raise RosConflictError("ROS /joint_states 反馈无效或已过期")
            if not status["hardware_ready"] or not status["motors_enabled"]:
                raise RosConflictError("真机未就绪或电机尚未使能")
            if not status["control_ready"]:
                raise RosConflictError("MoveIt/轨迹控制接口或控制权尚未就绪")
        else:
            await self.stop(session_id, tolerate_idle=True)
        self._status["control_allowed"] = allowed
        self._status["motion_blocked"] = not allowed
        if allowed:
            await self._send({"command": "clear_error"})
            self._status.update(state="control_ready", error=None)
        return self.status(session_id)

    async def enable(self, session_id: str) -> dict[str, Any]:
        self._require_owner(session_id)
        status = self.status(session_id)
        if not status["feedback_valid"]:
            raise RosConflictError("没有有效 joint1～joint6 实测反馈，拒绝使能")
        if not (
            status["hardware_ready"] or status.get("hardware_recoverable", False)
        ):
            raise RosConflictError("ROS 真机组件不存在或无法恢复")
        self._status.update(
            control_allowed=False,
            web_control_authorized=False,
            motion_blocked=True,
            error=None,
            last_failure_stage=None,
        )
        result = await self._run_operation("enable")
        self._status.update(result)
        if not self._status.get("motors_enabled"):
            raise RosUnavailableError("ROS 报告使能完成，但真机反馈未确认电机已使能")
        return self.status(session_id)

    async def disable(self, session_id: str) -> dict[str, Any]:
        self._require_owner(session_id)
        # Revoke authorization synchronously before requesting any stop.
        self._status.update(
            control_allowed=False,
            web_control_authorized=False,
            motion_blocked=True,
            state="disabling",
        )
        if self._follow_active:
            await self.stop_follow(session_id)
        result = await self._run_operation("disable")
        self._status.update(result)
        if self._status.get("motors_enabled"):
            raise RosUnavailableError("失能请求返回后仍检测到电机使能")
        return self.status(session_id)

    async def move(
        self,
        session_id: str,
        positions: list[float] | None,
        velocity_scaling: float,
        gripper_position: float | None = None,
    ) -> dict[str, Any]:
        self._require_owner(session_id)
        status = self.status(session_id)
        if self._follow_active:
            raise RosConflictError("真机跟随拖拽仍在运行，请先结束拖拽")
        self._validate_arm_motion(status, positions)
        if positions is None and gripper_position is None:
            raise ValueError("必须提供机械臂或夹爪目标")
        gripper_bounds = (status.get("joint_limits") or {}).get("L_finger_joint")
        if (gripper_position is not None and gripper_bounds and
                not float(gripper_bounds[0]) - 0.0001 <= gripper_position <=
                float(gripper_bounds[1]) + 0.0001):
            raise ValueError(
                f"夹爪目标 {gripper_position:g} m 超出 URDF 限位 "
                f"[{float(gripper_bounds[0]):g}, {float(gripper_bounds[1]):g}]"
            )
        self._status.update(executing=True, state="executing", error=None)
        await self._send({"command": "move", "positions": positions,
                          "velocity_scaling": velocity_scaling,
                          "gripper_position": gripper_position})
        return self.status(session_id)

    def _validate_arm_motion(
        self, status: dict[str, Any], positions: list[float] | None
    ) -> None:
        if status["motion_blocked"] or not status["control_allowed"]:
            raise RosConflictError("未勾选“允许网页向真实机械臂发控制”，已拒绝运动")
        if not status["control_lease_valid"]:
            raise RosConflictError("网页控制权无效，已拒绝运动")
        if not status["hardware_ready"] or not status["motors_enabled"]:
            raise RosConflictError("真机未就绪或电机未使能，已拒绝运动")
        if not status["feedback_valid"] or not status["control_ready"]:
            raise RosConflictError("关节反馈超时或 MoveIt/轨迹控制接口未就绪")
        if status["executing"]:
            raise RosConflictError("上一条 ROS 轨迹仍在执行，请勿重复提交")
        if positions is not None and (
            len(positions) != 6 or not all(
                isinstance(value, (int, float)) and math.isfinite(value)
                for value in positions
            )
        ):
            raise ValueError("必须提供 joint1～joint6 的有限数值目标")
        limits = status.get("joint_limits") or {}
        for index, value in enumerate(positions or (), 1):
            bounds = limits.get(f"joint{index}")
            if bounds and not float(bounds[0]) - 0.001 <= value <= float(bounds[1]) + 0.001:
                raise ValueError(
                    f"joint{index} 目标 {value:g} rad 超出 URDF 限位 "
                    f"[{float(bounds[0]):g}, {float(bounds[1]):g}]"
                )

    async def follow(
        self, session_id: str, positions: list[float], velocity_scaling: float
    ) -> dict[str, Any]:
        """Coalesce drag samples and stream only the newest safe controller goal."""
        self._require_owner(session_id)
        status = self.status(session_id)
        # A running follow goal is the only execution allowed to accept a newer
        # target. All initial safety gates are identical to a manual move.
        if not self._follow_active:
            self._validate_arm_motion(status, positions)
        else:
            executing = status.get("executing")
            status = {**status, "executing": False}
            try:
                self._validate_arm_motion(status, positions)
            finally:
                status["executing"] = executing
        if not 0.0 < velocity_scaling <= 1.0:
            raise ValueError("速度比例必须在 (0, 1] 范围内")
        self._follow_target = (list(positions), velocity_scaling)
        self._follow_active = True
        self._status.update(follow_active=True, follow_pending=True, error=None)
        if self._follow_task is None or self._follow_task.done():
            self._follow_task = asyncio.create_task(self._follow_worker())
        return self.status(session_id)

    async def _follow_worker(self) -> None:
        try:
            while self._follow_active:
                target = self._follow_target
                self._follow_target = None
                self._status["follow_pending"] = False
                if target is None:
                    await asyncio.sleep(0.01)
                    continue
                delay = FOLLOW_SEND_INTERVAL - (time.monotonic() - self._follow_last_send)
                if delay > 0:
                    await asyncio.sleep(delay)
                if not self._follow_active:
                    break
                positions, velocity_scaling = target
                live = {**self.status(self._session_id), "executing": False}
                self._validate_arm_motion(live, positions)
                self._status.update(state="executing")
                await self._send({
                    "command": "follow", "positions": positions,
                    "velocity_scaling": velocity_scaling, "gripper_position": None,
                })
                self._follow_last_send = time.monotonic()
        except asyncio.CancelledError:
            raise
        except Exception as exc:  # noqa: BLE001
            self._follow_active = False
            self._follow_target = None
            self._status.update(
                follow_active=False, follow_pending=False,
                control_allowed=False, motion_blocked=True, error=str(exc),
            )
            try:
                await self._send({"command": "stop"})
            except RosControlError:
                pass
        finally:
            self._status.update(follow_active=False, follow_pending=False)

    async def stop_follow(self, session_id: str) -> dict[str, Any]:
        """Stop live drag without revoking an otherwise healthy Web lease."""
        self._require_owner(session_id)
        was_active = self._follow_active or self._status.get("executing")
        self._follow_active = False
        self._follow_target = None
        self._status.update(follow_active=False, follow_pending=False)
        if was_active:
            await self._send({"command": "follow_stop"})
        return self.status(session_id)

    async def stop(self, session_id: str, tolerate_idle: bool = False) -> dict[str, Any]:
        self._require_owner(session_id)
        if self._follow_active:
            await self.stop_follow(session_id)
        self._follow_active = False
        self._follow_target = None
        self._status.update(follow_active=False, follow_pending=False)
        self._status["control_allowed"] = False
        self._status["motion_blocked"] = True
        if self._status.get("executing") or tolerate_idle:
            await self._send({"command": "stop"})
        return self.status(session_id)

    async def disconnect(
        self,
        session_id: str,
        user_initiated: bool = True,
        return_home: bool = False,
        confirmed: bool = False,
    ) -> dict[str, Any]:
        async with self._lock:
            self._require_owner(session_id)
            self._status.update(
                control_allowed=False,
                web_control_authorized=False,
                motion_blocked=True,
            )
            guarded_disconnect = False
            try:
                if return_home:
                    if not user_initiated or not confirmed:
                        raise RosConflictError("安全回零只允许用户主动断开并明确确认")
                    status = self.status(session_id)
                    if not status["safe_home_configured"]:
                        self._status["last_failure_stage"] = "configuration"
                        raise RosConflictError("未配置 SRDF arm/home 安全零位，保留 ROS 会话")
                    if not status["motors_enabled"]:
                        self._status["last_failure_stage"] = "enabled"
                        raise RosConflictError("电机未使能，不能执行主动回零；保留 ROS 会话")
                    if not status["control_lease_valid"] or not status["control_ready"]:
                        self._status["last_failure_stage"] = "control_lease"
                        raise RosConflictError("控制权或轨迹接口无法确认，保留 ROS 会话")
                    # A deliberate safe-home transition commonly exceeds the
                    # normal browser heartbeat lease. It already owns this API
                    # request, so the watchdog must not race it by terminating
                    # the ROS helper halfway through the trajectory.
                    self._disconnect_in_progress = True
                    guarded_disconnect = True
                    try:
                        # Cancel/stop any in-flight trajectory before planning the
                        # deliberate safe-home transition.
                        await self.stop(session_id, tolerate_idle=True)
                        result = await self._run_operation(
                            "safe_disconnect", timeout=SAFE_HOME_TIMEOUT
                        )
                        self._status.update(result)
                    except RosUnavailableError:
                        # The helper reports the exact failure stage and keeps the
                        # ROS process alive for inspection/retry.
                        raise
                elif self._status.get("motors_enabled"):
                    await self.disable(session_id)
                await self._terminate()
                return self.status()
            finally:
                if guarded_disconnect:
                    self._disconnect_in_progress = False

    async def _watchdog(self) -> None:
        try:
            while self.reserved:
                await asyncio.sleep(0.5)
                if (self._last_feedback and
                        time.monotonic() - self._last_feedback > FEEDBACK_TIMEOUT and
                        self._status.get("feedback_valid")):
                    self._status.update(
                        state="feedback_timeout", feedback_valid=False,
                        feedback_stale=True, control_allowed=False,
                        motion_blocked=True, follow_active=False,
                        follow_pending=False,
                    )
                    self._follow_active = False
                    self._follow_target = None
                    await self._send({"command": "stop"})
                if (not self._disconnect_in_progress and
                        time.monotonic() - self._last_heartbeat > HEARTBEAT_TIMEOUT):
                    LOGGER.warning("ROS browser heartbeat expired; stopping the control session")
                    # Never home on heartbeat/network loss. The helper's
                    # shutdown path preempts motion with a measured-pose hold;
                    # it must not remove torque from an elevated mechanism.
                    await self._terminate("浏览器连接已丢失，已停止轨迹并禁止运动")
                    return
        except asyncio.CancelledError:
            raise

    async def _terminate(self, error: str | None = None) -> None:
        self._follow_active = False
        self._follow_target = None
        if self._follow_task and not self._follow_task.done():
            self._follow_task.cancel()
            await asyncio.gather(self._follow_task, return_exceptions=True)
        self._follow_task = None
        process = self._process
        if process is not None and process.returncode is None:
            try:
                if self._status.get("executing"):
                    await self._send({"command": "stop"})
                await self._send({"command": "shutdown"})
                await asyncio.wait_for(process.wait(), timeout=5)
            except (BrokenPipeError, ConnectionResetError, asyncio.TimeoutError):
                try:
                    os.killpg(process.pid, signal.SIGINT)
                    await asyncio.wait_for(process.wait(), timeout=5)
                except (ProcessLookupError, asyncio.TimeoutError):
                    if process.returncode is None:
                        try:
                            os.killpg(process.pid, signal.SIGKILL)
                        except ProcessLookupError:
                            pass
                        await process.wait()
        current = asyncio.current_task()
        for task in (self._reader_task, self._watchdog_task):
            if task and task is not current and not task.done():
                task.cancel()
        await asyncio.gather(*(
            task for task in (self._reader_task, self._watchdog_task)
            if task and task is not current
        ), return_exceptions=True)
        self._process = None
        self._reader_task = None
        self._watchdog_task = None
        self._session_id = None
        self._demo_active = False
        self._last_feedback = 0.0
        for future in self._operations.values():
            if not future.done():
                future.cancel()
        self._operations.clear()
        self._status = self._empty_status()
        if error:
            self._status.update(state="error", error=error)

    async def shutdown(self) -> None:
        async with self._lock:
            await self._terminate()



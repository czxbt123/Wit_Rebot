"""Safe Web adapter for gravity compensation on the persistent witd.

This service only opens a WIT_RPC/1 client connection to the witd endpoint
already owned by the ROS session.  It never starts witd or opens a device.
"""

from __future__ import annotations

import asyncio
from dataclasses import dataclass
import math
from pathlib import Path
import time
from typing import Any

from .ros_control import RosConflictError, RosControlSession, RosUnavailableError


class DemoConflictError(RuntimeError):
    pass


class DemoSafetyError(RuntimeError):
    pass


@dataclass
class _LocalTask:
    kind: str = "idle"
    mode: str = ""
    result: str = ""
    error: str = ""
    primary_error: str = ""
    camera_resume_error: str = ""
    started_at: float | None = None


class DemoTaskService:
    """Serialize gravity compensation with all ROS motion entry points."""

    def __init__(self, controller: Any, ros: RosControlSession, camera: Any = None):
        self._controller = controller
        self._ros = ros
        self._lock = asyncio.Lock()
        self._local = _LocalTask()
        self._owns_runtime_task = False
        self._witd_error = ""
        self._monitor: asyncio.Task | None = None
        self._monitor_stop = asyncio.Event()
        self._camera = camera
        self._banana_directory: Path | None = None
        self._banana_session_id: str | None = None
        self._banana_stage = ""
        self._native_gripper_active = False
        self._resume_camera_device: str | None = None

    async def watch_session(self, session_id: str) -> None:
        await self.close_session()
        self._monitor_stop.clear()
        self._monitor = asyncio.create_task(self._watch_session(session_id))

    async def close_session(self) -> None:
        self._monitor_stop.set()
        if self._monitor is not None:
            await self._monitor
            self._monitor = None

    async def _watch_session(self, session_id: str) -> None:
        endpoint = None
        try:
            while self._ros.owns(session_id) and not self._monitor_stop.is_set():
                # This read must not renew the browser control lease.
                status = self._ros.status()
                reported = status.get("witd_endpoint") if status.get("connected") else None
                async with self._lock:
                    if endpoint != reported and self._controller.connected:
                        await self._close_runtime("ROS 的 witd 端点已变化")
                    if not self._controller.connected:
                        self._owns_runtime_task = False
                        if reported:
                            try:
                                await asyncio.to_thread(
                                    self._controller.connect, channel=reported
                                )
                                endpoint = reported
                                self._witd_error = ""
                            except Exception as exc:  # noqa: BLE001
                                self._witd_error = f"witd Demo 连接失败: {exc}"
                        else:
                            self._witd_error = "ROS 尚未提供实机 witd 端点"
                    elif self._local.kind == "banana" and (
                        status.get("state") == "error" or not self._feedback_ok(status)
                    ):
                        await self._finish_banana(
                            session_id, safe_home=False,
                            reason="ROS 反馈失效，14 号 Demo 已请求停止",
                        )
                    elif self._owns_runtime_task and (
                        status.get("state") == "error" or not self._feedback_ok(status)
                    ):
                        await self._stop_owned_task("ROS 反馈失效，重力补偿已请求停止")
                try:
                    await asyncio.wait_for(self._monitor_stop.wait(), timeout=0.5)
                except asyncio.TimeoutError:
                    pass
        finally:
            async with self._lock:
                if self._local.kind == "banana":
                    await self._finish_banana(
                        session_id, safe_home=False, reason="ROS 会话已结束"
                    )
                await self._close_runtime("ROS 会话已结束")
                self._local = _LocalTask()
                self._witd_error = ""

    async def _stop_owned_task(self, reason: str) -> None:
        if not self._owns_runtime_task:
            return
        try:
            remote = await self.refresh_runtime_task()
            if remote.get("task", {}).get("active"):
                await asyncio.to_thread(self._controller.rpc, "DEMO STOP disable")
            self._local = _LocalTask(result="stopped", error=reason)
        except Exception as exc:  # noqa: BLE001
            # Closing the task owner's socket triggers witd's safe stop fallback.
            await asyncio.to_thread(self._controller.disconnect)
            self._local = _LocalTask(result="failed", error=f"{reason}: {exc}")
        finally:
            self._owns_runtime_task = False

    async def _close_runtime(self, reason: str) -> None:
        await self._stop_owned_task(reason)
        if self._controller.connected:
            await asyncio.to_thread(self._controller.disconnect)

    @property
    def motion_conflict(self) -> bool:
        if self._local.kind != "idle":
            return True
        if not self._controller.connected:
            return False
        remote = getattr(self._controller, "current_task", {}) or {}
        return bool(remote.get("active") and remote.get("kind") != "idle")

    def _require_ros_owner(self, session_id: str) -> dict[str, Any]:
        if not self._ros.owns(session_id):
            raise RosConflictError("ROS 控制会话不存在或已由其他页面持有")
        status = self._ros.status(session_id)
        if not status.get("connected"):
            raise RosUnavailableError("ROS 尚未连接")
        return status

    @staticmethod
    def _feedback_ok(status: dict[str, Any]) -> bool:
        return bool(
            status.get("feedback_valid")
            and not status.get("feedback_stale")
            and isinstance(status.get("measured_positions"), list)
            and len(status["measured_positions"]) == 6
        )

    def status(self, session_id: str | None = None) -> dict[str, Any]:
        ros = self._ros.status(session_id)
        connected = bool(getattr(self._controller, "connected", False))
        remote = dict(getattr(self._controller, "current_task", {}) or {})
        task = remote if connected and (
            remote.get("active") or self._local.kind == "gravity"
        ) else {
            "kind": self._local.kind,
            "mode": self._local.mode,
            "active": self._local.kind != "idle",
            "result": self._local.result,
            "error": self._local.error,
            "primary_error": self._local.primary_error,
            "camera_resume_error": self._local.camera_resume_error,
            "motor_ids": [],
            "csv_enabled": False,
            "stage": self._banana_stage if self._local.kind == "banana" else "",
            "previewing": bool(
                self._local.kind == "banana" and self._banana_directory and
                (self._banana_directory / "preview.jpg").is_file()
            ),
        }
        return {
            "ok": True,
            "task": task,
            "ros_connected": bool(ros.get("connected")),
            "feedback_valid": self._feedback_ok(ros),
            "feedback_stale": bool(ros.get("feedback_stale")),
            "motion_authorized": bool(
                ros.get("control_allowed") and ros.get("control_lease_valid")
            ),
            "motors_enabled": bool(ros.get("motors_enabled")),
            "witd_connected": connected,
            "witd_error": "" if connected else self._witd_error,
            "measured_positions": ros.get("measured_positions"),
            "feedback_age_ms": ros.get("feedback_age_ms"),
            "last_error": task.get("error") or ros.get("error"),
        }

    @property
    def banana_active(self) -> bool:
        return self._local.kind == "banana" and self._banana_directory is not None

    @property
    def banana_preview_path(self) -> Path | None:
        if not self.banana_active:
            return None
        path = self._banana_directory / "preview.jpg"
        return path if path.is_file() else None

    async def start_banana(
        self, session_id: str, directory: str, safety_confirmed: bool
    ) -> dict[str, Any]:
        if not safety_confirmed:
            raise DemoSafetyError("请先确认工作区已清空、急停可用且人员已离开运动范围")
        async with self._lock:
            if self._local.kind != "idle" or self.motion_conflict:
                raise DemoConflictError("已有 Demo 任务正在运行")
            ros = self._require_ros_owner(session_id)
            if not self._feedback_ok(ros):
                raise DemoSafetyError("ROS /joint_states 反馈无效或已过期")
            if not ros.get("control_allowed") or not ros.get("control_lease_valid"):
                raise DemoSafetyError("网页运动尚未授权或控制租约已失效")
            if not ros.get("motors_enabled") or not ros.get("control_ready"):
                raise DemoSafetyError("ROS POS_VEL 控制器未使能或尚未就绪")
            if not self._controller.connected:
                raise DemoSafetyError("Web 尚未连接当前 ROS 会话的常驻 witd")
            try:
                await asyncio.to_thread(
                    self._controller.rpc, "GRIPPER GRASP STATUS"
                )
            except Exception as exc:  # noqa: BLE001
                raise DemoSafetyError(
                    "当前常驻 witd 不支持原生 J7 接触夹持；"
                    "请先切换到包含 GRIPPER GRASP RPC 的新 witd"
                ) from exc
            root = (
                self._camera.repository / "WIT_vision/graspnet/records"
                if self._camera is not None else Path.cwd()
            ).resolve()
            work = Path(directory).expanduser().resolve()
            if work.parent != root or not work.is_dir():
                raise DemoSafetyError(f"Demo 记录目录必须位于 {root}")
            if self._camera is not None:
                camera_status = self._camera.status()
                self._resume_camera_device = (
                    camera_status.get("selected_device")
                    if camera_status.get("previewing") else None
                )
                await self._camera.stop()
            try:
                await self._ros.reserve_demo(session_id)
            except Exception:
                await self._resume_camera()
                raise
            self._banana_directory = work
            self._banana_session_id = session_id
            self._banana_stage = "starting"
            self._local = _LocalTask(
                kind="banana", mode="posvel", result="running",
                started_at=time.monotonic(),
            )
            return self.status(session_id)

    def _require_banana(self, session_id: str) -> None:
        self._require_ros_owner(session_id)
        if not self.banana_active or self._banana_session_id != session_id:
            raise DemoConflictError("当前终端未持有 14 号 Demo")

    async def banana_stage(self, session_id: str, stage: str) -> dict[str, Any]:
        self._require_banana(session_id)
        self._banana_stage = str(stage)[:120]
        return self.status(session_id)

    async def banana_move(
        self,
        session_id: str,
        positions: list[float] | None,
        velocity_scaling: float,
        gripper_position: float | None = None,
    ) -> dict[str, Any]:
        self._require_banana(session_id)
        return await self._ros.demo_move(
            session_id, positions, velocity_scaling, gripper_position
        )

    async def banana_grasp(
        self, session_id: str, grip: str, minimum_travel_rad: float
    ) -> dict[str, Any]:
        self._require_banana(session_id)
        if grip not in {"soft", "standard"}:
            raise ValueError("夹爪模式必须为 soft 或 standard")
        if not math.isfinite(minimum_travel_rad) or minimum_travel_rad < 0.0:
            raise ValueError("夹爪最小闭合行程无效")
        if self._native_gripper_active:
            raise DemoConflictError("原生 J7 接触夹持已在运行")
        if not self._controller.connected:
            raise RosUnavailableError("Web 尚未连接当前 ROS 会话的常驻 witd")
        try:
            # Use the resident runtime's native J7 contact task.  It is the
            # same incremental POS_VEL loop used by the successful standalone
            # commissioning console, including the soft 0.25 N·m drive cap.
            # Re-publishing tiny JointTrajectory points from Web repeatedly
            # restarted interpolation and left J7 almost stationary.
            try:
                await asyncio.to_thread(
                    self._controller.rpc, "GRIPPER GRASP STATUS"
                )
            except Exception as exc:  # noqa: BLE001
                raise RosUnavailableError(
                    "当前常驻 witd 不支持原生 J7 接触夹持；"
                    "请切换到包含 GRIPPER GRASP RPC 的新 witd",
                    details={"grasp_result": "UNSUPPORTED"},
                ) from exc

            response = await asyncio.to_thread(
                self._controller.rpc,
                f"GRIPPER GRASP START {grip} {float(minimum_travel_rad):.12g}",
            )
            self._native_gripper_active = True
            deadline = time.monotonic() + 27.0
            gripper = self._native_gripper_payload(response)
            while gripper.get("active"):
                if not self.banana_active or not self._ros.owns(session_id):
                    raise RosUnavailableError(
                        "ROS 或 14 号 Demo 会话已结束，原生 J7 夹持已停止"
                    )
                if time.monotonic() >= deadline:
                    raise RosUnavailableError(
                        "等待常驻 witd 的 J7 接触夹持结果超时",
                        details=gripper,
                    )
                await asyncio.sleep(0.05)
                response = await asyncio.to_thread(
                    self._controller.rpc, "GRIPPER GRASP STATUS"
                )
                gripper = self._native_gripper_payload(response)
            self._native_gripper_active = False
            gripper["gripper_motor_position_rad"] = gripper.get(
                "grasp_measured_position_rad"
            )
            gripper["gripper_torque_nm"] = gripper.get("grasp_torque_nm")
            if (gripper.get("grasp_result") == "STOPPED" and
                    not self.banana_active):
                raise RosUnavailableError(
                    "ROS 或 14 号 Demo 会话已结束，原生 J7 夹持已停止",
                    details=gripper,
                )
            if gripper.get("grasp_result") != "HELD":
                unmet = gripper.get("grasp_unmet_criteria") or []
                suffix = (
                    f"；未满足: {', '.join(map(str, unmet))}" if unmet else ""
                )
                detail = str(gripper.get("error") or "").strip()
                if detail:
                    suffix += f"；{detail}"
                raise RosUnavailableError(
                    "J7 未确认夹持，状态为 "
                    f"{gripper.get('grasp_result', 'UNKNOWN')}{suffix}",
                    details=gripper,
                )
            return {**self._ros.status(session_id), **gripper}
        except asyncio.CancelledError:
            await asyncio.shield(self._stop_native_gripper())
            raise
        except RosUnavailableError as exc:
            await self._stop_native_gripper()
            # Preserve the first motion/holding failure. Camera recovery is a
            # separate cleanup outcome and must never replace this cause.
            if self.banana_active and not self._local.primary_error:
                self._local.primary_error = str(exc)
                self._local.error = str(exc)
            raise
        except Exception as exc:  # noqa: BLE001
            await self._stop_native_gripper()
            error = RosUnavailableError(f"原生 J7 接触夹持失败: {exc}")
            if self.banana_active and not self._local.primary_error:
                self._local.primary_error = str(error)
                self._local.error = str(error)
            raise error from exc

    @staticmethod
    def _native_gripper_payload(response: dict[str, Any]) -> dict[str, Any]:
        gripper = response.get("gripper")
        if not isinstance(gripper, dict):
            raise RosUnavailableError("常驻 witd 返回了无效的 J7 夹持状态")
        return dict(gripper)

    async def _stop_native_gripper(self) -> None:
        if not self._native_gripper_active:
            return
        try:
            if self._controller.connected:
                await asyncio.to_thread(
                    self._controller.rpc, "GRIPPER GRASP STOP"
                )
        finally:
            self._native_gripper_active = False

    async def _resume_camera(self) -> None:
        device = self._resume_camera_device
        self._resume_camera_device = None
        if device and self._camera is not None:
            try:
                await self._camera.start(device)
            except Exception as exc:  # noqa: BLE001
                self._local.camera_resume_error = f"普通相机预览恢复失败: {exc}"

    async def _finish_banana(
        self, session_id: str, *, safe_home: bool, reason: str = ""
    ) -> dict[str, Any]:
        try:
            await self._stop_native_gripper()
            if self._ros.owns(session_id):
                await self._ros.finish_demo(session_id, safe_home=safe_home)
        finally:
            self._banana_directory = None
            self._banana_session_id = None
            self._banana_stage = ""
            primary_error = self._local.primary_error or reason
            self._local = _LocalTask(
                result="completed" if safe_home else "stopped",
                error=primary_error,
                primary_error=primary_error,
            )
            await self._resume_camera()
        return self.status(session_id)

    async def finish_banana(
        self, session_id: str, *, safe_home: bool
    ) -> dict[str, Any]:
        async with self._lock:
            self._require_banana(session_id)
            return await self._finish_banana(
                session_id, safe_home=safe_home,
                reason="" if safe_home else "Demo 已取消或失败",
            )

    async def refresh_runtime_task(self) -> dict[str, Any]:
        if not getattr(self._controller, "connected", False):
            raise DemoSafetyError(self._witd_error or "Web 尚未连接 witd")
        return await asyncio.to_thread(self._controller.rpc, "DEMO STATUS")

    async def start_gravity(
        self,
        session_id: str,
        mode: str,
        motor_ids: list[int],
        csv_enabled: bool,
        safety_confirmed: bool,
    ) -> dict[str, Any]:
        if mode not in {"free", "damped", "velocity_lock"}:
            raise ValueError("重力补偿模式必须为 free、damped 或 velocity_lock")
        if not motor_ids or len(set(motor_ids)) != len(motor_ids) or any(
            motor < 1 or motor > 6 for motor in motor_ids
        ):
            raise ValueError("请选择不重复的 J1～J6")
        if not safety_confirmed:
            raise DemoSafetyError("请现场托住机械臂、清空工作区并确认急停可用")

        async with self._lock:
            ros = self._require_ros_owner(session_id)
            if not self._feedback_ok(ros):
                raise DemoSafetyError("ROS 反馈无效或已过期，禁止切换重力模式")
            if not ros.get("control_allowed") or not ros.get("control_lease_valid"):
                raise DemoSafetyError("网页运动尚未授权或控制租约已失效")
            remote = await self.refresh_runtime_task()
            if remote.get("task", {}).get("active"):
                raise DemoConflictError("已有 Demo 任务正在运行")

            # Stop trajectory/follow first, then deactivate the ROS motion
            # controllers and confirm that the hardware is no longer enabled.
            if ros.get("executing") or ros.get("follow_active"):
                await self._ros.stop(session_id)
            current = self._ros.status(session_id)
            if current.get("motors_enabled") or current.get("control_ready"):
                current = await self._ros.disable(session_id)
            if (current.get("motors_enabled") or current.get("control_ready") or
                    current.get("executing") or current.get("follow_active")):
                raise DemoSafetyError("ROS 运动控制器未确认停用或电机未确认失能")

            command = "DEMO START GRAVITY {} {} {}".format(
                mode, ",".join(map(str, motor_ids)), int(csv_enabled)
            )
            try:
                await asyncio.to_thread(self._controller.rpc, command)
            except Exception as exc:
                self._local = _LocalTask(result="failed", error=str(exc))
                raise
            self._local = _LocalTask(
                kind="gravity", mode=mode, result="running",
                started_at=time.monotonic(),
            )
            self._owns_runtime_task = True
            return self.status(session_id)

    async def stop(self, session_id: str) -> dict[str, Any]:
        async with self._lock:
            self._require_ros_owner(session_id)
            if self._local.kind == "banana":
                return await self._finish_banana(
                    session_id, safe_home=False, reason="用户请求停止"
                )
            remote = await self.refresh_runtime_task()
            if remote.get("task", {}).get("active"):
                if not self._owns_runtime_task:
                    raise DemoConflictError("请在启动此 Demo 的终端停止任务")
                await asyncio.to_thread(self._controller.rpc, "DEMO STOP disable")
                self._owns_runtime_task = False
            self._local = _LocalTask(result="stopped")
            # Deliberately do not restore ROS controllers or motion permission.
            return self.status(session_id)

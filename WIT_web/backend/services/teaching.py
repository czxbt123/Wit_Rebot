from __future__ import annotations

import asyncio
import math
from typing import Any

from .ros_control import RosConflictError, RosControlSession, RosUnavailableError


class TeachingPlayback:
    """Run a recorded joint sequence through the active Web ROS lease."""

    def __init__(self, ros_control: RosControlSession):
        self.ros_control = ros_control
        self._task: asyncio.Task[None] | None = None
        self._stop = asyncio.Event()
        self._session_id: str | None = None
        self._status: dict[str, Any] = self._idle_status()

    @staticmethod
    def _idle_status() -> dict[str, Any]:
        return {
            "state": "idle",
            "active": False,
            "repeat": 0,
            "repeats": 0,
            "point": 0,
            "points": 0,
            "error": None,
        }

    @property
    def active(self) -> bool:
        return self._task is not None and not self._task.done()

    def owns(self, session_id: str) -> bool:
        return self.active and self._session_id == session_id

    def status(self, session_id: str | None = None) -> dict[str, Any]:
        result = dict(self._status)
        result["active"] = self.active
        result["owned"] = bool(session_id and session_id == self._session_id)
        return result

    def start(
        self,
        session_id: str,
        points: list[list[float]],
        repeats: int,
        velocity_scaling: float,
    ) -> dict[str, Any]:
        if self.active:
            raise RosConflictError("已有示教回放正在运行")
        if not self.ros_control.owns(session_id):
            raise RosConflictError("ROS 控制会话不存在或已由其他页面持有")
        live = self.ros_control.status(session_id)
        if not live.get("control_allowed") or not live.get("control_ready"):
            raise RosConflictError("请先使能机械臂并允许网页控制真机")
        if live.get("executing") or live.get("follow_active"):
            raise RosConflictError("当前 ROS 轨迹仍在执行，请先停止运动")
        if not 1 <= repeats <= 100:
            raise ValueError("回放次数必须在 1 到 100 之间")
        if not 0.01 <= velocity_scaling <= 1.0:
            raise ValueError("速度比例必须在 0.01 到 1.0 之间")
        if not 1 <= len(points) <= 100:
            raise ValueError("示教点数量必须在 1 到 100 之间")
        if any(
            len(point) != 6 or not all(
                isinstance(value, (int, float)) and math.isfinite(value)
                for value in point
            )
            for point in points
        ):
            raise ValueError("每个示教点必须包含 joint1～joint6 的有限数值")

        self._stop = asyncio.Event()
        self._session_id = session_id
        self._status = {
            "state": "starting",
            "active": True,
            "repeat": 0,
            "repeats": repeats,
            "point": 0,
            "points": len(points),
            "error": None,
        }
        copied = [list(point) for point in points]
        self._task = asyncio.create_task(
            self._run(session_id, copied, repeats, velocity_scaling)
        )
        return self.status(session_id)

    async def _run(
        self,
        session_id: str,
        points: list[list[float]],
        repeats: int,
        velocity_scaling: float,
    ) -> None:
        try:
            for repeat in range(1, repeats + 1):
                for point_number, positions in enumerate(points, 1):
                    if self._stop.is_set():
                        self._status.update(state="stopped", active=False)
                        return
                    self._status.update(
                        state="running", repeat=repeat, point=point_number, error=None
                    )
                    await self.ros_control.move(
                        session_id, positions, velocity_scaling, None
                    )
                    if not await self._wait_for_motion(session_id):
                        self._status.update(state="stopped", active=False)
                        return
            self._status.update(state="completed", active=False)
        except asyncio.CancelledError:
            self._status.update(state="stopped", active=False)
            raise
        except Exception as exc:  # noqa: BLE001
            self._status.update(state="failed", active=False, error=str(exc))
        finally:
            self._session_id = None

    async def _wait_for_motion(self, session_id: str) -> bool:
        deadline = asyncio.get_running_loop().time() + 120.0
        while True:
            if self._stop.is_set():
                if self.ros_control.owns(session_id):
                    await self.ros_control.stop(session_id, tolerate_idle=True)
                return False
            if not self.ros_control.owns(session_id):
                raise RosConflictError("ROS 控制会话已断开，示教回放停止")
            live = self.ros_control.status(session_id)
            if not live.get("executing"):
                if live.get("state") == "error":
                    raise RosUnavailableError(live.get("error") or "示教点执行失败")
                return True
            if asyncio.get_running_loop().time() >= deadline:
                await self.ros_control.stop(session_id, tolerate_idle=True)
                raise RosUnavailableError("示教点执行超过 120 秒，已请求停止")
            await asyncio.sleep(0.05)

    async def stop(self, session_id: str) -> dict[str, Any]:
        if not self.active:
            return self.status(session_id)
        if self._session_id != session_id:
            raise RosConflictError("示教回放由其他 ROS 页面持有")
        self._status["state"] = "stopping"
        self._stop.set()
        task = self._task
        if task is not None:
            try:
                await asyncio.wait_for(asyncio.shield(task), timeout=3.0)
            except asyncio.TimeoutError:
                task.cancel()
        self._status.update(state="stopped", active=False)
        return self.status(session_id)

    async def shutdown(self) -> None:
        if not self.active:
            return
        session_id = self._session_id
        self._stop.set()
        if self._task is not None:
            try:
                await asyncio.wait_for(asyncio.shield(self._task), timeout=3.0)
            except asyncio.TimeoutError:
                self._task.cancel()
                try:
                    await self._task
                except asyncio.CancelledError:
                    pass

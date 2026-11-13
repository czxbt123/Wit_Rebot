"""Safe multi-motor operations shared by joint and robot workspaces."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Iterable


@dataclass
class BatchResult:
    motor_id: int
    ok: bool
    message: str
    motor: dict | None = None

    def public(self) -> dict:
        return {
            "motor_id": self.motor_id,
            "ok": self.ok,
            "message": self.message,
            "motor": self.motor,
        }


class BatchControlService:
    """Coordinates group operations without leaking UI concerns into transport."""

    def __init__(self, controller) -> None:
        self.controller = controller

    def _ids(self, motor_ids: Iterable[int]) -> list[int]:
        ids = sorted({int(motor_id) for motor_id in motor_ids})
        if not ids:
            raise ValueError("请至少选择一台电机")
        known = {motor["motor_id"] for motor in self.controller.motors()}
        missing = [motor_id for motor_id in ids if motor_id not in known]
        if missing:
            raise ValueError(f"尚未扫描到电机：{missing}")
        return ids

    def command(
        self,
        motor_ids: Iterable[int],
        action: str,
        *,
        mode: str = "pos_vel",
        velocity_limit: float = 0.2,
        rollback_on_error: bool = True,
    ) -> dict:
        ids = self._ids(motor_ids)
        if action not in {"enable", "disable", "clear_error", "feedback", "stop", "zero"}:
            raise ValueError(f"不支持的批量操作：{action}")

        states = {
            item["motor_id"]: item
            for item in self.controller.motors()
            if item["motor_id"] in ids
        }
        if action == "zero":
            enabled = [motor_id for motor_id in ids if states[motor_id].get("enabled_hint")]
            if enabled:
                joints = "、".join(f"J{motor_id}" for motor_id in enabled)
                raise ValueError(f"全部调零前必须先将所有电机失能；当前仍已使能：{joints}")

        results: list[BatchResult] = []
        enabled_now: list[int] = []
        failed = False

        for motor_id in ids:
            try:
                state = states[motor_id]
                if action == "enable":
                    if state.get("enabled_hint"):
                        current_mode = state.get("control_mode")
                        if current_mode not in {None, mode}:
                            raise ValueError(
                                f"已在 {current_mode} 模式使能；如需切换到 {mode}，请先失能"
                            )
                        results.append(BatchResult(
                            motor_id, True, "已处于使能状态，无需重复使能", state
                        ))
                        continue
                    self.controller.prepare_mode(motor_id, mode)
                    motor = self.controller.command(
                        motor_id, "enable", velocity_limit=float(velocity_limit)
                    )
                    enabled_now.append(motor_id)
                    results.append(BatchResult(motor_id, True, "已使能并保持当前位置", motor))
                elif action == "stop":
                    control_mode = state.get("control_mode")
                    if control_mode == "pos_vel" and state.get("position") is not None:
                        result = self.controller.move(motor_id, "pos_vel", {
                            "position": float(state["position"]),
                            "velocity_limit": float(velocity_limit),
                        })
                        results.append(BatchResult(motor_id, True, "已停止并保持当前位置", result["motor"]))
                    elif control_mode == "velocity":
                        result = self.controller.move(motor_id, "velocity", {"velocity": 0.0})
                        results.append(BatchResult(motor_id, True, "目标速度已归零", result["motor"]))
                    else:
                        motor = self.controller.command(motor_id, "disable")
                        results.append(BatchResult(motor_id, True, "MIT/未知模式已安全失能", motor))
                else:
                    motor = self.controller.command(motor_id, action)
                    labels = {
                        "disable": "已失能",
                        "clear_error": "故障清除命令已发送",
                        "feedback": "反馈请求已发送",
                        "zero": "已将当前位置设置为零位",
                    }
                    results.append(BatchResult(motor_id, True, labels[action], motor))
            except Exception as exc:
                failed = True
                results.append(BatchResult(motor_id, False, str(exc)))
                if rollback_on_error:
                    break

        rolled_back = False
        if failed and rollback_on_error and action == "enable":
            rolled_back = True
            for motor_id in reversed(enabled_now):
                try:
                    self.controller.command(motor_id, "disable")
                except Exception:
                    pass
            attempted = {result.motor_id for result in results}
            for motor_id in ids:
                if motor_id not in attempted:
                    results.append(BatchResult(motor_id, False, "前序关节失败，未执行"))

        return {
            "ok": not failed,
            "action": action,
            "rolled_back": rolled_back,
            "results": [result.public() for result in sorted(results, key=lambda item: item.motor_id)],
            "motors": self.controller.motors(),
        }


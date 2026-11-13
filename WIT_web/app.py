from __future__ import annotations

import asyncio
from importlib.resources import files
import json
from pathlib import Path
import sys
from typing import Any

from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, JSONResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel, Field

from backend.witd_client import (
    PROTOCOL_NAME,
    TRANSPORT_NAME,
)
from backend.runtime_registry import RuntimeRegistry
from backend.services.batch_control import BatchControlService


ROOT = Path(getattr(sys, "_MEIPASS", Path(__file__).resolve().parent))
STATIC = ROOT / "static"
APP_VERSION = "0.4.0"
DESCRIPTION = (
    ROOT / "WIT_description"
    if getattr(sys, "frozen", False)
    else Path(__file__).resolve().parents[1] / "WIT_description"
)
app = FastAPI(title="WTZN Motion Studio", version=APP_VERSION)
controller = RuntimeRegistry()
batch_service = BatchControlService(controller)
event_loop: asyncio.AbstractEventLoop | None = None
clients: set[WebSocket] = set()
OBJECT_DICTIONARY = json.loads(
    files("wit_core.resources")
    .joinpath("wit_object_dictionary.json")
    .read_text(encoding="utf-8")
)


class ConnectBody(BaseModel):
    interface: str = "witd"
    channel: str = "127.0.0.1:8765"
    bitrate: int = 0


class RuntimeSelectBody(BaseModel):
    channel: str


class ScanBody(BaseModel):
    start_id: int = Field(1, ge=1, le=127)
    end_id: int = Field(7, ge=1, le=127)
    feedback_offset: int = Field(0x10, ge=0, le=0x7FF)
    timeout_ms: int = Field(300, ge=20, le=2000)


class CommandBody(BaseModel):
    action: str
    velocity_limit: float = Field(0.2, ge=0.0, le=30.0)


class PrepareModeBody(BaseModel):
    mode: str


class MoveBody(BaseModel):
    mode: str
    position: float = 0.0
    velocity: float = 0.0
    velocity_limit: float = Field(0.5, ge=0.0, le=30.0)
    kp: float = Field(0.0, ge=0.0, le=500.0)
    kd: float = Field(0.0, ge=0.0, le=5.0)
    torque: float = Field(0.0, ge=-10.0, le=10.0)
    safety_confirmed: bool = False


class LimitsBody(BaseModel):
    minimum: float
    maximum: float


class ArmHoldBody(BaseModel):
    velocity_limit: float = Field(0.2, ge=0.05, le=1.0)
    safety_confirmed: bool = False


class ArmExitBody(BaseModel):
    policy: str = "home"
    velocity_limit: float = Field(0.2, ge=0.05, le=1.0)
    safety_confirmed: bool = False


class BatchCommandBody(BaseModel):
    motor_ids: list[int] = Field(min_length=1)
    action: str
    mode: str = "pos_vel"
    velocity_limit: float = Field(0.2, ge=0.0, le=30.0)
    rollback_on_error: bool = True
    safety_confirmed: bool = False


class ParameterWriteBody(BaseModel):
    key: str
    value: float
    confirmed: bool = False


class TelemetryFocusBody(BaseModel):
    scope: str = "joint"
    motor_id: int | None = Field(None, ge=1, le=127)


class ParameterReadBody(BaseModel):
    keys: list[str] = Field(min_length=1, max_length=50)


async def broadcast(message: dict[str, Any]) -> None:
    dead: list[WebSocket] = []
    for client in tuple(clients):
        try:
            await client.send_json(message)
        except Exception:
            dead.append(client)
    for client in dead:
        clients.discard(client)


def on_controller_event(message: dict) -> None:
    if event_loop and event_loop.is_running():
        asyncio.run_coroutine_threadsafe(broadcast(message), event_loop)


controller.add_listener(on_controller_event)


@app.middleware("http")
async def prevent_stale_control_ui(request, call_next):
    """Control pages must not survive a backend/runtime migration in cache."""
    response = await call_next(request)
    path = request.url.path
    if path == "/" or path == "/index.html" or path.startswith("/static/js/"):
        response.headers["Cache-Control"] = "no-store, max-age=0"
    return response


app.mount("/static", StaticFiles(directory=STATIC), name="static")
app.mount(
    "/description",
    StaticFiles(directory=DESCRIPTION),
    name="robot-description",
)


@app.on_event("startup")
async def startup() -> None:
    global event_loop
    event_loop = asyncio.get_running_loop()


@app.on_event("shutdown")
async def shutdown() -> None:
    await asyncio.to_thread(controller.disconnect_all)


@app.get("/")
async def index() -> FileResponse:
    return FileResponse(STATIC / "index.html")


@app.get("/api/object-dictionary")
async def object_dictionary() -> JSONResponse:
    return JSONResponse(
        content=OBJECT_DICTIONARY,
        headers={"Cache-Control": "no-store"},
    )


@app.get("/api/status")
async def status() -> dict:
    return {
        "app_version": APP_VERSION,
        "connected": controller.connected,
        "interface": controller.interface,
        "protocol": PROTOCOL_NAME,
        "transport": TRANSPORT_NAME,
        "channel": controller.channel,
        "bitrate": controller.bitrate,
        "runtime_name": controller.runtime_name,
        "instance_id": controller.instance_id,
        "backend": controller.backend,
        "motion_protocol": controller.motion_protocol,
        "vendor_extension": controller.vendor_extension,
        "private_object_access": controller.private_object_access,
        "vendor_parameter_access": controller.vendor_parameter_access,
        "runtimes": controller.runtimes(),
        "arm_mode": controller.arm_mode,
        "control_hz": controller.runtime_control_hz if controller.interface == "witd" else None,
        "telemetry_hz": controller.telemetry_hz if controller.interface == "witd" else None,
        "motors": controller.motors(),
    }


@app.get("/api/adapters")
async def adapters() -> dict:
    return {"adapters": await asyncio.to_thread(controller.adapters)}


@app.get("/api/runtimes")
async def runtimes() -> dict:
    return {"runtimes": await asyncio.to_thread(controller.runtimes)}


@app.post("/api/runtimes/select")
async def select_runtime(body: RuntimeSelectBody) -> dict:
    try:
        await asyncio.to_thread(controller.select, body.channel)
        return {
            "ok": True,
            "connected": controller.connected,
            "runtime_name": controller.runtime_name,
            "instance_id": controller.instance_id,
            "channel": controller.channel,
            "backend": controller.backend,
            "motors": controller.motors(),
        }
    except Exception as exc:
        raise HTTPException(400, str(exc)) from exc


@app.post("/api/connect")
async def connect(body: ConnectBody) -> dict:
    try:
        await asyncio.to_thread(
            controller.connect,
            body.interface,
            body.channel,
            body.bitrate,
        )
        return {
            "ok": True,
            "interface": controller.interface,
            "channel": controller.channel,
            "bitrate": controller.bitrate,
            "runtime_name": controller.runtime_name,
            "instance_id": controller.instance_id,
            "backend": controller.backend,
            "motion_protocol": controller.motion_protocol,
            "vendor_extension": controller.vendor_extension,
            "private_object_access": controller.private_object_access,
            "vendor_parameter_access": controller.vendor_parameter_access,
        }
    except Exception as exc:
        raise HTTPException(400, str(exc)) from exc


@app.post("/api/disconnect")
async def disconnect() -> dict:
    await asyncio.to_thread(controller.disconnect)
    return {"ok": True}


@app.post("/api/telemetry/focus")
async def telemetry_focus(body: TelemetryFocusBody) -> dict:
    try:
        return await asyncio.to_thread(
            controller.set_telemetry_focus, body.motor_id, body.scope
        )
    except Exception as exc:
        raise HTTPException(400, str(exc)) from exc


@app.post("/api/scan")
async def scan(body: ScanBody) -> dict:
    if body.end_id < body.start_id:
        raise HTTPException(400, "结束 ID 必须大于或等于起始 ID")
    try:
        motors = await asyncio.to_thread(
            controller.scan,
            body.start_id,
            body.end_id,
            body.feedback_offset,
            body.timeout_ms,
        )
        return {"ok": True, "motors": motors}
    except Exception as exc:
        raise HTTPException(400, str(exc)) from exc


@app.post("/api/motors/{motor_id}/command")
async def command(motor_id: int, body: CommandBody) -> dict:
    try:
        motor = await asyncio.to_thread(
            controller.command, motor_id, body.action, body.velocity_limit
        )
        return {"ok": True, "motor": motor}
    except Exception as exc:
        raise HTTPException(400, str(exc)) from exc


@app.get("/api/motors/{motor_id}/dm-diagnostics")
async def dm_diagnostics(motor_id: int) -> dict:
    try:
        result = await asyncio.to_thread(controller.read_dm_diagnostics, motor_id)
        return {"ok": True, **result}
    except Exception as exc:
        raise HTTPException(400, str(exc)) from exc


@app.get("/api/motors/{motor_id}/parameters")
async def read_parameters(motor_id: int) -> dict:
    try:
        result = await asyncio.to_thread(controller.read_parameters, motor_id)
        return {"ok": True, **result}
    except Exception as exc:
        raise HTTPException(400, str(exc)) from exc


@app.post("/api/motors/{motor_id}/parameters/read")
async def read_parameter_subset(motor_id: int, body: ParameterReadBody) -> dict:
    try:
        result = await asyncio.to_thread(
            controller.read_parameters, motor_id, 300, body.keys
        )
        return {"ok": True, **result}
    except Exception as exc:
        raise HTTPException(400, str(exc)) from exc


@app.post("/api/motors/{motor_id}/parameters")
async def write_parameter(motor_id: int, body: ParameterWriteBody) -> dict:
    if not body.confirmed:
        raise HTTPException(400, "写入控制参数需要明确确认")
    try:
        result = await asyncio.to_thread(
            controller.write_parameter, motor_id, body.key, body.value
        )
        return {"ok": True, **result}
    except Exception as exc:
        raise HTTPException(400, str(exc)) from exc


@app.post("/api/motors/{motor_id}/prepare")
async def prepare_mode(motor_id: int, body: PrepareModeBody) -> dict:
    try:
        motor = await asyncio.to_thread(controller.prepare_mode, motor_id, body.mode)
        return {"ok": True, "motor": motor, "mode": body.mode}
    except Exception as exc:
        raise HTTPException(400, str(exc)) from exc


@app.post("/api/motors/{motor_id}/move")
async def move(motor_id: int, body: MoveBody) -> dict:
    if not body.safety_confirmed:
        raise HTTPException(400, "请先确认机械结构、限位和急停均已准备")
    try:
        result = await asyncio.to_thread(controller.move, motor_id, body.mode, body.model_dump())
        return {"ok": True, **result}
    except Exception as exc:
        raise HTTPException(400, str(exc)) from exc


@app.post("/api/motors/{motor_id}/limits")
async def set_limits(motor_id: int, body: LimitsBody) -> dict:
    try:
        motor = await asyncio.to_thread(
            controller.set_software_limits, motor_id, body.minimum, body.maximum
        )
        return {"ok": True, "motor": motor}
    except Exception as exc:
        raise HTTPException(400, str(exc)) from exc


@app.post("/api/arm/hold")
async def hold_arm(body: ArmHoldBody) -> dict:
    if not body.safety_confirmed:
        raise HTTPException(400, "请先确认机械臂已支撑、范围无障碍且急停可用")
    try:
        motors = await asyncio.to_thread(controller.hold_arm, body.velocity_limit)
        return {"ok": True, "arm_mode": controller.arm_mode, "motors": motors}
    except Exception as exc:
        raise HTTPException(400, str(exc)) from exc


@app.post("/api/arm/release")
async def release_arm() -> dict:
    try:
        motors = await asyncio.to_thread(controller.release_arm)
        return {"ok": True, "arm_mode": controller.arm_mode, "motors": motors}
    except Exception as exc:
        raise HTTPException(400, str(exc)) from exc


@app.post("/api/arm/exit")
async def safe_exit_arm(body: ArmExitBody) -> dict:
    if body.policy != "home":
        raise HTTPException(400, "该接口只接受显式 home；立即失能请使用全部失能")
    if not body.safety_confirmed:
        raise HTTPException(400, "请确认回零路径无障碍、机械臂已受控且急停可用")
    try:
        result = await asyncio.to_thread(
            controller.safe_exit, body.policy, body.velocity_limit
        )
        return {**result, "arm_mode": controller.arm_mode}
    except Exception as exc:
        raise HTTPException(400, str(exc)) from exc


@app.post("/api/batch/command")
async def batch_command(body: BatchCommandBody) -> dict:
    if body.action in {"enable", "stop"} and not body.safety_confirmed:
        raise HTTPException(400, "批量运动控制前需要解锁控制")
    try:
        return await asyncio.to_thread(
            batch_service.command,
            body.motor_ids,
            body.action,
            mode=body.mode,
            velocity_limit=body.velocity_limit,
            rollback_on_error=body.rollback_on_error,
        )
    except Exception as exc:
        raise HTTPException(400, str(exc)) from exc


@app.websocket("/ws")
async def websocket_endpoint(websocket: WebSocket) -> None:
    await websocket.accept()
    clients.add(websocket)
    await websocket.send_json({"type": "snapshot", "motors": controller.motors()})
    try:
        while True:
            await websocket.receive_text()
    except WebSocketDisconnect:
        clients.discard(websocket)

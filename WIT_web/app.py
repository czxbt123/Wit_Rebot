from __future__ import annotations

import asyncio
import json
import logging
from pathlib import Path
import sys
from typing import Any
from xml.etree import ElementTree as ET

from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, Response, StreamingResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel, Field, FiniteFloat, field_validator

from _monorepo import add_shared_packages

add_shared_packages()

from backend.witd_client import (
    PROTOCOL_NAME,
    TRANSPORT_NAME,
    WitdClientController,
)
from backend.profile import joint_config
from backend.runtime_registry import RuntimeRegistry
from backend.services.batch_control import BatchControlService
from backend.services.ros_control import (
    RosConflictError,
    RosControlSession,
    RosUnavailableError,
)
from backend.services.teaching import TeachingPlayback
from backend.services.demo_tasks import (
    DemoConflictError,
    DemoSafetyError,
    DemoTaskService,
)
from backend.services.camera_preview import CameraPreview
from backend.services.diagnostic_recording import DiagnosticRecording
from backend.services.vision_algorithms import VisionAlgorithmControl
from backend.services.sdk_demos import demo_catalog
from backend.local_runtime import LocalRuntime
from backend.services.active_robot_model import (
    PACKAGE_PREFIX,
    accessory_configuration,
    accessory_options,
    active_urdf,
    model_signature,
    selected_camera_mesh,
    update_accessory_configuration,
)
ROOT = Path(getattr(sys, "_MEIPASS", Path(__file__).resolve().parent))
STATIC = ROOT / "static"
APP_VERSION = "0.7.0"
DESCRIPTION = (
    ROOT / "WIT_description"
    if getattr(sys, "frozen", False)
    else Path(__file__).resolve().parents[1] / "WIT_description"
)
REPOSITORY = DESCRIPTION.parent
app = FastAPI(title="WTZN Motion Studio", version=APP_VERSION)
controller = RuntimeRegistry()
local_runtime = LocalRuntime(REPOSITORY)
batch_service = BatchControlService(controller)
camera_preview = CameraPreview(REPOSITORY)
vision_algorithms = VisionAlgorithmControl(REPOSITORY)


def direct_diagnostic_snapshot() -> dict[str, Any]:
    """Return a coherent snapshot from ordinary WITD or the active ROS session."""
    if controller.connected:
        return {
            "state": "enabled" if controller.arm_mode else "connected",
            "motors": controller.motors(),
        }
    try:
        status = ros_control.status()
    except (NameError, RuntimeError):
        return {"state": "disconnected", "motors": []}
    measured = status.get("measured_positions")
    if not status.get("feedback_valid") or not isinstance(measured, list):
        return {"state": status.get("state", "disconnected"), "motors": []}
    targets = status.get("target_positions")
    if not isinstance(targets, list) or len(targets) != len(measured):
        targets = measured
    motors = [
        {
            "motor_id": index + 1,
            "target_position": targets[index],
            "position": position,
        }
        for index, position in enumerate(measured[:6])
    ]
    if status.get("gripper_measured") is not None:
        motors.append({
            "motor_id": 7,
            "target_position": status.get("gripper_target"),
            "position": status.get("gripper_measured"),
            "velocity": status.get("gripper_velocity"),
            "torque": status.get("gripper_effort"),
        })
    return {"state": status.get("state", "ros"), "motors": motors}


diagnostic_recording = DiagnosticRecording(REPOSITORY, direct_diagnostic_snapshot)
ros_control: RosControlSession
teaching: TeachingPlayback
demo_tasks: DemoTaskService
control_connection_lock = asyncio.Lock()
motion_request_lock = asyncio.Lock()
urdf_lock = asyncio.Lock()
vision_resource_lock = asyncio.Lock()
urdf_xml: bytes | None = None
urdf_xml_signature: tuple[tuple[str, int, int], ...] | None = None
event_loop: asyncio.AbstractEventLoop | None = None
clients: dict[asyncio.Task[None], asyncio.Queue[str]] = {}
ros_feedback_clients: dict[asyncio.Task[None], asyncio.Queue[str]] = {}
WEBSOCKET_QUEUE_LIMIT = 64
LOGGER = logging.getLogger("uvicorn.error")


PANTHERA_URDF = "Wit_Rebot_HT.urdf"


def canonical_panthera_urdf() -> str:
    """Use our Xacro and accessory YAML as the Web model source of truth."""
    return active_urdf(DESCRIPTION)


def web_panthera_urdf() -> str:
    """Serve the complete active model, including selected accessories."""
    return canonical_panthera_urdf()


class ConnectBody(BaseModel):
    interface: str = "witd"
    channel: str = "127.0.0.1:8765"
    bitrate: int = 0
    auto_start: bool = True


class AccessoryConfigurationBody(BaseModel):
    camera_enabled: bool
    camera_model: str = Field(min_length=1, max_length=80)
    finger_rings_enabled: bool = False
    handle_enabled: bool = False


class CameraConnectBody(BaseModel):
    device: str | None = None


class VisionAlgorithmBody(BaseModel):
    mode: str = "detect"
    target_class: str = Field(min_length=1, max_length=80)
    classes: list[str] = Field(default_factory=list, max_length=12)


class DiagnosticPlotBody(BaseModel):
    csv_name: str | None = Field(None, max_length=255)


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

    @field_validator("mode")
    @classmethod
    def validate_mode(cls, value: str) -> str:
        if value != "pos_vel":
            raise ValueError("Web direct control only supports pos_vel")
        return value


class MoveBody(BaseModel):
    mode: str
    position: float = 0.0
    velocity: float = 0.0
    velocity_limit: float = Field(0.5, ge=0.0, le=30.0)
    kp: float = Field(0.0, ge=0.0, le=500.0)
    kd: float = Field(0.0, ge=0.0, le=5.0)
    torque: float = Field(0.0, ge=-10.0, le=10.0)
    safety_confirmed: bool = False

    @field_validator("mode")
    @classmethod
    def validate_mode(cls, value: str) -> str:
        if value != "pos_vel":
            raise ValueError("Web direct control only supports pos_vel")
        return value


class ArmMoveBody(BaseModel):
    mode: str
    positions: list[float] = Field(min_length=6, max_length=6)
    velocity_limit: float = Field(0.5, gt=0.0, le=3.0)
    kp: list[float] | None = Field(None, min_length=6, max_length=6)
    kd: list[float] | None = Field(None, min_length=6, max_length=6)
    safety_confirmed: bool = False

    @field_validator("mode")
    @classmethod
    def validate_arm_mode(cls, value: str) -> str:
        if value != "pos_vel":
            raise ValueError("Web direct control only supports pos_vel")
        return value


class ArmPathBody(BaseModel):
    mode: str
    points: list[list[FiniteFloat]] = Field(min_length=2, max_length=800)
    velocity_limit: float = Field(0.5, gt=0.0, le=3.0)
    interval_s: float = Field(0.05, ge=0.02, le=0.2)
    safety_confirmed: bool = False

    @field_validator("mode")
    @classmethod
    def validate_path_mode(cls, value: str) -> str:
        if value != "pos_vel":
            raise ValueError("Web TCP path only supports pos_vel")
        return value

    @field_validator("points")
    @classmethod
    def validate_path_points(cls, value: list[list[float]]) -> list[list[float]]:
        if any(len(point) != 6 for point in value):
            raise ValueError("TCP path points must each contain J1-J6")
        return value


class LimitsBody(BaseModel):
    minimum: float
    maximum: float


class ArmHoldBody(BaseModel):
    velocity_limit: float = Field(0.2, ge=0.05, le=1.0)
    mode: str = "pos_vel"
    safety_confirmed: bool = False

    @field_validator("mode")
    @classmethod
    def validate_mode(cls, value: str) -> str:
        if value != "pos_vel":
            raise ValueError("Web direct control only supports pos_vel")
        return value


class ArmSetZeroBody(BaseModel):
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


class TelemetryFocusBody(BaseModel):
    scope: str = "joint"
    motor_id: int | None = Field(None, ge=1, le=127)


class RosConnectBody(BaseModel):
    domain_id: int | None = Field(None, ge=0, le=232)

    @field_validator("domain_id", mode="before")
    @classmethod
    def empty_domain_uses_server_environment(cls, value):
        return None if value == "" else value


class RosSessionBody(BaseModel):
    session_id: str = Field(min_length=16, max_length=64)


class RosEnableBody(RosSessionBody):
    safety_confirmed: bool = False


class RosDisconnectBody(RosSessionBody):
    user_initiated: bool = True
    return_home: bool = False
    confirmed: bool = False


class RosControlPermissionBody(RosSessionBody):
    allowed: bool
    safety_confirmed: bool = False


class RosMoveBody(RosSessionBody):
    positions: tuple[
        FiniteFloat, FiniteFloat, FiniteFloat,
        FiniteFloat, FiniteFloat, FiniteFloat,
    ] | None = None
    gripper_position: float | None = Field(None, ge=0.0, le=0.04)
    velocity_scaling: float = Field(0.2, gt=0.0, le=1.0)


class RosFollowBody(RosSessionBody):
    positions: tuple[
        FiniteFloat, FiniteFloat, FiniteFloat,
        FiniteFloat, FiniteFloat, FiniteFloat,
    ]
    velocity_scaling: float = Field(0.2, gt=0.0, le=1.0)


class TeachingPlaybackBody(RosSessionBody):
    points: list[tuple[
        FiniteFloat, FiniteFloat, FiniteFloat,
        FiniteFloat, FiniteFloat, FiniteFloat,
    ]] = Field(min_length=1, max_length=100)
    repeats: int = Field(1, ge=1, le=100)
    velocity_scaling: float = Field(0.2, ge=0.01, le=1.0)


class GravityDemoBody(RosSessionBody):
    mode: str
    motor_ids: list[int] = Field(min_length=1, max_length=6)
    csv_enabled: bool = False
    safety_confirmed: bool = False


class DirectGravityDemoBody(BaseModel):
    mode: str
    motor_ids: list[int] = Field(default_factory=lambda: [1, 2, 3, 4, 5, 6], min_length=1, max_length=6)
    csv_enabled: bool = False
    safety_confirmed: bool = False

    @field_validator("mode")
    @classmethod
    def validate_mode(cls, value: str) -> str:
        if value not in {"free", "damped", "velocity_lock"}:
            raise ValueError("mode must be free, damped, or velocity_lock")
        return value


class DemoStopBody(RosSessionBody):
    pass


class BananaDemoStartBody(RosSessionBody):
    directory: str = Field(min_length=1, max_length=1024)
    safety_confirmed: bool = False


class BananaDemoStageBody(RosSessionBody):
    stage: str = Field(min_length=1, max_length=120)


class BananaDemoMoveBody(RosSessionBody):
    positions: tuple[
        FiniteFloat, FiniteFloat, FiniteFloat,
        FiniteFloat, FiniteFloat, FiniteFloat,
    ] | None = None
    gripper_position: float | None = Field(None, ge=0.0, le=0.04)
    velocity_scaling: float = Field(0.2, gt=0.0, le=1.0)


class BananaDemoGraspBody(RosSessionBody):
    grip: str = "soft"
    minimum_travel_rad: float = Field(ge=0.0, le=1.96)


class BananaDemoFinishBody(RosSessionBody):
    safe_home: bool = False


def _put_latest(queue: asyncio.Queue[str], payload: str) -> None:
    """Keep a slow read-only mirror client on the newest ROS sample."""
    if queue.full():
        try:
            queue.get_nowait()
        except asyncio.QueueEmpty:
            pass
    queue.put_nowait(payload)


def broadcast(message: dict[str, Any]) -> None:
    if not clients:
        return
    payload = json.dumps(message, ensure_ascii=False, separators=(",", ":"))
    for sender, queue in tuple(clients.items()):
        try:
            queue.put_nowait(payload)
        except asyncio.QueueFull:
            # A stalled client must reconnect for a fresh snapshot.
            clients.pop(sender, None)
            sender.cancel()


ROS_FEEDBACK_FIELDS = {
    "state", "connected", "ros_session", "feedback_valid", "feedback_stale",
    "feedback_sequence", "feedback_age_ms", "measured_positions",
    "gripper_measured", "gripper_velocity", "gripper_effort",
    "target_positions", "gripper_target", "error",
    "hardware_ready", "hardware_recoverable", "hardware_state",
    "motors_enabled", "control_ready", "control_allowed",
}


def broadcast_ros(message: dict[str, Any]) -> None:
    broadcast(message)
    ros = message.get("ros") if isinstance(message, dict) else None
    if not isinstance(ros, dict) or not ros_feedback_clients:
        return
    feedback = {key: ros.get(key) for key in ROS_FEEDBACK_FIELDS if key in ros}
    if "feedback_sequence" not in feedback:
        return
    payload = json.dumps(
        {"type": "ros_feedback", "ros": feedback},
        ensure_ascii=False,
        separators=(",", ":"),
    )
    for queue in tuple(ros_feedback_clients.values()):
        _put_latest(queue, payload)


ros_control = RosControlSession(broadcast_ros)
teaching = TeachingPlayback(ros_control)
demo_tasks = DemoTaskService(WitdClientController(), ros_control, camera_preview)


def on_controller_event(message: dict) -> None:
    loop = event_loop
    if loop and loop.is_running():
        loop.call_soon_threadsafe(broadcast, message)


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
    LOGGER.info(
        "[Web] robot_model=%s semantic_model=%s runtime=%s channel=%s",
        f"WIT_description/urdf/{PANTHERA_URDF}",
        "panthera_ht_ros_description_gripper.srdf",
        controller.runtime_name,
        controller.channel,
    )


@app.on_event("shutdown")
async def shutdown() -> None:
    global event_loop
    event_loop = None
    await teaching.shutdown()
    await demo_tasks.close_session()
    await ros_control.shutdown()
    await vision_algorithms.shutdown()
    await camera_preview.shutdown()
    await diagnostic_recording.shutdown()
    await asyncio.to_thread(controller.disconnect_all)
    await asyncio.to_thread(local_runtime.stop)


@app.get("/")
async def index() -> FileResponse:
    return FileResponse(STATIC / "index.html")


def official_joint_config() -> list[dict]:
    """Translate the active WIT profile to the official Host UI schema."""
    live = {motor["motor_id"]: motor for motor in controller.motors()}
    joints: list[dict] = []
    for motor_id in range(1, 8):
        profile = joint_config(motor_id)
        motor = live.get(motor_id, {})
        joints.append({
            "name": f"joint{motor_id}" if motor_id <= 6 else "gripper",
            "index": motor_id - 1,
            "min": float(profile["position_min"]),
            "max": float(profile["position_max"]),
            "kind": "arm" if motor_id <= 6 else "gripper",
            "motor_id": motor_id,
            "motor_model": profile["motor_model"],
            "velocity_max": float(profile["velocity_max"]),
            "currentValue": float(motor.get("position", 0.0) or 0.0),
        })
    return joints


@app.get("/api/config")
async def official_config() -> dict:
    """Compatibility surface for the official Panthera-HT Host frontend."""
    return {
        "robot_name": "Panthera-HT",
        "joints": official_joint_config(),
        "urdf_path": "/api/robot_description.urdf",
        "demo_mode": False,
        "connected": controller.connected,
        "control_freq": controller.runtime_control_hz,
        "control_mode": "position",
        "supported_modes": ["position"],
        "direct_control_modes": ["pos_vel"],
        "keyboard_control": False,
        "end_effector_link": "tcp_link",
        "end_effector_offset": 0.170100805,
        "gripper_limits": [0.0, 2.0],
        "backend": controller.backend,
        "backend_label": controller.backend_label,
        "runtime_name": controller.runtime_name,
        "accessories": accessory_configuration(DESCRIPTION),
    }


@app.get("/api/web/accessories")
async def web_accessories() -> dict:
    return {
        "configuration": accessory_configuration(DESCRIPTION),
        **accessory_options(DESCRIPTION),
        "applies_to": [
            "web_model", "local_witd_payload", "web_local_runtime",
            "pinocchio", "ros2",
        ],
    }


@app.get("/api/sdk/demos")
async def sdk_demos() -> dict:
    try:
        return {"demos": await asyncio.to_thread(demo_catalog, REPOSITORY)}
    except (OSError, RuntimeError) as exc:
        raise HTTPException(500, str(exc)) from exc


@app.get("/api/sdk/runtime/status")
async def sdk_runtime_status() -> dict:
    """Expose only managed runtime state; never create a second hardware owner."""
    if controller.connected:
        try:
            remote = await asyncio.to_thread(controller.rpc, "DEMO STATUS")
        except Exception as exc:
            raise HTTPException(503, str(exc)) from exc
        return {
            "ok": True,
            "connection": "witd",
            "task": remote.get("task", controller.current_task),
            "motors": controller.motors(),
        }
    ros = ros_control.status()
    if ros.get("connected"):
        return {**demo_tasks.status(), "connection": "ros"}
    return {"ok": True, "connection": "offline", "task": {"active": False}, "motors": []}


@app.get("/api/sdk/firmware")
async def sdk_firmware() -> dict:
    """Read cached HT firmware versions through the connected WITD owner."""
    if not controller.connected:
        raise HTTPException(409, "请先使用普通 WITD 连接机械臂")
    try:
        result = await asyncio.to_thread(controller.rpc, "HARDWARE_INFO")
    except Exception as exc:
        if "unknown" in str(exc).lower() or "HARDWARE_INFO" in str(exc):
            raise HTTPException(
                409,
                "当前 witd 版本过旧，不支持固件查询；请停止 Web，更新代码后重新启动以自动重编译 Runtime",
            ) from exc
        raise HTTPException(400, str(exc)) from exc
    versions = {
        int(item.get("motor_id", 0)): str(item.get("version", ""))
        for item in result.get("motors", [])
        if isinstance(item, dict)
    }
    missing = [
        motor_id for motor_id in range(1, 8)
        if versions.get(motor_id, "") in {"", "0.0.0"}
    ]
    if missing:
        joints = "、".join(f"J{motor_id}" for motor_id in missing)
        raise HTTPException(
            503,
            f"{joints} 固件版本回包不完整；请检查电机供电和串口后重新连接 WITD",
        )
    return result


@app.post("/api/sdk/gravity/start", status_code=202)
async def sdk_gravity_start(body: DirectGravityDemoBody) -> dict:
    """Start gravity compensation through the already-connected ordinary WITD."""
    if not body.safety_confirmed:
        raise HTTPException(400, "请托住机械臂、清空工作区并确认急停可用")
    if not controller.connected:
        raise HTTPException(409, "请先使用普通 WITD 连接机械臂")
    if not body.motor_ids or len(set(body.motor_ids)) != len(body.motor_ids) or any(
        motor < 1 or motor > 6 for motor in body.motor_ids
    ):
        raise HTTPException(422, "请选择不重复的 J1～J6")
    async with motion_request_lock:
        if teaching.active:
            raise HTTPException(409, "示教回放正在运行，请先停止回放")
        try:
            remote = await asyncio.to_thread(controller.rpc, "DEMO STATUS")
            if remote.get("task", {}).get("active"):
                raise HTTPException(409, "已有受控 Demo 正在运行")
            # Gravity mode owns J1--J6 directly and therefore requires the
            # ordinary hold controller to release the whole arm first.  This
            # happens through the same connected WITD, so no second serial
            # process is created.
            await asyncio.to_thread(controller.release_arm)
            enabled = [
                int(motor.get("motor_id", index + 1))
                for index, motor in enumerate(controller.motors()[:6])
                if motor.get("enabled_hint") is True
            ]
            if enabled:
                raise HTTPException(409, f"J1～J6 尚未完全失能：{enabled}")
            command = "DEMO START GRAVITY {} {} {}".format(
                body.mode,
                ",".join(map(str, body.motor_ids)),
                int(body.csv_enabled),
            )
            result = await asyncio.to_thread(controller.rpc, command)
            return {"ok": True, "connection": "witd", **result}
        except HTTPException:
            raise
        except Exception as exc:
            raise HTTPException(400, str(exc)) from exc


@app.post("/api/sdk/gravity/stop")
async def sdk_gravity_stop() -> dict:
    """Stop the direct gravity task; runtime finishes in the disabled state."""
    if not controller.connected:
        raise HTTPException(409, "普通 WITD 未连接")
    async with motion_request_lock:
        try:
            remote = await asyncio.to_thread(controller.rpc, "DEMO STATUS")
            if not remote.get("task", {}).get("active"):
                return {"ok": True, "connection": "witd", "task": remote.get("task", {})}
            result = await asyncio.to_thread(controller.rpc, "DEMO STOP disable")
            return {"ok": True, "connection": "witd", **result}
        except Exception as exc:
            raise HTTPException(400, str(exc)) from exc


@app.put("/api/web/accessories")
async def configure_web_accessories(body: AccessoryConfigurationBody) -> dict:
    global urdf_xml, urdf_xml_signature
    async with control_connection_lock:
        if controller.connected or ros_control.status().get("connected"):
            raise HTTPException(409, "请先断开机械臂，再修改配件和负载")
        try:
            value = await asyncio.to_thread(
                update_accessory_configuration,
                DESCRIPTION,
                {
                    "camera": {
                        "enabled": body.camera_enabled,
                        "model": body.camera_model,
                    },
                    "finger_rings": {"enabled": body.finger_rings_enabled},
                    "handle": {"enabled": body.handle_enabled},
                },
            )
            await asyncio.to_thread(local_runtime.stop)
            urdf_xml = None
            urdf_xml_signature = None
            return {
                "ok": True,
                "configuration": value,
                "message": "实例配置已保存；Web、SDK、ROS 2 与下次 witd 连接将使用同一装配状态",
            }
        except (OSError, RuntimeError, ValueError) as exc:
            raise HTTPException(400, str(exc)) from exc


@app.get("/api/arm_description_files")
async def official_description_files() -> dict:
    """Expose the canonical Panthera model and meshes used by the Web viewer."""
    files = {f"wit_description_ros/urdf/{PANTHERA_URDF}": "/api/robot_description.urdf"}
    for mesh in ET.fromstring(web_panthera_urdf()).iter("mesh"):
        filename = mesh.attrib["filename"]
        relative = filename.removeprefix(PACKAGE_PREFIX)
        files[f"wit_description_ros/{relative}"] = f"/description/{relative}"
    return {"success": True, "files": files, "base_url": "/description"}


@app.get("/api/robot_description.urdf")
async def robot_description() -> Response:
    global urdf_xml, urdf_xml_signature
    try:
        signature = model_signature(DESCRIPTION)
        if urdf_xml is None or urdf_xml_signature != signature:
            async with urdf_lock:
                signature = model_signature(DESCRIPTION)
                if urdf_xml is None or urdf_xml_signature != signature:
                    urdf_xml = (await asyncio.to_thread(web_panthera_urdf)).encode("utf-8")
                    urdf_xml_signature = signature
        return Response(urdf_xml, media_type="application/xml")
    except RuntimeError as exc:
        raise HTTPException(500, str(exc)) from exc


@app.get("/api/vision/model/camera.stl")
async def vision_camera_model() -> FileResponse:
    mesh = selected_camera_mesh(DESCRIPTION)
    if mesh is None:
        raise HTTPException(404, "配件配置中未启用相机")
    if not mesh.is_file():
        raise HTTPException(404, f"未找到相机三维模型：{mesh.name}")
    return FileResponse(mesh, media_type="model/stl", filename=mesh.name)


@app.get("/api/vision/camera/status")
async def vision_camera_status() -> dict:
    if demo_tasks.banana_active:
        task = demo_tasks.status().get("task", {})
        return {
            "state": "demo", "connected": True, "previewing": True,
            "device": "14 号香蕉抓取 · 带标注 RGB-D",
            "model": "Orbbec Gemini Pro Plus",
            "frame_sequence": None, "frame_age_ms": None,
            "error": task.get("error") or None,
            "selected_device": None,
            "demo_stage": task.get("stage", ""),
        }
    return camera_preview.status()


@app.get("/api/vision/camera/devices")
async def vision_camera_devices() -> dict:
    return await asyncio.to_thread(camera_preview.scan)


@app.post("/api/vision/camera/connect")
async def vision_camera_connect(body: CameraConnectBody | None = None) -> dict:
    async with vision_resource_lock:
        if demo_tasks.banana_active:
            raise HTTPException(409, "14 号 Demo 正在独占 RGB-D 相机")
        if vision_algorithms.status()["running"]:
            raise HTTPException(409, "视觉算法正在占用 RGB-D 相机")
        try:
            return await camera_preview.start(body.device if body else None)
        except (OSError, RuntimeError, PermissionError) as exc:
            raise HTTPException(503, str(exc)) from exc


@app.post("/api/vision/camera/disconnect")
async def vision_camera_disconnect() -> dict:
    async with vision_resource_lock:
        if demo_tasks.banana_active:
            raise HTTPException(409, "14 号 Demo 正在独占 RGB-D 相机")
        return await camera_preview.stop()


@app.get("/api/vision/camera/stream")
async def vision_camera_stream() -> StreamingResponse:
    if demo_tasks.banana_active:
        async def banana_frames():
            previous = None
            while demo_tasks.banana_active:
                path = demo_tasks.banana_preview_path
                try:
                    stamp = path.stat().st_mtime_ns if path else None
                    if path and stamp != previous:
                        frame = await asyncio.to_thread(path.read_bytes)
                        previous = stamp
                        yield (
                            b"--frame\r\nContent-Type: image/jpeg\r\n"
                            + f"Content-Length: {len(frame)}\r\n\r\n".encode()
                            + frame + b"\r\n"
                        )
                except (FileNotFoundError, OSError):
                    pass
                await asyncio.sleep(0.03)
        return StreamingResponse(
            banana_frames(),
            media_type="multipart/x-mixed-replace; boundary=frame",
            headers={"Cache-Control": "no-store"},
        )
    if not camera_preview.status()["previewing"]:
        raise HTTPException(409, "相机尚未连接")
    return StreamingResponse(
        camera_preview.frames(),
        media_type="multipart/x-mixed-replace; boundary=frame",
        headers={"Cache-Control": "no-store, max-age=0"},
    )


@app.get("/api/vision/algorithm/status")
async def vision_algorithm_status() -> dict:
    return vision_algorithms.status()


@app.post("/api/vision/algorithm/start", status_code=202)
async def vision_algorithm_start(body: VisionAlgorithmBody) -> dict:
    # Both algorithms own the RGB-D camera while capturing their input.  Stop
    # the lightweight color preview first so the SDK receives exclusive access.
    async with vision_resource_lock:
        if demo_tasks.banana_active:
            raise HTTPException(409, "14 号 Demo 正在独占 RGB-D 相机")
        await camera_preview.stop()
        try:
            return await vision_algorithms.start(body.mode, body.target_class, body.classes)
        except ValueError as exc:
            raise HTTPException(422, str(exc)) from exc
        except (OSError, RuntimeError) as exc:
            raise HTTPException(409, str(exc)) from exc


@app.post("/api/vision/algorithm/stop")
async def vision_algorithm_stop() -> dict:
    return await vision_algorithms.stop()


@app.get("/api/vision/algorithm/result/{token}")
async def vision_algorithm_result(token: str) -> FileResponse:
    try:
        result = vision_algorithms.result(token)
    except FileNotFoundError as exc:
        raise HTTPException(404, str(exc)) from exc
    return FileResponse(result)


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
        "backend_label": controller.backend_label,
        "motion_protocol": controller.motion_protocol,
        "vendor_extension": controller.vendor_extension,
        "vendor_parameter_access": controller.vendor_parameter_access,
        "runtimes": controller.runtimes(),
        "arm_mode": controller.arm_mode,
        "control_hz": controller.runtime_control_hz if controller.interface == "witd" else None,
        "telemetry_hz": controller.telemetry_hz if controller.interface == "witd" else None,
        "motors": controller.motors(),
    }


@app.get("/api/diagnostics/record/status")
async def diagnostic_record_status() -> dict:
    return diagnostic_recording.status()


@app.post("/api/diagnostics/record/start")
async def diagnostic_record_start() -> dict:
    try:
        return await diagnostic_recording.start()
    except RuntimeError as exc:
        raise HTTPException(409, str(exc)) from exc


@app.post("/api/diagnostics/record/stop")
async def diagnostic_record_stop() -> dict:
    try:
        return await diagnostic_recording.stop()
    except RuntimeError as exc:
        raise HTTPException(500, str(exc)) from exc


@app.post("/api/diagnostics/plot")
async def diagnostic_plot(body: DiagnosticPlotBody) -> dict:
    try:
        return await diagnostic_recording.plot(body.csv_name)
    except FileNotFoundError as exc:
        raise HTTPException(404, str(exc)) from exc
    except RuntimeError as exc:
        raise HTTPException(409, str(exc)) from exc


@app.get("/api/diagnostics/records/{name}")
async def diagnostic_record_file(name: str) -> FileResponse:
    try:
        path = diagnostic_recording.resolve(name)
    except FileNotFoundError as exc:
        raise HTTPException(404, str(exc)) from exc
    if path.suffix.lower() not in {".csv", ".png"}:
        raise HTTPException(404, "只允许读取 CSV 或 PNG 诊断文件")
    return FileResponse(path, filename=path.name)


@app.get("/api/adapters")
async def adapters() -> dict:
    return {"adapters": await asyncio.to_thread(controller.adapters)}


@app.get("/api/runtimes")
async def runtimes() -> dict:
    return {"runtimes": await asyncio.to_thread(controller.runtimes)}


@app.post("/api/runtimes/select")
async def select_runtime(body: RuntimeSelectBody) -> dict:
    async with control_connection_lock:
        if ros_control.status().get("connected"):
            raise HTTPException(409, "ROS 2 会话仍在连接，请先断开")
        return await select_runtime_channel(body)


async def select_runtime_channel(body: RuntimeSelectBody) -> dict:
    try:
        await asyncio.to_thread(controller.select, body.channel)
        return {
            "ok": True,
            "connected": controller.connected,
            "runtime_name": controller.runtime_name,
            "instance_id": controller.instance_id,
            "channel": controller.channel,
            "backend": controller.backend,
            "backend_label": controller.backend_label,
            "motors": controller.motors(),
        }
    except Exception as exc:
        raise HTTPException(400, str(exc)) from exc


@app.post("/api/connect")
async def connect(body: ConnectBody) -> dict:
    async with control_connection_lock:
        if ros_control.status().get("connected"):
            raise HTTPException(409, "ROS 2 会话仍在连接，请先断开")
        return await connect_runtime(body)


async def connect_runtime(body: ConnectBody) -> dict:
    try:
        try:
            await asyncio.to_thread(
                controller.connect,
                body.interface,
                body.channel,
                body.bitrate,
            )
        except (ConnectionError, OSError, RuntimeError):
            if not body.auto_start or body.interface != "witd":
                raise
            local_runtime.endpoint = body.channel
            await asyncio.to_thread(local_runtime.start)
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
            "backend_label": controller.backend_label,
            "motion_protocol": controller.motion_protocol,
            "vendor_extension": controller.vendor_extension,
            "vendor_parameter_access": controller.vendor_parameter_access,
        }
    except Exception as exc:
        raise HTTPException(400, str(exc)) from exc


@app.post("/api/disconnect")
async def disconnect() -> dict:
    await asyncio.to_thread(controller.disconnect)
    return {"ok": True}


@app.post("/api/ros/connect")
async def ros_connect(body: RosConnectBody) -> dict:
    async with control_connection_lock:
        if controller.connected:
            raise HTTPException(409, "遗留 WITD Web 直控仍连接，请先断开")
        try:
            status = await ros_control.connect(body.domain_id)
            await demo_tasks.watch_session(status["session_id"])
            return status
        except RosConflictError as exc:
            raise HTTPException(409, str(exc)) from exc
        except RosUnavailableError as exc:
            raise HTTPException(503, str(exc)) from exc


@app.get("/api/ros/status")
async def ros_status(session_id: str | None = None) -> dict:
    if session_id is not None and not ros_control.owns(session_id):
        raise HTTPException(409, "ROS 控制会话不存在或已由其他页面持有")
    return ros_control.status(session_id)


@app.post("/api/ros/heartbeat")
async def ros_heartbeat(body: RosSessionBody) -> dict:
    try:
        return await ros_control.heartbeat(body.session_id)
    except RosConflictError as exc:
        raise HTTPException(409, str(exc)) from exc


@app.post("/api/ros/enable")
async def ros_enable(body: RosEnableBody) -> dict:
    if not body.safety_confirmed:
        raise HTTPException(400, "请先现场确认急停可用且机械臂周围安全")
    try:
        async with motion_request_lock:
            if demo_tasks.motion_conflict:
                raise RosConflictError("重力补偿正在运行，请先停止")
            return await ros_control.enable(body.session_id)
    except RosConflictError as exc:
        raise HTTPException(409, str(exc)) from exc
    except RosUnavailableError as exc:
        raise HTTPException(503, str(exc)) from exc


@app.post("/api/ros/disable")
async def ros_disable(body: RosSessionBody) -> dict:
    if teaching.owns(body.session_id):
        await teaching.stop(body.session_id)
    try:
        return await ros_control.disable(body.session_id)
    except RosConflictError as exc:
        raise HTTPException(409, str(exc)) from exc
    except RosUnavailableError as exc:
        raise HTTPException(503, str(exc)) from exc


@app.post("/api/ros/control")
async def ros_control_permission(body: RosControlPermissionBody) -> dict:
    if not body.allowed and teaching.owns(body.session_id):
        await teaching.stop(body.session_id)
    if body.allowed and not body.safety_confirmed:
        raise HTTPException(400, "请先确认急停可用且机械臂周围无人员和障碍物")
    try:
        async with motion_request_lock:
            if body.allowed and demo_tasks.motion_conflict:
                raise RosConflictError("重力补偿正在运行，请先停止")
            return await ros_control.set_control_allowed(body.session_id, body.allowed)
    except RosConflictError as exc:
        raise HTTPException(409, str(exc)) from exc
    except RosUnavailableError as exc:
        raise HTTPException(503, str(exc)) from exc


@app.post("/api/ros/move", status_code=202)
async def ros_move(body: RosMoveBody) -> dict:
    try:
        async with motion_request_lock:
            if teaching.active:
                raise HTTPException(409, "示教回放正在运行，请先停止回放")
            if demo_tasks.motion_conflict:
                raise HTTPException(409, "重力补偿正在运行，请先停止")
            return await ros_control.move(
                body.session_id,
                list(body.positions) if body.positions is not None else None,
                body.velocity_scaling,
                body.gripper_position,
            )
    except RosConflictError as exc:
        raise HTTPException(409, str(exc)) from exc
    except RosUnavailableError as exc:
        raise HTTPException(503, str(exc)) from exc
    except ValueError as exc:
        raise HTTPException(422, str(exc)) from exc


@app.post("/api/ros/follow", status_code=202)
async def ros_follow(body: RosFollowBody) -> dict:
    try:
        async with motion_request_lock:
            if teaching.active:
                raise HTTPException(409, "示教回放正在运行，请先停止回放")
            if demo_tasks.motion_conflict:
                raise HTTPException(409, "重力补偿正在运行，请先停止")
            return await ros_control.follow(
                body.session_id, list(body.positions), body.velocity_scaling
            )
    except RosConflictError as exc:
        raise HTTPException(409, str(exc)) from exc
    except RosUnavailableError as exc:
        raise HTTPException(503, str(exc)) from exc
    except ValueError as exc:
        raise HTTPException(422, str(exc)) from exc


@app.post("/api/ros/follow/stop")
async def ros_follow_stop(body: RosSessionBody) -> dict:
    try:
        return await ros_control.stop_follow(body.session_id)
    except RosConflictError as exc:
        raise HTTPException(409, str(exc)) from exc
    except RosUnavailableError as exc:
        raise HTTPException(503, str(exc)) from exc


@app.post("/api/ros/stop")
async def ros_stop(body: RosSessionBody) -> dict:
    if teaching.owns(body.session_id):
        await teaching.stop(body.session_id)
        return ros_control.status(body.session_id)
    try:
        return await ros_control.stop(body.session_id)
    except RosConflictError as exc:
        raise HTTPException(409, str(exc)) from exc
    except RosUnavailableError as exc:
        raise HTTPException(503, str(exc)) from exc


@app.post("/api/ros/disconnect")
async def ros_disconnect(body: RosDisconnectBody) -> dict:
    try:
        async with control_connection_lock, motion_request_lock:
            if not ros_control.owns(body.session_id):
                raise RosConflictError("ROS 控制会话不存在或已由其他页面持有")
            if body.return_home and demo_tasks.motion_conflict:
                raise RosConflictError("请先停止重力补偿，再从 ROS 执行主动回零")
            if teaching.owns(body.session_id):
                await teaching.stop(body.session_id)
            status = await ros_control.disconnect(
                body.session_id,
                user_initiated=body.user_initiated,
                return_home=body.return_home,
                confirmed=body.confirmed,
            )
            await demo_tasks.close_session()
            return status
    except RosConflictError as exc:
        raise HTTPException(409, str(exc)) from exc
    except RosUnavailableError as exc:
        raise HTTPException(503, str(exc)) from exc


@app.get("/api/teaching/playback")
async def teaching_status(session_id: str | None = None) -> dict:
    if session_id is not None and not ros_control.owns(session_id):
        raise HTTPException(409, "ROS 控制会话不存在或已由其他页面持有")
    return teaching.status(session_id)


@app.post("/api/teaching/playback", status_code=202)
async def teaching_start(body: TeachingPlaybackBody) -> dict:
    try:
        async with motion_request_lock:
            if demo_tasks.motion_conflict:
                raise HTTPException(409, "重力补偿正在运行，请先停止")
            return teaching.start(
                body.session_id,
                [list(point) for point in body.points],
                body.repeats,
                body.velocity_scaling,
            )
    except RosConflictError as exc:
        raise HTTPException(409, str(exc)) from exc
    except RosUnavailableError as exc:
        raise HTTPException(503, str(exc)) from exc
    except ValueError as exc:
        raise HTTPException(422, str(exc)) from exc


@app.post("/api/teaching/playback/stop")
async def teaching_stop(body: RosSessionBody) -> dict:
    try:
        return await teaching.stop(body.session_id)
    except RosConflictError as exc:
        raise HTTPException(409, str(exc)) from exc


def _demo_http_error(exc: Exception) -> HTTPException:
    details = getattr(exc, "details", None)
    detail = ({**details, "ok": False, "error": str(exc)} if details else str(exc))
    if isinstance(exc, (RosConflictError, DemoConflictError)):
        return HTTPException(409, detail)
    if isinstance(exc, (RosUnavailableError, DemoSafetyError)):
        return HTTPException(503, detail)
    return HTTPException(422, detail)


@app.get("/api/demos/status")
async def demos_status(session_id: str | None = None) -> dict:
    if session_id is not None and not ros_control.owns(session_id):
        raise HTTPException(409, "ROS 控制会话不存在或已由其他页面持有")
    return demo_tasks.status(session_id)


@app.post("/api/demos/gravity", status_code=202)
async def demos_gravity(body: GravityDemoBody) -> dict:
    try:
        async with motion_request_lock:
            if teaching.active:
                raise DemoConflictError("示教回放正在运行，请先停止回放")
            return await demo_tasks.start_gravity(
                body.session_id,
                body.mode,
                body.motor_ids,
                body.csv_enabled,
                body.safety_confirmed,
            )
    except Exception as exc:
        raise _demo_http_error(exc) from exc


@app.post("/api/demos/stop")
async def demos_stop(body: DemoStopBody) -> dict:
    try:
        return await demo_tasks.stop(body.session_id)
    except Exception as exc:
        raise _demo_http_error(exc) from exc


@app.post("/api/demos/banana/start", status_code=202)
async def demos_banana_start(body: BananaDemoStartBody) -> dict:
    try:
        async with motion_request_lock, vision_resource_lock:
            if teaching.active:
                raise DemoConflictError("示教回放正在运行，请先停止回放")
            if vision_algorithms.status()["running"]:
                raise DemoConflictError("视觉算法正在运行，请先停止")
            return await demo_tasks.start_banana(
                body.session_id, body.directory, body.safety_confirmed
            )
    except Exception as exc:
        raise _demo_http_error(exc) from exc


@app.post("/api/demos/banana/stage")
async def demos_banana_stage(body: BananaDemoStageBody) -> dict:
    try:
        return await demo_tasks.banana_stage(body.session_id, body.stage)
    except Exception as exc:
        raise _demo_http_error(exc) from exc


@app.post("/api/demos/banana/move")
async def demos_banana_move(body: BananaDemoMoveBody) -> dict:
    try:
        return await demo_tasks.banana_move(
            body.session_id,
            list(body.positions) if body.positions is not None else None,
            body.velocity_scaling,
            body.gripper_position,
        )
    except Exception as exc:
        raise _demo_http_error(exc) from exc


@app.post("/api/demos/banana/grasp")
async def demos_banana_grasp(body: BananaDemoGraspBody) -> dict:
    try:
        return await demo_tasks.banana_grasp(
            body.session_id, body.grip, body.minimum_travel_rad
        )
    except Exception as exc:
        raise _demo_http_error(exc) from exc


@app.post("/api/demos/banana/finish")
async def demos_banana_finish(body: BananaDemoFinishBody) -> dict:
    try:
        async with motion_request_lock, vision_resource_lock:
            return await demo_tasks.finish_banana(
                body.session_id, safe_home=body.safe_home
            )
    except Exception as exc:
        raise _demo_http_error(exc) from exc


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


@app.post("/api/arm/move")
async def move_arm(body: ArmMoveBody) -> dict:
    if not body.safety_confirmed:
        raise HTTPException(400, "请先确认机械结构、限位和急停均已准备")
    try:
        async with motion_request_lock:
            return await asyncio.to_thread(
                controller.move_arm,
                body.positions,
                mode=body.mode,
                velocity_limit=body.velocity_limit,
                kp=body.kp,
                kd=body.kd,
            )
    except Exception as exc:
        raise HTTPException(400, str(exc)) from exc


@app.post("/api/arm/path")
async def move_arm_path(body: ArmPathBody) -> dict:
    if not body.safety_confirmed:
        raise HTTPException(400, "请先确认机械结构、限位和急停均已准备")
    try:
        async with motion_request_lock:
            return await asyncio.to_thread(
                controller.move_arm_path,
                body.points,
                mode=body.mode,
                velocity_limit=body.velocity_limit,
                interval_s=body.interval_s,
            )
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
        motors = await asyncio.to_thread(
            controller.hold_arm, body.velocity_limit, mode=body.mode
        )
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


@app.post("/api/arm/set-zero")
async def set_arm_zero(body: ArmSetZeroBody) -> dict:
    """Set disabled J1--J7 together at the prescribed mechanical reference pose."""
    if not body.safety_confirmed:
        raise HTTPException(
            400,
            "请确认 J1～J7 均已失能并处于机械零位，且 J7 夹爪已完全闭合",
        )
    try:
        motors = await asyncio.to_thread(controller.set_all_motor_zeros)
        return {
            "ok": True,
            "message": "J1～J7 机械零位校准并回读成功",
            "arm_mode": controller.arm_mode,
            "motors": motors,
        }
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
    queue: asyncio.Queue[str] = asyncio.Queue(maxsize=WEBSOCKET_QUEUE_LIMIT)
    queue.put_nowait(json.dumps({"type": "snapshot", "motors": controller.motors()},
                                ensure_ascii=False, separators=(",", ":")))

    async def send_messages() -> None:
        while True:
            await websocket.send_text(await queue.get())

    async def receive_messages() -> None:
        while True:
            if (await websocket.receive())["type"] == "websocket.disconnect":
                return

    sender = asyncio.create_task(send_messages())
    receiver = asyncio.create_task(receive_messages())
    clients[sender] = queue
    try:
        done, _ = await asyncio.wait((sender, receiver), return_when=asyncio.FIRST_COMPLETED)
        if sender in done and sender.cancelled():
            try:
                await asyncio.wait_for(websocket.close(code=1013), timeout=1)
            except (asyncio.TimeoutError, OSError, RuntimeError, WebSocketDisconnect):
                pass
        for task in done:
            if not task.cancelled():
                task.result()
    except (OSError, WebSocketDisconnect):
        pass
    finally:
        clients.pop(sender, None)
        sender.cancel()
        receiver.cancel()
        await asyncio.gather(sender, receiver, return_exceptions=True)


@app.websocket("/ws/ros-feedback")
async def ros_feedback_websocket(websocket: WebSocket, session_id: str) -> None:
    """Push latest-only, read-only joint feedback without replacing heartbeats."""
    if not ros_control.owns(session_id):
        await websocket.close(code=1008)
        return
    await websocket.accept()
    queue: asyncio.Queue[str] = asyncio.Queue(maxsize=1)
    initial = {
        key: value for key, value in ros_control.status().items()
        if key in ROS_FEEDBACK_FIELDS
    }
    queue.put_nowait(json.dumps(
        {"type": "ros_feedback", "ros": initial},
        ensure_ascii=False,
        separators=(",", ":"),
    ))

    async def send_feedback() -> None:
        while True:
            await websocket.send_text(await queue.get())

    async def receive_until_closed() -> None:
        while True:
            if (await websocket.receive())["type"] == "websocket.disconnect":
                return

    sender = asyncio.create_task(send_feedback())
    receiver = asyncio.create_task(receive_until_closed())
    ros_feedback_clients[sender] = queue
    try:
        done, _ = await asyncio.wait((sender, receiver), return_when=asyncio.FIRST_COMPLETED)
        for task in done:
            if not task.cancelled():
                task.result()
    except (OSError, WebSocketDisconnect):
        pass
    finally:
        ros_feedback_clients.pop(sender, None)
        sender.cancel()
        receiver.cancel()
        await asyncio.gather(sender, receiver, return_exceptions=True)

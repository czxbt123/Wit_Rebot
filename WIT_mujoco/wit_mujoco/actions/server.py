"""常驻 MuJoCo 仿真的本机动作控制服务。"""

from __future__ import annotations

from dataclasses import dataclass, field
import json
import queue
import socket
import threading
import time
from typing import Any

import mujoco
import numpy as np

from .remote import DEFAULT_HOST, DEFAULT_PORT
from .runner import SimulationRunner
from ..control import MotorCommandController
from ..bridge.protocol import (
    PROTOCOL_NAME,
    SCHEMA_VERSION,
    require_product,
    require_schema,
)


@dataclass
class _PendingRequest:
    payload: dict[str, Any]
    completed: threading.Event = field(default_factory=threading.Event)
    response: dict[str, Any] | None = None


class LocalControlServer:
    """把网络请求排队到拥有 ``MjData`` 的主线程执行。"""

    def __init__(
        self,
        runner: SimulationRunner,
        host: str = DEFAULT_HOST,
        port: int = DEFAULT_PORT,
    ) -> None:
        self.runner = runner
        self.host = host
        self.port = port
        self.control_enabled = True
        assert runner.controller is not None
        self.motor_controller = MotorCommandController(
            runner.controller, has_gripper=runner.has_gripper
        )
        self.motor_session_active = False
        self._initial_qpos = runner.data.qpos.copy()
        self._initial_qvel = runner.data.qvel.copy()
        self._initial_arm_positions = runner.arm_positions().copy()
        self._requests: queue.Queue[_PendingRequest] = queue.Queue()
        self._stop = threading.Event()
        self._socket: socket.socket | None = None
        self._thread: threading.Thread | None = None

    def start(self) -> None:
        server_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        server_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        server_socket.bind((self.host, self.port))
        server_socket.listen(8)
        server_socket.settimeout(0.5)
        self._socket = server_socket
        self._thread = threading.Thread(target=self._accept_loop, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._socket is not None:
            self._socket.close()
        while True:
            try:
                pending = self._requests.get_nowait()
            except queue.Empty:
                break
            pending.response = {"ok": False, "error": "MuJoCo 控制服务已关闭"}
            pending.completed.set()

    def _accept_loop(self) -> None:
        while not self._stop.is_set():
            try:
                assert self._socket is not None
                connection, _address = self._socket.accept()
            except (OSError, socket.timeout):
                continue
            threading.Thread(target=self._handle_connection, args=(connection,), daemon=True).start()

    def _handle_connection(self, connection: socket.socket) -> None:
        with connection:
            try:
                connection.settimeout(6.0)
                connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                request_file = connection.makefile("r", encoding="utf-8")
                while not self._stop.is_set():
                    line = request_file.readline(1_000_001)
                    if not line:
                        return
                    if len(line) > 1_000_000:
                        raise ValueError("控制请求过大")
                    pending = _PendingRequest(json.loads(line))
                    self._requests.put(pending)
                    if not pending.completed.wait(5.0):
                        raise TimeoutError("MuJoCo 主循环未及时处理命令")
                    response = pending.response or {"ok": False, "error": "控制服务无响应"}
                    connection.sendall(
                        (json.dumps(response, ensure_ascii=False) + "\n").encode("utf-8")
                    )
            except Exception as exc:
                response = {"ok": False, "error": str(exc)}
                try:
                    connection.sendall(
                        (json.dumps(response, ensure_ascii=False) + "\n").encode("utf-8")
                    )
                except OSError:
                    pass

    def process_pending(self) -> None:
        """只能由 MuJoCo 主线程调用。"""
        while True:
            try:
                pending = self._requests.get_nowait()
            except queue.Empty:
                return
            try:
                pending.response = {"ok": True, **self._execute(pending.payload)}
            except Exception as exc:
                pending.response = {"ok": False, "error": str(exc)}
            finally:
                pending.completed.set()

    def _execute(self, payload: dict[str, Any]) -> dict[str, Any]:
        command = payload.get("command")
        runner = self.runner
        controller = runner.controller
        assert controller is not None

        require_schema(payload)
        require_product(payload, runner.product.product_id)

        if command == "hello":
            return {
                "protocol": PROTOCOL_NAME,
                "schema_version": SCHEMA_VERSION,
                "product_id": runner.product.product_id,
                "model": runner.model_spec.name,
                "joint_names": list(controller.joint_names),
                "gripper_joint_names": (
                    ["L_finger_joint", "R_finger_joint"] if runner.has_gripper else []
                ),
                "timestep": float(runner.model.opt.timestep),
                "motor_count": self.motor_controller.motor_count,
            }

        if command == "status":
            return {
                "protocol": PROTOCOL_NAME,
                "schema_version": SCHEMA_VERSION,
                "product": runner.product.product_id,
                "model": runner.model_spec.name,
                "joint_names": list(controller.joint_names),
                "gripper_joint_names": (
                    ["L_finger_joint", "R_finger_joint"] if runner.has_gripper else []
                ),
                "joint_ranges": [
                    runner.model.jnt_range[joint.joint_id].tolist()
                    for joint in controller.joints
                ],
                "control_enabled": self.control_enabled,
                "simulation_time": runner.data.time,
            }
        if command == "state":
            return self._joint_state()
        if command == "exchange":
            positions = payload.get("positions")
            if positions is None:
                raise ValueError("exchange 请求缺少 positions")
            controller.set_target(positions)
            if "gripper_position" in payload:
                runner.set_gripper_opening(float(payload["gripper_position"]))
            state = self._joint_state()
            state["sequence"] = payload.get("sequence")
            return state
        if command == "motor_exchange":
            commands = payload.get("commands")
            if not isinstance(commands, list) or not commands:
                raise ValueError("motor_exchange requires a non-empty commands array")
            first_motor_exchange = not self.motor_session_active
            self.motor_controller.update_commands(commands, runner.data)
            self.motor_session_active = True
            if first_motor_exchange:
                # Remove actuator forces left by the legacy pose holder before
                # reporting the first disabled motor sample.
                self.motor_controller.apply(
                    runner.data, set_gripper_position=runner.set_gripper_opening
                )
                runner.apply_gripper()
                mujoco.mj_forward(runner.model, runner.data)
            state = self._motor_state()
            state["sequence"] = payload.get("sequence")
            return state
        if command == "motor_state":
            return self._motor_state()
        if command == "set_target":
            controller.set_target(payload["joints"])
            return {"target": controller.target_qpos.tolist()}
        if command == "set_gripper":
            runner.set_gripper_opening(float(payload["opening"]))
            return {"opening": runner._gripper_target_opening}
        if command == "set_control":
            enabled = bool(payload["enabled"])
            if enabled and bool(payload.get("hold_current", True)):
                controller.set_target(runner.arm_positions())
            self.control_enabled = enabled
            return {"control_enabled": enabled}
        if command == "reset_arm":
            for value, joint in zip(self._initial_arm_positions, controller.joints):
                runner.data.qpos[joint.qpos_id] = value
                runner.data.qvel[joint.dof_id] = 0
            controller.set_target(self._initial_arm_positions)
            self.control_enabled = True
            mujoco.mj_forward(runner.model, runner.data)
            return {"joints": runner.arm_positions().tolist()}
        if command == "reset_scene":
            runner.data.qpos[:] = self._initial_qpos
            runner.data.qvel[:] = self._initial_qvel
            if runner.model.nu:
                runner.data.ctrl[:] = 0
            runner.data.qfrc_applied[:] = 0
            controller.set_target(self._initial_arm_positions)
            if runner.has_gripper:
                runner.set_gripper_opening(0.0)
            self.control_enabled = True
            mujoco.mj_forward(runner.model, runner.data)
            return {"joints": runner.arm_positions().tolist()}
        if command == "reset_object":
            name = str(payload["name"])
            position = np.asarray(payload["position"], dtype=float)
            if position.shape != (3,):
                raise ValueError("物体位置必须包含 x、y、z 三个值")
            body_id = mujoco.mj_name2id(runner.model, mujoco.mjtObj.mjOBJ_BODY, name)
            if body_id < 0:
                raise KeyError(f"找不到物体 {name}")
            joint_id = int(runner.model.body_jntadr[body_id])
            if joint_id < 0 or int(runner.model.jnt_type[joint_id]) != int(mujoco.mjtJoint.mjJNT_FREE):
                raise ValueError(f"物体 {name} 不是自由物体")
            qpos_id = int(runner.model.jnt_qposadr[joint_id])
            dof_id = int(runner.model.jnt_dofadr[joint_id])
            runner.data.qpos[qpos_id : qpos_id + 3] = position
            runner.data.qpos[qpos_id + 3 : qpos_id + 7] = [1.0, 0.0, 0.0, 0.0]
            runner.data.qvel[dof_id : dof_id + 6] = 0
            mujoco.mj_forward(runner.model, runner.data)
            return {"name": name, "position": position.tolist()}
        if command == "object_state":
            name = str(payload["name"])
            body_id = mujoco.mj_name2id(runner.model, mujoco.mjtObj.mjOBJ_BODY, name)
            if body_id < 0:
                raise KeyError(f"找不到物体 {name}")
            return {
                "name": name,
                "position": runner.data.xpos[body_id].tolist(),
                "quaternion": runner.data.xquat[body_id].tolist(),
            }
        if command == "contacts":
            pairs = []
            for index in range(runner.data.ncon):
                contact = runner.data.contact[index]
                pairs.append(
                    [
                        mujoco.mj_id2name(runner.model, mujoco.mjtObj.mjOBJ_GEOM, contact.geom1),
                        mujoco.mj_id2name(runner.model, mujoco.mjtObj.mjOBJ_GEOM, contact.geom2),
                    ]
                )
            return {"pairs": pairs}
        raise ValueError(f"未知控制命令：{command}")

    def _joint_state(self) -> dict[str, Any]:
        runner = self.runner
        controller = runner.controller
        assert controller is not None
        positions = []
        velocities = []
        efforts = []
        for joint in controller.joints:
            positions.append(float(runner.data.qpos[joint.qpos_id]))
            velocities.append(float(runner.data.qvel[joint.dof_id]))
            efforts.append(
                float(
                    runner.data.qfrc_actuator[joint.dof_id]
                    + runner.data.qfrc_applied[joint.dof_id]
                )
            )
        gripper_positions, gripper_velocities, gripper_efforts = runner.gripper_state()
        return {
            # ``joints`` is retained for the existing action examples.
            "joints": positions,
            "positions": positions,
            "velocities": velocities,
            "efforts": efforts,
            "target": controller.target_qpos.tolist(),
            "gripper_positions": gripper_positions,
            "gripper_velocities": gripper_velocities,
            "gripper_efforts": gripper_efforts,
            "gripper_target": (
                runner._gripper_target_opening if runner.has_gripper else None
            ),
            "simulation_time": float(runner.data.time),
        }

    def _motor_state(self) -> dict[str, Any]:
        runner = self.runner
        controller = runner.controller
        assert controller is not None
        motor_ids = list(range(1, self.motor_controller.motor_count + 1))
        positions = [float(runner.data.qpos[joint.qpos_id]) for joint in controller.joints]
        velocities = [float(runner.data.qvel[joint.dof_id]) for joint in controller.joints]
        efforts = [
            float(runner.data.qfrc_actuator[joint.dof_id] + runner.data.qfrc_applied[joint.dof_id])
            for joint in controller.joints
        ]
        if runner.has_gripper:
            gripper_positions, gripper_velocities, gripper_efforts = runner.gripper_state()
            # Opening [m] -> Panthera J7 angle [rad].
            positions.append(float(gripper_positions[0] / 0.02))
            velocities.append(float(gripper_velocities[0] / 0.02))
            efforts.append(float(gripper_efforts[0] * 0.02))
        return {
            "motor_ids": motor_ids,
            "positions": positions,
            "velocities": velocities,
            "efforts": efforts,
            "statuses": [
                1 if bool(enabled) else 0 for enabled in self.motor_controller._enabled
            ],
            "simulation_time": float(runner.data.time),
        }


def run_control_server(
    product_id: str,
    model_name: str | None = None,
    *,
    host: str = DEFAULT_HOST,
    port: int = DEFAULT_PORT,
    viewer: bool = True,
    viewer_fps: float = 60.0,
    show_collision: bool = False,
    stop_event: threading.Event | None = None,
    ready_event: threading.Event | None = None,
) -> int:
    if viewer_fps <= 0:
        raise ValueError("查看器帧率必须大于0")
    runner = SimulationRunner(product_id, model_name, controlled=True)
    server = LocalControlServer(runner, host, port)
    server.start()
    if ready_event is not None:
        ready_event.set()
    print(f"MuJoCo 控制服务已启动：tcp://{host}:{port}")
    print(f"当前机械臂：{runner.product.display_name} / {runner.model_spec.name}")
    print("关闭查看器或按 Ctrl+C 停止服务")

    window = None
    try:
        if viewer:
            from mujoco import viewer as mujoco_viewer

            window = mujoco_viewer.launch_passive(runner.model, runner.data)
            window.opt.geomgroup[3] = int(show_collision)

        frame_period = 1.0 / viewer_fps
        next_frame_time = runner.data.time + frame_period
        simulation_start = runner.data.time
        wall_start = time.perf_counter()
        while (stop_event is None or not stop_event.is_set()) and (window is None or window.is_running()):
            # Pace every physics step instead of running one viewer frame's
            # worth of steps as a burst and then sleeping for the rest of the
            # 60 Hz frame.  The old burst/sleep pattern made the MuJoCo window
            # look smooth while synchronous ROS state replies arrived in
            # clusters, so robot_state_publisher drove RViz with uneven TF
            # updates.
            server.process_pending()
            if server.motor_session_active:
                server.motor_controller.apply(
                    runner.data,
                    set_gripper_position=runner.set_gripper_opening,
                )
                runner.apply_gripper()
            elif server.control_enabled:
                assert runner.controller is not None
                runner.controller.apply(runner.data)
                runner.apply_gripper()
            else:
                if runner.model.nu:
                    runner.data.ctrl[:] = 0
                runner.data.qfrc_applied[:] = 0
            mujoco.mj_step(runner.model, runner.data)

            if window is not None and runner.data.time >= next_frame_time:
                window.sync()
                while next_frame_time <= runner.data.time:
                    next_frame_time += frame_period

            target_wall = wall_start + (runner.data.time - simulation_start)
            remaining = target_wall - time.perf_counter()
            if remaining > 0:
                time.sleep(remaining)
    except KeyboardInterrupt:
        print("\n正在停止 MuJoCo 控制服务……")
    finally:
        server.stop()
        if window is not None:
            window.close()
            shutdown_deadline = time.perf_counter() + 5.0
            while window.m is not None and time.perf_counter() < shutdown_deadline:
                time.sleep(0.01)
    return 0

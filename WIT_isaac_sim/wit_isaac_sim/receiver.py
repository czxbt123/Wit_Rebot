from __future__ import annotations

import argparse
import json
import signal
import socket
import threading
import time
import traceback

import numpy as np

from .protocol import JointCommand, StateRequest, StateResponse, decode_packet, encode_packet
from .motor_bridge import MotorModel, MotorServer
from .registry import (
    DEFAULT_PRODUCT_ID,
    PACKAGE_ROOT,
    PRODUCT_IDS,
    ProductSpec,
    load_product,
)

RUNNING = True


def _stop(*_: object) -> None:
    global RUNNING
    RUNNING = False


def gripper_joint_targets(position: float, maximum: float, signs: np.ndarray) -> np.ndarray:
    """Map the public one-dimensional gripper coordinate to both finger joints."""
    return signs * min(max(float(position), 0.0), float(maximum))


def logical_gripper_position(
    joint_positions: np.ndarray, maximum: float, signs: np.ndarray
) -> float:
    """Recover the public gripper coordinate from measured finger positions."""
    if joint_positions.size == 0:
        return 0.0
    active = np.abs(signs) > 1e-12
    values = joint_positions[active] / signs[active]
    return min(max(float(np.mean(values)), 0.0), float(maximum))


class IsaacJointMirror:
    """One receiver and one workcell implementation shared by every product."""

    def __init__(
        self,
        spec: ProductSpec,
        headless: bool = False,
        control_mode: str | None = None,
        motor_bridge_port: int | None = None,
    ) -> None:
        self.spec = spec
        self.headless = headless
        self.latest_q = np.asarray(spec.initial_positions, dtype=np.float64)
        self.latest_gripper = 0.0
        configured_mode = str(spec.environment["physics"].get("control_mode", "physics"))
        self.control_mode = control_mode or configured_mode
        if self.control_mode not in {"physics", "mirror"}:
            raise ValueError("control_mode must be physics or mirror")
        self.last_sequence: dict[str, int] = {}
        self.command_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.command_socket.bind((spec.host, spec.command_port))
        self.command_socket.setblocking(False)
        self.feedback_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.motor_model = MotorModel(
            spec.position_stiffness,
            spec.position_damping,
        )
        self.motor_state_lock = threading.RLock()
        self.motor_q = self.latest_q.copy()
        self.motor_dq = np.zeros(6, dtype=np.float64)
        self.motor_last_q = self.latest_q.copy()
        self.motor_last_time: float | None = None
        self.motor_effort = np.zeros(6, dtype=np.float64)
        self.motor_gripper_rad = 0.0
        self.motor_session_active = False
        self.motor_server = MotorServer(
            spec.host,
            motor_bridge_port or spec.motor_bridge_port,
            spec.product_id,
            self._motor_request,
        )
        self.app = None

    def _add_ground(self) -> None:
        from isaacsim.core.api.materials.omni_pbr import OmniPBR
        from isaacsim.core.api.materials.physics_material import PhysicsMaterial
        from isaacsim.core.api.objects import GroundPlane

        ground = self.spec.environment["ground"]
        physics_material = PhysicsMaterial(
            prim_path="/World/Physics_Materials/ground",
            static_friction=float(ground["static_friction"]),
            dynamic_friction=float(ground["dynamic_friction"]),
            restitution=float(ground["restitution"]),
        )
        visual_material = OmniPBR(
            prim_path="/World/Looks/grid_ground_material",
            texture_path=str((PACKAGE_ROOT / ground["texture"]).resolve()),
            texture_scale=np.asarray(ground["texture_scale"], dtype=np.float64),
            color=np.ones(3, dtype=np.float64),
        )
        self.world.scene.add(
            GroundPlane(
                prim_path=str(ground["prim_path"]),
                name="shared_ground_plane",
                z_position=float(ground["z_position"]),
                physics_material=physics_material,
                visual_material=visual_material,
            )
        )

    def _add_lighting(self) -> None:
        from isaacsim.core.utils.stage import get_current_stage
        from pxr import Gf, Sdf, UsdLux

        lighting = self.spec.environment["lighting"]
        stage = get_current_stage()
        dome = UsdLux.DomeLight.Define(stage, Sdf.Path("/World/DomeLight"))
        dome.CreateIntensityAttr(float(lighting["dome_intensity"]))
        dome.CreateColorAttr(Gf.Vec3f(*lighting["dome_color"]))
        distant = UsdLux.DistantLight.Define(stage, Sdf.Path("/World/DistantLight"))
        distant.CreateIntensityAttr(float(lighting["distant_intensity"]))
        distant.AddRotateXYZOp().Set(Gf.Vec3f(*lighting["distant_rotation_deg"]))

    def _add_collision_filter(self) -> None:
        if not self.spec.collision_filter_suffixes:
            return
        from isaacsim.core.utils.stage import get_current_stage
        from pxr import Sdf, UsdPhysics

        stage = get_current_stage()
        group_path = Sdf.Path("/World/RobotInternalNoCollideGroup")
        group = UsdPhysics.CollisionGroup.Define(stage, group_path)
        collection = group.GetCollidersCollectionAPI()
        if collection is None:
            collection = UsdPhysics.CollectionAPI.Apply(group.GetPrim(), "colliders")
        relation = collection.GetIncludesRel() or collection.CreateIncludesRel()
        for suffix in self.spec.collision_filter_suffixes:
            collider = Sdf.Path(self.spec.prim_path + suffix)
            if stage.GetPrimAtPath(collider).IsValid():
                relation.AddTarget(collider)
        filtered = group.GetFilteredGroupsRel() or group.CreateFilteredGroupsRel()
        filtered.AddTarget(group_path)

    def setup(self) -> None:
        try:
            try:
                from isaacsim.simulation_app import SimulationApp
            except ImportError:
                from isaacsim import SimulationApp
        except ImportError as exc:
            raise RuntimeError("请使用 Isaac Sim 官方 python.sh 启动此模块") from exc

        launch_config: dict[str, object] = {"headless": self.headless}
        if self.headless:
            # A dynamics-only run must not spend minutes compiling the RTX
            # path-tracing pipeline.  GUI runs keep Isaac Sim's normal renderer.
            launch_config.update(
                {
                    "renderer": "MinimalRendering",
                    "minimal_shading_mode": 4,
                    "disable_viewport_updates": True,
                    "multi_gpu": False,
                }
            )
        self.app = SimulationApp(launch_config)
        from isaacsim.core.api import World
        from isaacsim.core.prims import SingleArticulation
        from isaacsim.core.utils.stage import add_reference_to_stage

        physics = self.spec.environment["physics"]
        physics_hz = float(physics["physics_hz"])
        render_hz = float(physics["render_hz"])
        self.world = World(
            physics_dt=1.0 / physics_hz,
            rendering_dt=1.0 / render_hz,
            stage_units_in_meters=float(physics["stage_units_in_meters"]),
        )
        self._add_ground()
        self._add_lighting()
        add_reference_to_stage(
            str(self.spec.workcell_asset_path), self.spec.workcell_prim_path
        )
        asset = self.spec.asset_path
        if self.spec.product_id == "wit_rebot_ht_v1":
            from .registry import MONOREPO_ROOT
            import sys
            if str(MONOREPO_ROOT) not in sys.path:
                sys.path.insert(0, str(MONOREPO_ROOT))
            from WIT_isaac_sim.tools.convert_Wit_Rebot_HT_visuals import active_asset
            asset = active_asset()
        add_reference_to_stage(str(asset), self.spec.prim_path)
        self._add_collision_filter()
        self.robot = SingleArticulation(prim_path=self.spec.prim_path, name="selected_robot")
        self.world.scene.add(self.robot)
        self.world.reset()
        self.robot.initialize()

        dof_names = list(self.robot.dof_names)
        missing = [name for name in self.spec.joint_names if name not in dof_names]
        if missing:
            raise RuntimeError(f"USD 缺少主关节 {missing}；实际 DOF: {dof_names}")
        self.arm_indices = np.asarray(
            [dof_names.index(name) for name in self.spec.joint_names], dtype=np.int64
        )
        self.arm_signs = np.asarray(self.spec.isaac_joint_signs, dtype=np.float64)
        missing_gripper = [name for name in self.spec.gripper_joint_names if name not in dof_names]
        if missing_gripper:
            raise RuntimeError(f"USD 缺少夹爪关节 {missing_gripper}；实际 DOF: {dof_names}")
        self.gripper_indices = np.asarray(
            [dof_names.index(name) for name in self.spec.gripper_joint_names], dtype=np.int64
        )
        self.gripper_signs = np.asarray(self.spec.gripper_signs, dtype=np.float64)
        self.all_control_indices = np.concatenate((self.arm_indices, self.gripper_indices))
        self.robot.set_joint_positions(
            self.arm_signs * self.latest_q, joint_indices=self.arm_indices
        )
        self.robot.set_joint_velocities(np.zeros(6), joint_indices=self.arm_indices)
        if self.gripper_indices.size:
            initial_gripper = gripper_joint_targets(
                self.latest_gripper, self.spec.gripper_max, self.gripper_signs
            )
            self.robot.set_joint_positions(initial_gripper, joint_indices=self.gripper_indices)
            self.robot.set_joint_velocities(
                np.zeros(len(initial_gripper)), joint_indices=self.gripper_indices
            )

        self.controller = self.robot.get_articulation_controller()
        from .kinematics import SerialKinematics

        canonical_model = SerialKinematics(
            self.spec.urdf_path, self.spec.joint_names, self.spec.end_effector_frame
        )
        self.arm_lower = canonical_model.lower
        self.arm_upper = canonical_model.upper
        limits = self.controller.get_joint_limits()[self.arm_indices]
        isaac_ros_lower = np.minimum(
            self.arm_signs * limits[:, 0], self.arm_signs * limits[:, 1]
        )
        isaac_ros_upper = np.maximum(
            self.arm_signs * limits[:, 0], self.arm_signs * limits[:, 1]
        )
        if np.any(self.arm_lower < isaac_ros_lower - 1e-3) or np.any(
            self.arm_upper > isaac_ros_upper + 1e-3
        ):
            raise RuntimeError(
                "Isaac USD 关节范围未覆盖规范 URDF；请修正 USD 限位或关节符号映射"
            )
        if self.control_mode == "physics":
            kps, kds = self.controller.get_gains()
            kps = np.asarray(kps, dtype=np.float64).copy()
            kds = np.asarray(kds, dtype=np.float64).copy()
            kps[self.arm_indices] = self.spec.position_stiffness
            kds[self.arm_indices] = self.spec.position_damping
            if self.gripper_indices.size:
                kps[self.gripper_indices] = self.spec.gripper_position_stiffness
                kds[self.gripper_indices] = self.spec.gripper_position_damping
            self.controller.set_gains(kps=kps, kds=kds, save_to_usd=False)
            efforts = np.asarray(
                (*self.spec.max_effort, *self.spec.gripper_max_effort), dtype=np.float64
            )
            self.controller.set_max_efforts(efforts, joint_indices=self.all_control_indices)
        hold_kps, hold_kds = self.controller.get_gains()
        self.position_hold_kps = np.asarray(hold_kps, dtype=np.float64).copy()
        self.position_hold_kds = np.asarray(hold_kds, dtype=np.float64).copy()
        self.applied_kps = self.position_hold_kps.copy()
        self.applied_kds = self.position_hold_kds.copy()
        self._apply_targets()
        self._snapshot_motor_state()
        self.motor_server.start()

        if not self.headless:
            from isaacsim.core.utils.viewports import set_camera_view

            for _ in range(3):
                self.app.update()
            camera = self.spec.environment["camera"]
            set_camera_view(
                eye=np.asarray(camera["eye"], dtype=np.float64),
                target=np.asarray(camera["target"], dtype=np.float64),
                camera_prim_path="/OmniverseKit_Persp",
            )
        print(f"[receiver] {self.spec.product_id} / {self.spec.display_name}")
        print(
            f"[receiver] udp://{self.spec.host}:{self.spec.command_port}; "
            f"mode={self.control_mode}; physics={physics_hz:g}Hz; DOF={dof_names}"
        )
        print(
            f"[receiver] WIT_SIMULATOR/1 tcp://{self.spec.host}:"
            f"{self.motor_server.port} -> witd --simulator isaac@{self.spec.host}:"
            f"{self.motor_server.port}"
        )

    def _snapshot_motor_state(self) -> None:
        q = self.arm_signs * np.asarray(
            self.robot.get_joint_positions(joint_indices=self.arm_indices), dtype=np.float64
        )
        simulation_time = float(getattr(self.world, "current_time", 0.0))
        gripper_rad = 0.0
        if self.gripper_indices.size:
            fingers = np.asarray(
                self.robot.get_joint_positions(joint_indices=self.gripper_indices), dtype=np.float64
            )
            gripper_rad = logical_gripper_position(
                fingers, self.spec.gripper_max, self.gripper_signs
            ) / 0.02
        with self.motor_state_lock:
            # Isaac 6.2 can report non-zero revolute velocities while the measured
            # position is stationary (most visible on J5/J6 of the HT asset).
            # Derive encoder velocity from consecutive physics samples instead;
            # this is also the signal the external motor bridge actually needs.
            if self.motor_last_time is None:
                dq = np.zeros(6, dtype=np.float64)
            else:
                dt = simulation_time - self.motor_last_time
                raw_dq = (
                    (q - self.motor_last_q) / dt
                    if dt > 1e-9
                    else np.zeros(6, dtype=np.float64)
                )
                velocity_filter_alpha = 0.25
                dq = (
                    velocity_filter_alpha * raw_dq
                    + (1.0 - velocity_filter_alpha) * self.motor_dq
                )
            self.motor_q[:] = q
            self.motor_dq[:] = dq
            self.motor_last_q[:] = q
            self.motor_last_time = simulation_time
            self.motor_gripper_rad = gripper_rad

    def _motor_state(self) -> dict[str, object]:
        with self.motor_state_lock:
            return {
                "motor_ids": list(range(1, 8)),
                "positions": [*self.motor_q.tolist(), self.motor_gripper_rad],
                "velocities": [*self.motor_dq.tolist(), 0.0],
                "efforts": [*self.motor_effort.tolist(), 0.0],
                "statuses": self.motor_model.statuses(),
                "simulation_time": float(getattr(self.world, "current_time", 0.0)),
            }

    def _motor_request(self, request: dict[str, object]) -> dict[str, object]:
        command = request.get("command")
        if command == "motor_state":
            return self._motor_state()
        if command == "motor_exchange":
            with self.motor_state_lock:
                measured = np.concatenate((self.motor_q, [self.motor_gripper_rad]))
            self.motor_model.update(request.get("commands", []), measured)
            self.motor_session_active = True
            state = self._motor_state()
            state["sequence"] = request.get("sequence")
            return state
        raise ValueError(f"unknown Isaac command {command!r}")

    def _apply_motor_commands(self, dt: float) -> None:
        from isaacsim.core.utils.types import ArticulationAction

        with self.motor_state_lock:
            q, dq = self.motor_q.copy(), self.motor_dq.copy()
        effort, gripper = self.motor_model.step(q, dq, dt)
        enabled, modes, references = self.motor_model.arm_drive_state()
        commands = self.motor_model.arm_commands_snapshot()
        posvel = enabled & np.asarray(
            [mode == "position_velocity" for mode in modes], dtype=bool
        )
        mit = enabled & np.asarray([mode == "mit" for mode in modes], dtype=bool)
        velocity = enabled & np.asarray([mode == "velocity" for mode in modes], dtype=bool)

        # A real disabled arm is expected to be physically supported.  In an
        # unattended simulator there is nobody to catch it, so keep the last
        # measured pose parked until at least one of J1-J6 is enabled.  This
        # also prevents witd's initial disabled feedback probe from dropping
        # the model under gravity and tripping the hard-speed safety check.
        arm_enabled = bool(np.any(enabled))
        if not arm_enabled:
            self.latest_q[:] = q
            if not (
                np.array_equal(self.applied_kps, self.position_hold_kps)
                and np.array_equal(self.applied_kds, self.position_hold_kds)
            ):
                self.controller.set_gains(
                    kps=self.position_hold_kps,
                    kds=self.position_hold_kds,
                    save_to_usd=False,
                )
                self.applied_kps = self.position_hold_kps.copy()
                self.applied_kds = self.position_hold_kds.copy()
            if gripper is not None:
                self.latest_gripper = gripper
            with self.motor_state_lock:
                self.motor_effort[:] = 0.0
            self._apply_targets()
            return

        # Panthera POS_VEL and MIT are both drive-level commands.  Use PhysX's
        # implicit joint drives for their PD terms; applying the same stiff PD
        # as an explicit one-step effort is numerically impulsive on the light
        # wrist links.  MIT torque_ff remains an explicit effort.
        kps = self.position_hold_kps.copy()
        kds = self.position_hold_kds.copy()
        targets = q.copy()
        target_velocities = np.zeros(6, dtype=np.float64)
        feedforward = np.zeros(6, dtype=np.float64)
        targets[posvel] = references[posvel]
        kps[self.arm_indices[posvel]] = np.asarray(self.spec.position_stiffness)[posvel]
        kds[self.arm_indices[posvel]] = np.asarray(self.spec.position_damping)[posvel]
        targets[mit] = commands["position"][mit]
        target_velocities[mit] = commands["velocity"][mit]
        kps[self.arm_indices[mit]] = commands["kp"][mit]
        kds[self.arm_indices[mit]] = commands["kd"][mit]
        feedforward[mit] = commands["torque_ff"][mit]
        kps[self.arm_indices[velocity]] = 0.0
        kds[self.arm_indices[velocity]] = self.motor_model.velocity_kp[velocity]
        target_velocities[velocity] = commands["velocity"][velocity]
        if not (
            np.array_equal(self.applied_kps, kps)
            and np.array_equal(self.applied_kds, kds)
        ):
            self.controller.set_gains(kps=kps, kds=kds, save_to_usd=False)
            self.applied_kps = kps.copy()
            self.applied_kds = kds.copy()
        self.latest_q[:] = targets
        if gripper is not None:
            self.latest_gripper = gripper
        with self.motor_state_lock:
            self.motor_effort[:] = feedforward
        self.robot.apply_action(
            ArticulationAction(
                joint_positions=self.arm_signs * targets,
                joint_velocities=self.arm_signs * target_velocities,
                joint_efforts=self.arm_signs * feedforward,
                joint_indices=self.arm_indices,
            )
        )
        if gripper is not None and self.gripper_indices.size:
            targets = gripper_joint_targets(gripper, self.spec.gripper_max, self.gripper_signs)
            self.robot.apply_action(
                ArticulationAction(
                    joint_positions=targets,
                    joint_indices=self.gripper_indices,
                )
            )

    def _apply_targets(self) -> None:
        self.latest_q[:] = np.clip(self.latest_q, self.arm_lower, self.arm_upper)
        gripper_targets = gripper_joint_targets(
            self.latest_gripper, self.spec.gripper_max, self.gripper_signs
        )
        if self.control_mode == "mirror":
            self.robot.set_joint_positions(
                self.arm_signs * self.latest_q, joint_indices=self.arm_indices
            )
            self.robot.set_joint_velocities(np.zeros(6), joint_indices=self.arm_indices)
            if self.gripper_indices.size:
                self.robot.set_joint_positions(gripper_targets, joint_indices=self.gripper_indices)
                self.robot.set_joint_velocities(
                    np.zeros(len(gripper_targets)), joint_indices=self.gripper_indices
                )
            return

        from isaacsim.core.utils.types import ArticulationAction

        targets = np.concatenate((self.arm_signs * self.latest_q, gripper_targets))
        self.robot.apply_action(
            ArticulationAction(joint_positions=targets, joint_indices=self.all_control_indices)
        )

    def _reply_state(self, request: StateRequest, source: tuple[str, int]) -> None:
        with self.motor_state_lock:
            measured_q = self.motor_q.copy()
            measured_qd = self.motor_dq.copy()
            measured_gripper = self.motor_gripper_rad * 0.02
        response = StateResponse(
            request_id=request.request_id,
            joint_positions=tuple(measured_q),
            joint_velocities=tuple(measured_qd),
            gripper_position=measured_gripper,
            simulation_time=float(self.world.current_time),
            last_command_sequence=max(self.last_sequence.values(), default=-1),
        )
        self.feedback_socket.sendto(
            encode_packet(response), (source[0], self.spec.feedback_port)
        )

    def _receive_latest(self) -> JointCommand | None:
        latest = None
        while True:
            try:
                raw, address = self.command_socket.recvfrom(65535)
            except BlockingIOError:
                return latest
            try:
                packet = decode_packet(raw)
                if isinstance(packet, StateRequest):
                    self._reply_state(packet, address)
                    continue
                if not isinstance(packet, JointCommand):
                    continue
                previous = self.last_sequence.get(packet.source, -1)
                if packet.sequence <= previous:
                    continue
                self.last_sequence[packet.source] = packet.sequence
                latest = packet
            except (ValueError, KeyError, TypeError, json.JSONDecodeError) as exc:
                print(f"[receiver] 丢弃非法数据包 {address}: {exc}")

    def run(self, max_frames: int | None = None) -> None:
        physics = self.spec.environment["physics"]
        physics_hz = float(physics["physics_hz"])
        render_hz = float(physics["render_hz"])
        period = 1.0 / physics_hz
        render_every = max(1, round(physics_hz / render_hz))
        real_time = bool(physics.get("real_time", True))
        frame = 0
        while RUNNING and self.app.is_running() and (max_frames is None or frame < max_frames):
            started = time.perf_counter()
            command = self._receive_latest()
            if command is not None:
                self.latest_q[:] = command.joint_positions
                if command.gripper_position is not None:
                    self.latest_gripper = command.gripper_position
            if self.motor_session_active:
                self._apply_motor_commands(period)
            else:
                self._apply_targets()
            self.world.step(render=(frame % render_every == 0))
            self._snapshot_motor_state()
            frame += 1
            delay = period - (time.perf_counter() - started)
            if real_time and delay > 0:
                time.sleep(delay)

    def close(self) -> None:
        self.motor_server.stop()
        self.command_socket.close()
        self.feedback_socket.close()
        if self.app is not None:
            self.app.close()


def main() -> None:
    parser = argparse.ArgumentParser(description="共享 Isaac Sim 机械臂接收端")
    parser.add_argument(
        "--product",
        choices=PRODUCT_IDS,
        default=DEFAULT_PRODUCT_ID,
        help=f"机械臂产品（默认 {DEFAULT_PRODUCT_ID}，Wit_Rebot_HT）",
    )
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--mode", choices=("physics", "mirror"))
    parser.add_argument("--max-frames", type=int)
    parser.add_argument("--motor-bridge-port", type=int)
    args = parser.parse_args()
    if args.max_frames is not None and args.max_frames < 1:
        parser.error("--max-frames 必须大于 0")
    signal.signal(signal.SIGINT, _stop)
    mirror = IsaacJointMirror(
        load_product(args.product),
        headless=args.headless,
        control_mode=args.mode,
        motor_bridge_port=args.motor_bridge_port,
    )
    try:
        mirror.setup()
        mirror.run(max_frames=args.max_frames)
    except BaseException:
        # SimulationApp's fast shutdown may terminate Kit before Python gets a
        # chance to render an uncaught traceback.  Emit it before close() so a
        # broken USD/configuration cannot look like a successful exit.
        traceback.print_exc()
        raise
    finally:
        mirror.close()


if __name__ == "__main__":
    main()

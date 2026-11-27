from __future__ import annotations

import argparse
import json
import signal
import socket
import time

import numpy as np

from .protocol import JointCommand, StateRequest, StateResponse, decode_packet, encode_packet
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
        self, spec: ProductSpec, headless: bool = False, control_mode: str | None = None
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
            from isaacsim import SimulationApp
        except ImportError as exc:
            raise RuntimeError("请使用 Isaac Sim 官方 python.sh 启动此模块") from exc

        self.app = SimulationApp({"headless": self.headless})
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
        add_reference_to_stage(str(self.spec.asset_path), self.spec.prim_path)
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
        self._apply_targets()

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
        measured_q = self.arm_signs * np.asarray(
            self.robot.get_joint_positions(joint_indices=self.arm_indices), dtype=np.float64
        )
        measured_qd = self.arm_signs * np.asarray(
            self.robot.get_joint_velocities(joint_indices=self.arm_indices), dtype=np.float64
        )
        measured_gripper = 0.0
        if self.gripper_indices.size:
            measured_fingers = np.asarray(
                self.robot.get_joint_positions(joint_indices=self.gripper_indices), dtype=np.float64
            )
            measured_gripper = logical_gripper_position(
                measured_fingers, self.spec.gripper_max, self.gripper_signs
            )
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
            self._apply_targets()
            self.world.step(render=(frame % render_every == 0))
            frame += 1
            delay = period - (time.perf_counter() - started)
            if real_time and delay > 0:
                time.sleep(delay)

    def close(self) -> None:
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
        help=f"机械臂电机版本（默认 {DEFAULT_PRODUCT_ID}，Panthera-HT电机）",
    )
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--mode", choices=("physics", "mirror"))
    parser.add_argument("--max-frames", type=int)
    args = parser.parse_args()
    if args.max_frames is not None and args.max_frames < 1:
        parser.error("--max-frames 必须大于 0")
    signal.signal(signal.SIGINT, _stop)
    mirror = IsaacJointMirror(
        load_product(args.product), headless=args.headless, control_mode=args.mode
    )
    try:
        mirror.setup()
        mirror.run(max_frames=args.max_frames)
    finally:
        mirror.close()


if __name__ == "__main__":
    main()

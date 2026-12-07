"""ROS 2/Gazebo endpoint for the low-level WIT simulator protocol."""

from __future__ import annotations

import threading
from typing import Any

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

from .motor_model import MotorModel
from .motor_server import MotorServer


class GazeboMotorBridge(Node):
    JOINTS = tuple(f"joint{i}" for i in range(1, 7))

    def __init__(self) -> None:
        super().__init__("wit_gazebo_motor_bridge")
        self.declare_parameter("host", "127.0.0.1")
        self.declare_parameter("port", 9766)
        self.declare_parameter("product_id", "wit_rebot_ht_v1")
        self.declare_parameter("control_rate_hz", 200.0)
        self.model = MotorModel()
        self.state_lock = threading.RLock()
        self.q = np.zeros(6, dtype=float)
        self.dq = np.zeros(6, dtype=float)
        self.effort = np.zeros(6, dtype=float)
        self.gripper_position = 0.0
        self.gripper_velocity = 0.0
        self.gripper_effort = 0.0
        self.state_ready = False
        self.server_started = False
        self.arm_publisher = self.create_publisher(
            Float64MultiArray, "/gazebo_backend/sim_motor_controller/commands", 10
        )
        self.gripper_publisher = self.create_publisher(
            Float64MultiArray, "/gazebo_backend/sim_gripper_controller/commands", 10
        )
        self.create_subscription(
            JointState, "/gazebo_backend/joint_states", self._joint_state, 20
        )
        self.control_rate_hz = float(self.get_parameter("control_rate_hz").value)
        self.create_timer(1.0 / self.control_rate_hz, self._control_tick)
        self.server = MotorServer(
            str(self.get_parameter("host").value),
            int(self.get_parameter("port").value),
            str(self.get_parameter("product_id").value),
            self._request,
        )
        self.get_logger().info("Waiting for the first complete Gazebo joint state")

    def _joint_state(self, message: JointState) -> None:
        lookup = {name: index for index, name in enumerate(message.name)}
        if any(name not in lookup for name in self.JOINTS):
            return
        with self.state_lock:
            self.q[:] = [message.position[lookup[name]] for name in self.JOINTS]
            self.dq[:] = [
                message.velocity[lookup[name]] if lookup[name] < len(message.velocity) else 0.0
                for name in self.JOINTS
            ]
            self.effort[:] = [
                message.effort[lookup[name]] if lookup[name] < len(message.effort) else 0.0
                for name in self.JOINTS
            ]
            if "L_finger_joint" in lookup:
                finger_index = lookup["L_finger_joint"]
                # Gazebo exposes one finger's linear opening coordinate in
                # metres.  Panthera J7 exposes the corresponding motor angle
                # (2 rad == 40 mm open).  Virtual work gives the matching
                # effort conversion tau = F * dq_finger / dq_motor = F*0.02.
                self.gripper_position = float(message.position[finger_index]) / 0.02
                self.gripper_velocity = (
                    float(message.velocity[finger_index]) / 0.02
                    if finger_index < len(message.velocity)
                    else 0.0
                )
                self.gripper_effort = (
                    float(message.effort[finger_index]) * 0.02
                    if finger_index < len(message.effort)
                    else 0.0
                )
            if not self.state_ready:
                self.model.set_startup_hold(self.q)
            self.state_ready = True
            if not self.server_started:
                self.server.start()
                self.server_started = True
                self.get_logger().info(
                    f"WIT_SIMULATOR/1 ready at tcp://{self.server.host}:{self.server.port}"
                )

    def _state(self) -> dict[str, Any]:
        with self.state_lock:
            return {
                "motor_ids": list(range(1, 8)),
                "positions": [*self.q.tolist(), self.gripper_position],
                "velocities": [*self.dq.tolist(), self.gripper_velocity],
                "efforts": [*self.effort.tolist(), self.gripper_effort],
                "statuses": self.model.statuses(),
                "simulation_time": self.get_clock().now().nanoseconds * 1e-9,
                "state_ready": self.state_ready,
            }

    def _request(self, request: dict[str, Any]) -> dict[str, Any]:
        command = request.get("command")
        if command == "motor_state":
            return self._state()
        if command == "motor_exchange":
            with self.state_lock:
                measured = np.concatenate((self.q, [self.gripper_position]))
            self.model.update(request.get("commands", []), measured)
            state = self._state()
            state["sequence"] = request.get("sequence")
            return state
        raise ValueError(f"unknown Gazebo command {command!r}")

    def _control_tick(self) -> None:
        with self.state_lock:
            if not self.state_ready:
                return
            q, dq = self.q.copy(), self.dq.copy()
        targets, gripper = self.model.position_step(q, 1.0 / self.control_rate_hz)
        arm = Float64MultiArray()
        arm.data = targets.tolist()
        self.arm_publisher.publish(arm)
        if gripper is not None:
            fingers = Float64MultiArray()
            fingers.data = [gripper]
            self.gripper_publisher.publish(fingers)

    def destroy_node(self) -> bool:
        if self.server_started:
            self.server.stop()
        return super().destroy_node()


def main() -> None:
    rclpy.init()
    node = GazeboMotorBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

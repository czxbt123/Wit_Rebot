#!/usr/bin/env python3
"""Publish mapped witd feedback without activating ros2_control hardware."""

from __future__ import annotations

import json
import math
import socket

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState


ARM_NAMES = [f"joint{index}" for index in range(1, 7)]
JOINT_NAMES = [*ARM_NAMES, "L_finger_joint"]
MOTOR_IDS = list(range(1, 8))
MAX_RESPONSE_BYTES = 1024 * 1024


def matches_runtime(hello: dict, expected: str) -> bool:
    # A reconnect must not feed MoveIt a pose from a different product or simulator.
    if (hello.get("ok") is not True or hello.get("service") != "witd"
            or hello.get("protocol") != "WIT_RPC/1" or hello.get("product") != "WIT_REBOT_HT_V1"
            or hello.get("read_only") is not False):
        return False
    backend = hello.get("backend")
    protocol = hello.get("motion_protocol")
    if expected == "hardware":
        return backend in ("high_torque", "panthera_ht") and protocol == "panthera_ht_sdk_serial"
    return (expected in ("mujoco", "isaac", "gazebo") and backend == expected
            and protocol == "wit_simulator_motor_bridge")


class WitdJointStatePublisher(Node):
    def __init__(self) -> None:
        super().__init__("witd_joint_state_publisher")
        self.declare_parameter("host", "127.0.0.1")
        self.declare_parameter("port", 8765)
        self.declare_parameter("runtime_backend", "hardware")
        self.declare_parameter("publish_rate_hz", 50.0)
        self.declare_parameter("gripper_scale", 0.02)

        self.host = str(self.get_parameter("host").value)
        self.port = int(self.get_parameter("port").value)
        self.runtime_backend = str(self.get_parameter("runtime_backend").value)
        rate = float(self.get_parameter("publish_rate_hz").value)
        self.gripper_scale = float(self.get_parameter("gripper_scale").value)
        if self.host not in ("127.0.0.1", "localhost"):
            raise ValueError("witd feedback publisher only permits loopback")
        if not 0 < self.port < 65536 or not 1.0 <= rate <= 200.0:
            raise ValueError("invalid witd endpoint or publish rate")
        if not math.isfinite(self.gripper_scale) or self.gripper_scale <= 0.0:
            raise ValueError("invalid gripper scale")

        self.publisher = self.create_publisher(JointState, "/joint_states", 10)
        self.connection: socket.socket | None = None
        self.receive_buffer = b""
        self.create_timer(1.0 / rate, self.poll)

    def close_connection(self) -> None:
        if self.connection is not None:
            try:
                self.connection.close()
            except OSError:
                pass
        self.connection = None
        self.receive_buffer = b""

    def request(self, command: str) -> dict:
        if command not in ("HELLO", "SNAPSHOT"):
            raise ValueError("read-only publisher rejected a non-monitoring command")
        if self.connection is None:
            self.connection = socket.create_connection((self.host, self.port), timeout=0.5)
            self.connection.settimeout(0.5)
        self.connection.sendall((command + "\n").encode("ascii"))
        while b"\n" not in self.receive_buffer:
            chunk = self.connection.recv(4096)
            if not chunk:
                raise ConnectionError("witd closed the feedback connection")
            self.receive_buffer += chunk
            if len(self.receive_buffer) > MAX_RESPONSE_BYTES:
                raise ValueError("witd response exceeds size limit")
        line, self.receive_buffer = self.receive_buffer.split(b"\n", 1)
        response = json.loads(line)
        if not response.get("ok"):
            raise RuntimeError(response.get("error") or "witd rejected feedback request")
        return response

    def poll(self) -> None:
        try:
            if self.connection is None:
                hello = self.request("HELLO")
                if not matches_runtime(hello, self.runtime_backend):
                    raise RuntimeError(f"expected HT {self.runtime_backend} witd, check HELLO")
            snapshot = self.request("SNAPSHOT")
            if snapshot.get("state") == "fault" or snapshot.get("fault"):
                raise RuntimeError(snapshot.get("fault") or "witd is not ready")
            motors = {int(item["motor_id"]): item for item in snapshot.get("motors", [])}
            if set(MOTOR_IDS) - motors.keys():
                raise RuntimeError("witd snapshot is missing J1-J7")
            selected = [motors[motor_id] for motor_id in MOTOR_IDS]
            if not all(item.get("online") for item in selected):
                raise RuntimeError("witd snapshot contains an offline joint")

            positions = [float(item["position"]) for item in selected]
            velocities = [float(item["velocity"]) for item in selected]
            efforts = [float(item["torque"]) for item in selected]
            if not all(math.isfinite(value) for value in positions + velocities + efforts):
                raise RuntimeError("witd snapshot contains a non-finite joint value")
            positions[-1] *= self.gripper_scale
            velocities[-1] *= self.gripper_scale

            message = JointState()
            message.header.stamp = self.get_clock().now().to_msg()
            message.name = JOINT_NAMES
            message.position = positions
            message.velocity = velocities
            message.effort = efforts
            self.publisher.publish(message)
        except Exception as error:  # noqa: BLE001
            self.get_logger().warn(
                f"read-only witd feedback unavailable: {error}",
                throttle_duration_sec=2.0,
            )
            self.close_connection()

    def destroy_node(self) -> bool:
        self.close_connection()
        return super().destroy_node()


def main() -> None:
    rclpy.init()
    node = WitdJointStatePublisher()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

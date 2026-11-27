from __future__ import annotations

import sys
import time
from copy import deepcopy

from moveit_msgs.msg import MoveItErrorCodes
from moveit_msgs.srv import GetPositionFK
import rclpy

from rebotarm_moveit_demos.cartesian_path_test import CartesianPathTest


class CartesianAxisControl(CartesianPathTest):
    """Translate the TCP along the base-frame X, Y, and Z axes."""

    def __init__(self) -> None:
        super().__init__("cartesian_axis_control")
        self.axis_origin = [float(value) for value in self._param("axis_origin")]
        if len(self.axis_origin) != 3:
            raise ValueError("axis_origin must contain exactly [x, y, z]")
        self.origin_from_start_pose = bool(self._param("origin_from_start_pose"))
        self.x_distance = self._positive_distance("x_distance")
        self.y_distance = self._positive_distance("y_distance")
        self.z_distance = self._positive_distance("z_distance")
        self.pause_seconds = max(0.0, float(self._param("pause_seconds")))

    def _positive_distance(self, name: str) -> float:
        value = float(self._param(name))
        if value <= 0.0:
            raise ValueError(f"{name} must be greater than zero")
        return value

    def run(self) -> bool:
        if not self._planner.wait_for_service(timeout_sec=30.0):
            self.node.get_logger().error(
                "MoveIt service /plan_kinematic_path is not available"
            )
            return False
        if not self.wait_for_ik_service():
            return False
        if not self.wait_for_execute_server():
            return False
        if not self._cartesian_path.wait_for_service(timeout_sec=30.0):
            self.node.get_logger().error(
                "MoveIt service /compute_cartesian_path is not available"
            )
            return False
        if self.origin_from_start_pose and not self._fk.wait_for_service(
            timeout_sec=30.0
        ):
            self.node.get_logger().error("MoveIt service /compute_fk is not available")
            return False

        current_joints = self._wrap_joints(self._current_joint_values())
        if not self._plan_to_joints("reset", current_joints, self.start_point):
            return False

        if self.origin_from_start_pose:
            origin_joints = self.current_joint_values(
                self.start_point,
                "configured start pose",
                log_current=False,
            )
            origin_pose = self._current_tcp_pose(origin_joints)
            if origin_pose is None:
                return False
            x = origin_pose.position.x
            y = origin_pose.position.y
            z = origin_pose.position.z
            self.node.get_logger().info(
                "using configured joint pose as Cartesian origin: "
                f"x={x:.3f}, y={y:.3f}, z={z:.3f} m"
            )
        else:
            origin_joints = self._corner_joint_target(
                self.axis_origin,
                self.start_point,
                "Cartesian axis origin",
                self.cartesian_yaw_offset,
            )
            if origin_joints is None:
                return False
            origin_joints = self._wrap_joints(origin_joints, self.start_point)
            if not self._plan_to_joints(
                "Cartesian axis origin",
                self.start_point,
                origin_joints,
            ):
                return False
            origin_pose = self._waypoint(
                self.axis_origin,
                self.cartesian_yaw_offset,
            )
            x, y, z = self.axis_origin
        motions = [
            ("+X forward", [x + self.x_distance, y, z]),
            ("-X backward", [x - self.x_distance, y, z]),
            ("X center", [x, y, z]),
            ("+Y left", [x, y + self.y_distance, z]),
            ("-Y right", [x, y - self.y_distance, z]),
            ("Y center", [x, y, z]),
            ("+Z up", [x, y, z + self.z_distance]),
            ("-Z down", [x, y, z - self.z_distance]),
            ("Z center", [x, y, z]),
        ]

        seed_values = origin_joints
        self.node.get_logger().info(
            "base-frame Cartesian motion: "
            "+X=forward, -X=backward, +Y=left, -Y=right, +Z=up, -Z=down"
        )
        for label, position in motions:
            start_values = self.current_joint_values(
                seed_values,
                label,
                log_current=False,
            )
            target = deepcopy(origin_pose)
            target.position.x = position[0]
            target.position.y = position[1]
            target.position.z = position[2]
            solution = self._compute_cartesian_path(
                start_values,
                [target],
                label=label,
            )
            if solution is None:
                return False
            self.node.get_logger().info(
                f"execute {label}: "
                f"x={position[0]:.3f}, y={position[1]:.3f}, z={position[2]:.3f} m"
            )
            if not self.execute_trajectory(solution, self.result_timeout):
                return False
            if self.validate_final_pose and not self._validate_final_pose(target):
                return False
            seed_values = self.current_joint_values(
                start_values,
                label,
                log_current=False,
            )
            if self.pause_seconds > 0.0:
                time.sleep(self.pause_seconds)

        self.node.get_logger().info("Cartesian X/Y/Z axis control test passed")
        return True

    def _current_tcp_pose(self, joint_values):
        request = GetPositionFK.Request()
        request.header.stamp = self.node.get_clock().now().to_msg()
        request.header.frame_id = self.frame_id
        request.fk_link_names = [self.tcp_link_name]
        request.robot_state = self._joint_state(joint_values, is_diff=False)

        future = self._fk.call_async(request)
        if not self.wait(future, 10.0):
            self.node.get_logger().error("FK for configured start pose timed out")
            return None
        response = future.result()
        if (
            response is None
            or response.error_code.val != MoveItErrorCodes.SUCCESS
            or not response.pose_stamped
        ):
            code = response.error_code.val if response is not None else "empty"
            self.node.get_logger().error(
                f"FK for configured start pose failed: {code}"
            )
            return None
        return response.pose_stamped[0].pose


def main() -> None:
    rclpy.init()
    demo = CartesianAxisControl()
    try:
        ok = demo.run()
    except Exception as exc:
        demo.node.get_logger().error(str(exc))
        ok = False
    finally:
        demo.node.destroy_node()
        rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()

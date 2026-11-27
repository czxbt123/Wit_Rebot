from __future__ import annotations

import math
import sys
import time
from copy import deepcopy

from moveit_msgs.msg import MoveItErrorCodes
from moveit_msgs.srv import GetPositionFK
import rclpy
from tf_transformations import quaternion_about_axis, quaternion_multiply

from rebotarm_moveit_demos.cartesian_path_test import CartesianPathTest


class CartesianOrientationControl(CartesianPathTest):
    """Rotate the TCP orientation while holding its base-frame position fixed."""

    def __init__(self) -> None:
        super().__init__("cartesian_orientation_control")
        self.approach_angle = self._positive_angle("approach_angle_deg")
        # Keep pitch_angle_deg as the backward-compatible head-down parameter.
        self.pitch_down_angle = self._positive_angle("pitch_angle_deg")
        self.pitch_up_angle = self._positive_angle("pitch_up_angle_deg")
        self.vertical_yaw_angle = self._positive_angle("vertical_yaw_angle_deg")
        self.orientation_step = self._positive_angle("orientation_step_deg")
        self.pitch_down_sign = float(self._param("pitch_down_sign"))
        if self.pitch_down_sign not in (-1.0, 1.0):
            raise ValueError("pitch_down_sign must be either 1.0 or -1.0")
        self.pause_seconds = max(0.0, float(self._param("pause_seconds")))

    def _positive_angle(self, name: str) -> float:
        value_deg = float(self._param(name))
        if value_deg <= 0.0:
            raise ValueError(f"{name} must be greater than zero")
        return math.radians(value_deg)

    def run(self) -> bool:
        if not self._planner.wait_for_service(timeout_sec=30.0):
            self.node.get_logger().error(
                "MoveIt service /plan_kinematic_path is not available"
            )
            return False
        if not self.wait_for_execute_server():
            return False
        if not self._cartesian_path.wait_for_service(timeout_sec=30.0):
            self.node.get_logger().error(
                "MoveIt service /compute_cartesian_path is not available"
            )
            return False
        if not self._fk.wait_for_service(timeout_sec=30.0):
            self.node.get_logger().error("MoveIt service /compute_fk is not available")
            return False

        current_joints = self._wrap_joints(self._current_joint_values())
        if not self._plan_to_joints("configured orientation start", current_joints, self.start_point):
            return False

        seed_values = self.current_joint_values(
            self.start_point,
            "configured orientation start",
            log_current=False,
        )
        origin_pose = self._current_tcp_pose(seed_values)
        if origin_pose is None:
            return False
        self.node.get_logger().info(
            "holding Cartesian position: "
            f"x={origin_pose.position.x:.3f}, "
            f"y={origin_pose.position.y:.3f}, "
            f"z={origin_pose.position.z:.3f} m"
        )

        pitch_down = self.pitch_down_sign * self.pitch_down_angle
        pitch_up = -self.pitch_down_sign * self.pitch_up_angle
        motions = [
            ("approach-axis positive", "local_z", 0.0, self.approach_angle),
            (
                "approach-axis negative",
                "local_z",
                self.approach_angle,
                -self.approach_angle,
            ),
            ("approach-axis center", "local_z", -self.approach_angle, 0.0),
            ("head down", "local_y", 0.0, pitch_down),
            ("head-down center", "local_y", pitch_down, 0.0),
            ("head up", "local_y", 0.0, pitch_up),
            ("head-up center", "local_y", pitch_up, 0.0),
            ("vertical-axis positive", "base_z", 0.0, self.vertical_yaw_angle),
            (
                "vertical-axis negative",
                "base_z",
                self.vertical_yaw_angle,
                -self.vertical_yaw_angle,
            ),
            ("vertical-axis center", "base_z", -self.vertical_yaw_angle, 0.0),
        ]

        for label, mode, start_angle, target_angle in motions:
            start_values = self.current_joint_values(
                seed_values,
                label,
                log_current=False,
            )
            waypoints = self._orientation_waypoints(
                origin_pose,
                mode,
                start_angle,
                target_angle,
            )
            solution = self._compute_cartesian_path(
                start_values,
                waypoints,
                label=label,
            )
            if solution is None:
                return False
            self.node.get_logger().info(
                f"execute {label}: target={math.degrees(target_angle):.1f} deg"
            )
            if not self.execute_trajectory(solution, self.result_timeout):
                return False
            if self.validate_final_pose and not self._validate_final_pose(waypoints[-1]):
                return False
            seed_values = self.current_joint_values(
                start_values,
                label,
                log_current=False,
            )
            if self.pause_seconds > 0.0:
                time.sleep(self.pause_seconds)

        self.node.get_logger().info(
            "Fixed-position Cartesian orientation control test passed"
        )
        return True

    def _orientation_waypoints(
        self,
        origin_pose,
        mode: str,
        start_angle: float,
        target_angle: float,
    ):
        angle_range = target_angle - start_angle
        step_count = max(1, math.ceil(abs(angle_range) / self.orientation_step))
        return [
            self._orientation_pose(
                origin_pose,
                mode,
                start_angle + angle_range * index / step_count,
            )
            for index in range(1, step_count + 1)
        ]

    @staticmethod
    def _orientation_pose(origin_pose, mode: str, angle: float):
        target = deepcopy(origin_pose)
        origin_q = [
            origin_pose.orientation.x,
            origin_pose.orientation.y,
            origin_pose.orientation.z,
            origin_pose.orientation.w,
        ]
        if mode == "local_z":
            delta_q = quaternion_about_axis(angle, (0.0, 0.0, 1.0))
            target_q = quaternion_multiply(origin_q, delta_q)
        elif mode == "local_y":
            delta_q = quaternion_about_axis(angle, (0.0, 1.0, 0.0))
            target_q = quaternion_multiply(origin_q, delta_q)
        elif mode == "base_z":
            delta_q = quaternion_about_axis(angle, (0.0, 0.0, 1.0))
            target_q = quaternion_multiply(delta_q, origin_q)
        else:
            raise ValueError(f"unsupported orientation mode: {mode}")

        norm = math.sqrt(sum(value * value for value in target_q))
        target.orientation.x = target_q[0] / norm
        target.orientation.y = target_q[1] / norm
        target.orientation.z = target_q[2] / norm
        target.orientation.w = target_q[3] / norm
        return target

    def _current_tcp_pose(self, joint_values):
        request = GetPositionFK.Request()
        request.header.stamp = self.node.get_clock().now().to_msg()
        request.header.frame_id = self.frame_id
        request.fk_link_names = [self.tcp_link_name]
        request.robot_state = self._joint_state(joint_values, is_diff=False)

        future = self._fk.call_async(request)
        if not self.wait(future, 10.0):
            self.node.get_logger().error("FK for orientation start pose timed out")
            return None
        response = future.result()
        if (
            response is None
            or response.error_code.val != MoveItErrorCodes.SUCCESS
            or not response.pose_stamped
        ):
            code = response.error_code.val if response is not None else "empty"
            self.node.get_logger().error(f"FK for orientation start pose failed: {code}")
            return None
        return response.pose_stamped[0].pose


def main() -> None:
    rclpy.init()
    demo = CartesianOrientationControl()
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

from __future__ import annotations

import math
import sys

from geometry_msgs.msg import Pose
from moveit_msgs.msg import MoveItErrorCodes
from moveit_msgs.srv import GetCartesianPath, GetPositionFK
import rclpy

from rebotarm_moveit_demos.draw_square import DrawSquare


class CartesianPathTest(DrawSquare):
    """Execute and verify a closed Cartesian rectangle with MoveIt."""

    def __init__(self, node_name: str = "cartesian_path_test") -> None:
        super().__init__(node_name)
        self._cartesian_path = self.node.create_client(
            GetCartesianPath,
            "/compute_cartesian_path",
        )
        self._fk = self.node.create_client(GetPositionFK, "/compute_fk")
        self.max_step = float(self._param("max_step"))
        self.jump_threshold = float(self._param("jump_threshold"))
        self.prismatic_jump_threshold = float(
            self._param("prismatic_jump_threshold")
        )
        self.revolute_jump_threshold = float(self._param("revolute_jump_threshold"))
        self.minimum_fraction = float(self._param("minimum_fraction"))
        self.cartesian_service_timeout = float(
            self._param("cartesian_service_timeout")
        )
        self.cartesian_yaw_offset = float(self._param("cartesian_yaw_offset"))
        self.validate_final_pose = bool(self._param("validate_final_pose"))
        self.max_position_error = float(self._param("max_position_error"))
        self.max_orientation_error_deg = float(
            self._param("max_orientation_error_deg")
        )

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

        current_joints = self._wrap_joints(self._current_joint_values())
        if not self._plan_to_joints("reset", current_joints, self.start_point):
            return False

        points = self._rectangle_points()
        first_corner = self._corner_joint_target(
            points[0],
            self.start_point,
            "corner 1",
            self.cartesian_yaw_offset,
        )
        if first_corner is None:
            return False
        first_corner = self._wrap_joints(first_corner, self.start_point)
        if not self._plan_to_joints(
            "corner 1",
            self.start_point,
            first_corner,
        ):
            return False

        start_values = self.current_joint_values(
            first_corner,
            "corner 1",
            log_current=True,
        )
        waypoints = [
            self._waypoint(point, self.cartesian_yaw_offset)
            for point in points[1:] + [points[0]]
        ]
        solution = self._compute_cartesian_path(start_values, waypoints)
        if solution is None:
            return False
        if not self.execute_trajectory(solution, self.result_timeout):
            return False

        if self.validate_final_pose and not self._validate_final_pose(waypoints[-1]):
            return False

        self.node.get_logger().info("Cartesian rectangle test passed")
        return True

    def _compute_cartesian_path(self, start_values, waypoints, label="rectangle"):
        request = GetCartesianPath.Request()
        request.header.stamp = self.node.get_clock().now().to_msg()
        request.header.frame_id = self.frame_id
        request.start_state = self._joint_state(start_values, is_diff=False)
        request.group_name = self.group_name
        request.link_name = self.tcp_link_name
        request.waypoints = waypoints
        request.max_step = self.max_step
        request.jump_threshold = self.jump_threshold
        request.prismatic_jump_threshold = self.prismatic_jump_threshold
        request.revolute_jump_threshold = self.revolute_jump_threshold
        request.avoid_collisions = self.avoid_collisions
        request.max_velocity_scaling_factor = float(self._param("velocity_scaling"))
        request.max_acceleration_scaling_factor = float(
            self._param("acceleration_scaling")
        )

        self.node.get_logger().info(
            f"compute Cartesian {label}: "
            f"waypoints={len(waypoints)}, max_step={self.max_step:.4f} m"
        )
        future = self._cartesian_path.call_async(request)
        if not self.wait(future, self.cartesian_service_timeout):
            self.node.get_logger().error("Cartesian path service timed out")
            return None

        response = future.result()
        if response is None:
            self.node.get_logger().error("Cartesian path service returned no response")
            return None
        if response.error_code.val != MoveItErrorCodes.SUCCESS:
            self.node.get_logger().error(
                "Cartesian path failed with code "
                f"{response.error_code.val}: "
                f"{getattr(response.error_code, 'message', '')}"
            )
            return None

        self.node.get_logger().info(
            f"Cartesian path fraction={response.fraction:.4f}"
        )
        if response.fraction < self.minimum_fraction:
            self.node.get_logger().error(
                f"Cartesian path fraction {response.fraction:.4f} is below "
                f"minimum {self.minimum_fraction:.4f}; trajectory will not execute"
            )
            return None
        if not response.solution.joint_trajectory.points:
            self.node.get_logger().error("Cartesian path returned an empty trajectory")
            return None
        return response.solution

    def _validate_final_pose(self, target: Pose) -> bool:
        if not self._fk.wait_for_service(timeout_sec=10.0):
            self.node.get_logger().error("MoveIt service /compute_fk is not available")
            return False

        final_joints = self.current_joint_values(
            self.start_point,
            "start_point",
            log_current=False,
        )
        request = GetPositionFK.Request()
        request.header.stamp = self.node.get_clock().now().to_msg()
        request.header.frame_id = self.frame_id
        request.fk_link_names = [self.tcp_link_name]
        request.robot_state = self._joint_state(final_joints, is_diff=False)

        future = self._fk.call_async(request)
        if not self.wait(future, 10.0):
            self.node.get_logger().error("Final FK validation timed out")
            return False
        response = future.result()
        if (
            response is None
            or response.error_code.val != MoveItErrorCodes.SUCCESS
            or not response.pose_stamped
        ):
            code = response.error_code.val if response is not None else "empty"
            self.node.get_logger().error(f"Final FK validation failed: {code}")
            return False

        actual = response.pose_stamped[0].pose
        position_error = math.sqrt(
            (actual.position.x - target.position.x) ** 2
            + (actual.position.y - target.position.y) ** 2
            + (actual.position.z - target.position.z) ** 2
        )
        dot = abs(
            actual.orientation.x * target.orientation.x
            + actual.orientation.y * target.orientation.y
            + actual.orientation.z * target.orientation.z
            + actual.orientation.w * target.orientation.w
        )
        orientation_error_deg = math.degrees(2.0 * math.acos(min(1.0, dot)))
        self.node.get_logger().info(
            "final Cartesian error: "
            f"position={position_error * 1000.0:.3f} mm, "
            f"orientation={orientation_error_deg:.3f} deg"
        )

        passed = True
        if position_error > self.max_position_error:
            self.node.get_logger().error(
                f"position error exceeds {self.max_position_error * 1000.0:.3f} mm"
            )
            passed = False
        if orientation_error_deg > self.max_orientation_error_deg:
            self.node.get_logger().error(
                "orientation error exceeds "
                f"{self.max_orientation_error_deg:.3f} deg"
            )
            passed = False
        return passed


def main() -> None:
    rclpy.init()
    demo = CartesianPathTest()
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

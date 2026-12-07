"""Plan a Panthera grasp with MoveIt services. The ROS process only plans."""

import argparse
import json
import math
from pathlib import Path
from xml.etree import ElementTree

import rclpy
from geometry_msgs.msg import Pose
from rcl_interfaces.srv import GetParameters
from moveit_msgs.msg import Constraints, DisplayTrajectory, JointConstraint, MoveItErrorCodes, PlanningSceneComponents, RobotState
from moveit_msgs.srv import GetCartesianPath, GetMotionPlan, GetPlanningScene
from rclpy.qos import DurabilityPolicy, QoSProfile
from scipy.spatial.transform import Rotation


JOINTS = [f"joint{i}" for i in range(1, 7)]


def call(node, service, name, request):
    client = node.create_client(service, name)
    try:
        if not client.wait_for_service(timeout_sec=5):
            raise RuntimeError(f"{name} 不可用，请先启动 Wit_Rebot_HT MoveIt")
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=12)
        if not future.done() or future.result() is None:
            raise RuntimeError(f"{name} 没有返回结果")
        return future.result()
    finally:
        node.destroy_client(client)


def state(joints, opening):
    result = RobotState()
    result.joint_state.name = JOINTS + ["L_finger_joint"]
    result.joint_state.position = [*joints, opening]
    return result


def joint_plan(node, start, goal):
    request = GetMotionPlan.Request()
    motion = request.motion_plan_request
    motion.start_state = start
    motion.group_name = "arm"
    motion.pipeline_id = "ompl"
    motion.num_planning_attempts = 2
    motion.allowed_planning_time = 3.0
    motion.max_velocity_scaling_factor = 0.25
    motion.max_acceleration_scaling_factor = 0.25
    constraints = Constraints()
    for name, position in zip(JOINTS, goal, strict=True):
        constraints.joint_constraints.append(JointConstraint(
            joint_name=name, position=position, tolerance_above=1e-5,
            tolerance_below=1e-5, weight=1.0))
    motion.goal_constraints = [constraints]
    plan = call(node, GetMotionPlan, "/plan_kinematic_path", request).motion_plan_response
    if plan.error_code.val != MoveItErrorCodes.SUCCESS:
        raise RuntimeError(f"MoveIt 预抓取路径规划失败 ({plan.error_code.val})")
    return plan.trajectory


def linear_plan(node, start, target, label):
    request = GetCartesianPath.Request()
    request.header.frame_id = "base_link"
    request.start_state = start
    request.group_name = "arm"
    request.link_name = "tcp_link"
    request.avoid_collisions = True
    request.max_step = 0.005
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = [row[3] for row in target[:3]]
    quaternion = Rotation.from_matrix([row[:3] for row in target[:3]]).as_quat()
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = quaternion
    request.waypoints = [pose]
    result = call(node, GetCartesianPath, "/compute_cartesian_path", request)
    if result.error_code.val != MoveItErrorCodes.SUCCESS or not math.isclose(result.fraction, 1.0, abs_tol=1e-6):
        raise RuntimeError(f"MoveIt {label} 直线路径不完整 ({result.fraction:.1%}, {result.error_code.val})")
    return result.solution


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("plan", type=Path, nargs="?")
    parser.add_argument("output", type=Path, nargs="?")
    parser.add_argument("--check-hardware-owner", action="store_true")
    args = parser.parse_args()
    rclpy.init(args=[])
    node = rclpy.create_node("wit_banana_planner")
    try:
        query = GetPlanningScene.Request()
        query.components.components = PlanningSceneComponents.SCENE_SETTINGS
        scene = call(node, GetPlanningScene, "/get_planning_scene", query).scene
        if scene.robot_model_name != "wit_rebot_ht_description":
            raise RuntimeError(f"MoveIt 模型不匹配：{scene.robot_model_name}")
        if args.check_hardware_owner:
            params = call(node, GetParameters, "/move_group/get_parameters",
                          GetParameters.Request(names=["robot_description"]))
            robot = ElementTree.fromstring(params.values[0].string_value)
            if any("wit_runtime_ros2_control" in (item.text or "")
                   for item in robot.findall("ros2_control/hardware/plugin")):
                raise RuntimeError("实机桥接正在持有电机，请结束 runtime，使用 run.py moveit 提供规划服务")
        if args.plan is None:
            return
        plan = json.loads(args.plan.read_text())
        if not plan.get("planning_success"):
            raise ValueError("抓取计划未通过 Pinocchio/碰撞预检，不能交给 MoveIt")
        # Match the Panthera model's prismatic finger travel (0..40 mm per finger).
        opening = plan["gripper_preopen_width_visualization_m"] / 2
        if not 0 <= opening <= 0.04:
            raise ValueError("预张开宽度超出 MoveIt 夹爪模型范围")
        observation = plan["current_arm_joints_rad"]
        current = observation
        preview = DisplayTrajectory(model_id=scene.robot_model_name, trajectory_start=state(current, opening))
        paths = {}
        joint_space_names = {"pregrasp", "place_transport", "place_approach"}
        for target in plan["waypoints"]:
            name = target["name"]
            goal = target["arm_joints_rad"]
            # place_transport currently equals the reviewed lift pose.  Keep a
            # named zero-length route without asking OMPL to plan an identical
            # start and goal; the executor still validates the endpoint.
            if max(abs(a - b) for a, b in zip(current, goal, strict=True)) < 1e-8:
                paths[name] = [current, goal]
                current = goal
                continue
            start = state(current, opening)
            trajectory = (joint_plan(node, start, goal) if name in joint_space_names
                          else linear_plan(node, start, target["base_from_tcp"], name))
            msg = trajectory.joint_trajectory
            indices = [msg.joint_names.index(j) for j in JOINTS]
            path = [[point.positions[i] for i in indices] for point in msg.points]
            if not path or not all(math.isfinite(v) for row in path for v in row):
                raise ValueError(f"{name}: MoveIt returned an invalid joint path")
            if max(abs(a - b) for a, b in zip(current, path[0])) > 0.002:
                raise ValueError(f"{name}: MoveIt changed the requested start state")
            if len(path) == 1:
                # OMPL may collapse an effectively zero-length segment (the
                # reviewed place_transport currently equals lift) to one
                # state.  Preserve an explicit start/end pair for the shared
                # route validator and collision sweep.
                if max(abs(a - b) for a, b in zip(goal, path[0], strict=True)) > 0.002:
                    raise ValueError(f"{name}: one-point MoveIt path does not reach its goal")
                path = [list(current), list(goal)]
            paths[name] = path
            preview.trajectory.append(trajectory)
            current = path[-1]
        if "place_retreat" in paths:
            # A placement cycle ends at the high box retreat.  Return through
            # a collision-aware free-space MoveIt route to the exact camera
            # observation pose instead of a direct joint interpolation.
            trajectory = joint_plan(node, state(current, opening), observation)
            msg = trajectory.joint_trajectory
            indices = [msg.joint_names.index(j) for j in JOINTS]
            path = [[point.positions[i] for i in indices] for point in msg.points]
            if not path or not all(math.isfinite(v) for row in path for v in row):
                raise ValueError("observation_return: MoveIt returned an invalid joint path")
            if max(abs(a - b) for a, b in zip(current, path[0], strict=True)) > 0.002:
                raise ValueError("observation_return: MoveIt changed the requested start state")
            if max(abs(a - b) for a, b in zip(observation, path[-1], strict=True)) > 0.01:
                raise ValueError("observation_return: MoveIt endpoint differs from the camera pose")
            paths["observation_return"] = path
            preview.trajectory.append(trajectory)
        pub = node.create_publisher(DisplayTrajectory, "/display_planned_path",
                                    QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        pub.publish(preview)
        rclpy.spin_once(node, timeout_sec=0.25)
        args.output.write_text(json.dumps(paths, allow_nan=False) + "\n")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    try:
        main()
    except (RuntimeError, ValueError, OSError) as error:
        raise SystemExit(str(error))

#!/usr/bin/env python3
"""Persistent ROS 2 bridge for the WIT Web connection panel.

The bridge only talks to standard ROS/MoveIt interfaces.  It never opens the
vendor SDK, CAN, serial, or the witd RPC socket.
"""

from __future__ import annotations

import json
import math
import queue
import signal
import sys
import threading
import time
from xml.etree import ElementTree

try:
    from .joint_mapping import map_named_joint_positions
    from .motion_timing import cubic_segment_duration
    from .ros_description import find_runtime_component, parse_robot_description
except ImportError:  # Executed directly by the Web backend.
    from joint_mapping import map_named_joint_positions
    from motion_timing import cubic_segment_duration
    from ros_description import find_runtime_component, parse_robot_description

import rclpy
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTrajectoryControllerState
from controller_manager_msgs.srv import (
    ListControllers,
    ListHardwareComponents,
    SetHardwareComponentState,
    SwitchController,
)
from lifecycle_msgs.msg import State
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from gripper_contact import grasp_diagnostic_payload


JOINTS = [f"joint{index}" for index in range(1, 7)]
GRIPPER_NAMES = ("gripper", "L_finger_joint")
FEEDBACK_TIMEOUT = 1.0
# /joint_states is nominally 50 Hz.  A threshold equal to its 20 ms period
# aliases with scheduler jitter and occasionally drops every other sample.
PUBLISH_INTERVAL = 0.015
JOINT_TOLERANCE = 0.001
HOME_TOLERANCE = 0.025
MOTION_CONTROLLERS = ("arm_controller", "gripper_controller")
# The active runtime ros2_control xacro clamps all six motor commands to
# 0.5 rad/s.  A FollowJointTrajectory spline must be timed against that real
# hardware limit, not MoveIt's looser model limit, or path error grows until
# the controller's 0.2 rad safety tolerance aborts the goal.
# A rolling point is deliberately given a little more than two browser update
# periods so a replacement trajectory can arrive before the previous one ends.
ARM_MAX_VELOCITY = (0.5,) * 6
GRIPPER_MAX_VELOCITY = 0.020  # m/s; J7 1.0 rad/s through the 0.02 m/rad mapping.
FOLLOW_MIN_HORIZON = 0.12

output_lock = threading.Lock()


def publish(**event):
    with output_lock:
        print(json.dumps({"ros": event}, allow_nan=False, ensure_ascii=False), flush=True)


class WebRosControl(Node):
    def __init__(self):
        super().__init__("wit_web_ros_control")
        self.measured = None
        self.target = None
        self.gripper_measured = None
        self.gripper_velocity = None
        self.gripper_effort = None
        self.gripper_target = None
        self.last_feedback = 0.0
        self.last_publish = 0.0
        self.feedback_sequence = 0
        self.feedback_timed_out = False
        self.limits = None
        self.executing = False
        self.follow_active = False
        self.last_error = None
        self.goal_handle = None
        self.stop_requested = threading.Event()
        self.shutdown_requested = threading.Event()
        self.motion_lock = threading.Lock()
        self.operation_lock = threading.Lock()
        self.hardware_ready = False
        self.hardware_recoverable = False
        self.motors_enabled = False
        self.controllers_active = False
        self.hardware_state = "unknown"
        self.runtime_component_name = None
        self.safe_home = None
        self.last_component_refresh = 0.0
        self.component_refresh_pending = False

        self.planner = ActionClient(self, MoveGroup, "/move_action")
        self.trajectory_executor = ActionClient(self, ExecuteTrajectory, "/execute_trajectory")
        self.arm_trajectory = ActionClient(
            self, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory"
        )
        self.gripper_trajectory = ActionClient(
            self, FollowJointTrajectory, "/gripper_controller/follow_joint_trajectory"
        )
        self.stop_execution = self.create_publisher(
            String, "/trajectory_execution_event", 1
        )
        self.arm_stream = self.create_publisher(
            JointTrajectory, "/arm_controller/joint_trajectory", 1
        )
        self.gripper_stream = self.create_publisher(
            JointTrajectory, "/gripper_controller/joint_trajectory", 1
        )
        self.list_hardware = self.create_client(
            ListHardwareComponents, "/controller_manager/list_hardware_components"
        )
        self.set_hardware_state = self.create_client(
            SetHardwareComponentState,
            "/controller_manager/set_hardware_component_state",
        )
        self.list_controllers = self.create_client(
            ListControllers, "/controller_manager/list_controllers"
        )
        self.switch_controllers = self.create_client(
            SwitchController, "/controller_manager/switch_controller"
        )
        self.create_subscription(
            JointState, "/joint_states", self.on_joint_state, qos_profile_sensor_data
        )
        self.create_subscription(
            JointTrajectoryControllerState,
            "/arm_controller/controller_state",
            self.on_arm_controller_state,
            10,
        )
        self.create_subscription(
            JointTrajectoryControllerState,
            "/gripper_controller/controller_state",
            self.on_gripper_controller_state,
            10,
        )
        description_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(
            String, "/robot_description", self.on_robot_description, description_qos
        )
        self.create_subscription(
            String,
            "/robot_description_semantic",
            self.on_robot_description_semantic,
            description_qos,
        )
        self.create_timer(0.2, self.on_timer)
        publish(
            event="ready",
            connected=True,
            ros_session=True,
            hardware_ready=False,
            hardware_recoverable=False,
            motors_enabled=False,
            control_ready=False,
            feedback_source="/joint_states",
            target_source="/arm_controller/controller_state",
            gripper_target_source="/gripper_controller/controller_state",
        )

    def on_robot_description_semantic(self, message):
        try:
            robot = ElementTree.fromstring(message.data)
            state = robot.find("./group_state[@name='home'][@group='arm']")
            if state is None:
                raise ValueError("SRDF 未配置 arm/home 安全零位")
            values = {
                joint.get("name"): float(joint.get("value"))
                for joint in state.findall("joint")
                if joint.get("name") and joint.get("value") is not None
            }
            if any(name not in values or not math.isfinite(values[name]) for name in JOINTS):
                raise ValueError("SRDF arm/home 未完整配置 joint1～joint6")
            self.safe_home = [values[name] for name in JOINTS]
            publish(
                event="status",
                safe_home_configured=True,
                safe_home_positions=self.safe_home,
            )
        except Exception as exc:  # noqa: BLE001
            self.safe_home = None
            publish(
                event="status",
                safe_home_configured=False,
                safe_home_positions=None,
                error=str(exc),
            )

    def on_robot_description(self, message):
        try:
            limits, component_name, endpoint = parse_robot_description(message.data, [*JOINTS, "L_finger_joint"])
            self.set_runtime_component_name(component_name)
            self.limits = limits
            publish(event="status", witd_endpoint=endpoint, joint_limits={
                name: [lower, upper] for name, (lower, upper) in limits.items()
            })
        except Exception as exc:  # noqa: BLE001
            self.limits = None
            self.set_runtime_component_name(None)
            publish(event="error", witd_endpoint=None, error=str(exc))

    def set_runtime_component_name(self, name):
        if name == self.runtime_component_name:
            return
        self.runtime_component_name = name
        self.hardware_ready = False
        self.hardware_recoverable = False
        self.motors_enabled = False
        self.hardware_state = "unknown"

    def on_joint_state(self, message):
        positions = map_named_joint_positions(message.name, message.position, JOINTS)
        if positions is None:
            return
        values = dict(zip(message.name, message.position))
        gripper = next(
            (float(values[name]) for name in GRIPPER_NAMES
             if name in values and math.isfinite(values[name])),
            None,
        )
        self.measured = positions
        self.gripper_measured = gripper
        gripper_index = next(
            (message.name.index(name) for name in GRIPPER_NAMES if name in message.name),
            None,
        )
        self.gripper_velocity = (
            float(message.velocity[gripper_index])
            if gripper_index is not None and gripper_index < len(message.velocity)
            and math.isfinite(message.velocity[gripper_index]) else None
        )
        self.gripper_effort = (
            float(message.effort[gripper_index])
            if gripper_index is not None and gripper_index < len(message.effort)
            and math.isfinite(message.effort[gripper_index]) else None
        )
        self.feedback_sequence += 1
        self.last_feedback = time.monotonic()
        self.feedback_timed_out = False
        if self.last_feedback - self.last_publish >= PUBLISH_INTERVAL:
            self.publish_feedback()

    def on_arm_controller_state(self, message):
        positions = map_named_joint_positions(
            message.joint_names, message.reference.positions, JOINTS
        )
        if positions is not None:
            self.target = positions

    def on_gripper_controller_state(self, message):
        positions = map_named_joint_positions(
            message.joint_names, message.reference.positions, ["L_finger_joint"]
        )
        if positions is not None:
            self.gripper_target = positions[0]

    def interfaces_ready(self):
        return (
            self.hardware_ready
            and self.motors_enabled
            and self.controllers_active
            and self.limits is not None
            and self.planner.server_is_ready()
            and self.trajectory_executor.server_is_ready()
            and self.arm_trajectory.server_is_ready()
            and self.gripper_trajectory.server_is_ready()
        )

    def publish_feedback(self):
        self.last_publish = time.monotonic()
        publish(
            event="feedback",
            state="error" if self.last_error else "executing" if self.executing else (
                "control_ready" if self.interfaces_ready() else "connected"
            ),
            connected=True,
            ros_session=True,
            hardware_ready=self.hardware_ready,
            hardware_recoverable=self.hardware_recoverable,
            motors_enabled=self.motors_enabled,
            hardware_state=self.hardware_state,
            safe_home_configured=self.safe_home is not None,
            safe_home_positions=self.safe_home,
            feedback_valid=True,
            feedback_sequence=self.feedback_sequence,
            control_ready=self.interfaces_ready(),
            executing=self.executing,
            measured_positions=self.measured,
            target_positions=self.target,
            gripper_measured=self.gripper_measured,
            gripper_velocity=self.gripper_velocity,
            gripper_effort=self.gripper_effort,
            gripper_target=self.gripper_target,
            error=self.last_error,
        )

    def on_timer(self):
        now = time.monotonic()
        if now - self.last_component_refresh >= 0.5 and not self.component_refresh_pending:
            self.request_component_refresh()
        if self.last_feedback and time.monotonic() - self.last_feedback > FEEDBACK_TIMEOUT:
            if not self.feedback_timed_out:
                self.feedback_timed_out = True
                self.stop()
                publish(
                    event="status",
                    state="feedback_timeout",
                    feedback_valid=False,
                    control_ready=False,
                    control_allowed=False,
                    executing=False,
                    error="/joint_states 反馈超时，已禁止控制",
                )
        elif self.measured is not None:
            self.publish_feedback()

    def request_component_refresh(self):
        if not self.list_hardware.service_is_ready() or not self.list_controllers.service_is_ready():
            return
        self.last_component_refresh = time.monotonic()
        self.component_refresh_pending = True
        hardware_future = self.list_hardware.call_async(ListHardwareComponents.Request())

        def hardware_done(future):
            try:
                response = future.result()
                component = find_runtime_component(response.component, self.runtime_component_name)
                self.hardware_ready = component is not None and component.state.id in (
                    State.PRIMARY_STATE_INACTIVE,
                    State.PRIMARY_STATE_ACTIVE,
                )
                self.hardware_recoverable = bool(
                    component and component.state.id in (
                        State.PRIMARY_STATE_UNCONFIGURED,
                        State.PRIMARY_STATE_INACTIVE,
                        State.PRIMARY_STATE_ACTIVE,
                    )
                )
                self.motors_enabled = bool(
                    component and component.state.id == State.PRIMARY_STATE_ACTIVE
                )
                self.hardware_state = component.state.label if component else "missing"
            except Exception as exc:  # noqa: BLE001
                self.hardware_ready = False
                self.hardware_recoverable = False
                self.motors_enabled = False
                self.hardware_state = "error"
                self.last_error = f"读取 ROS 真机状态失败: {exc}"
            controller_future = self.list_controllers.call_async(ListControllers.Request())

            def controllers_done(done):
                try:
                    states = {item.name: item.state for item in done.result().controller}
                    self.controllers_active = all(
                        states.get(name) == "active" for name in MOTION_CONTROLLERS
                    )
                except Exception as exc:  # noqa: BLE001
                    self.controllers_active = False
                    self.last_error = f"读取 ROS 控制器状态失败: {exc}"
                finally:
                    self.component_refresh_pending = False
                    publish(
                        event="status",
                        hardware_ready=self.hardware_ready,
                        hardware_recoverable=self.hardware_recoverable,
                        motors_enabled=self.motors_enabled,
                        hardware_state=self.hardware_state,
                        control_ready=self.interfaces_ready(),
                    )

            controller_future.add_done_callback(controllers_done)

        hardware_future.add_done_callback(hardware_done)

    def validate_target(self, positions, gripper_position=None):
        if positions is None and gripper_position is None:
            raise ValueError("必须提供机械臂或夹爪目标")
        if positions is not None and (
            len(positions) != len(JOINTS) or not all(math.isfinite(value) for value in positions)
        ):
            raise ValueError("必须提供 joint1～joint6 的有限数值目标")
        if self.limits is None:
            raise RuntimeError("尚未取得 Panthera-HT URDF 关节限位")
        for name, value in zip(JOINTS, positions or ()):
            lower, upper = self.limits[name]
            if not lower - JOINT_TOLERANCE <= value <= upper + JOINT_TOLERANCE:
                raise ValueError(
                    f"{name} 目标 {value:g} rad 超出 URDF 限位 [{lower:g}, {upper:g}]"
                )
        if gripper_position is not None:
            if not math.isfinite(gripper_position):
                raise ValueError("夹爪目标必须是有限数值")
            lower, upper = self.limits["L_finger_joint"]
            if not lower - JOINT_TOLERANCE <= gripper_position <= upper + JOINT_TOLERANCE:
                raise ValueError(
                    "L_finger_joint 目标 "
                    f"{gripper_position:g} m 超出 URDF 限位 [{lower:g}, {upper:g}]"
                )

    @staticmethod
    def wait_future(future, timeout, label, stop_event=None):
        deadline = time.monotonic() + timeout
        while not future.done():
            if stop_event is not None and stop_event.is_set():
                return None
            if time.monotonic() >= deadline:
                raise TimeoutError(f"等待{label}超时")
            time.sleep(0.02)
        exception = future.exception()
        if exception is not None:
            raise RuntimeError(f"{label}失败: {exception}")
        return future.result()

    def call_service(self, client, request, timeout, label):
        if not client.wait_for_service(timeout_sec=min(timeout, 3.0)):
            raise RuntimeError(f"{label}服务不可用")
        return self.wait_future(client.call_async(request), timeout, label)

    def get_component_state(self):
        response = self.call_service(
            self.list_hardware,
            ListHardwareComponents.Request(),
            5.0,
            "读取真机组件状态",
        )
        component = find_runtime_component(response.component, self.runtime_component_name)
        if component is None:
            raise RuntimeError("未找到与当前 ROS 模型匹配的 witd 真机组件")
        self.hardware_ready = component.state.id in (
            State.PRIMARY_STATE_INACTIVE,
            State.PRIMARY_STATE_ACTIVE,
        )
        self.hardware_recoverable = component.state.id in (
            State.PRIMARY_STATE_UNCONFIGURED,
            State.PRIMARY_STATE_INACTIVE,
            State.PRIMARY_STATE_ACTIVE,
        )
        self.motors_enabled = component.state.id == State.PRIMARY_STATE_ACTIVE
        self.hardware_state = component.state.label
        return component.state

    def set_component_state(self, state_id, label):
        name = self.runtime_component_name
        if not name:
            raise RuntimeError("当前 ROS 模型未声明 witd 真机组件")
        request = SetHardwareComponentState.Request()
        request.name = name
        request.target_state.id = state_id
        request.target_state.label = label
        response = self.call_service(
            self.set_hardware_state, request, 15.0, f"切换真机组件到 {label}"
        )
        if not response.ok or response.state.id != state_id:
            raise RuntimeError(
                f"真机组件未进入 {label}（当前 {response.state.label or response.state.id}）"
            )
        self.hardware_ready = state_id in (
            State.PRIMARY_STATE_INACTIVE,
            State.PRIMARY_STATE_ACTIVE,
        )
        self.hardware_recoverable = state_id in (
            State.PRIMARY_STATE_UNCONFIGURED,
            State.PRIMARY_STATE_INACTIVE,
            State.PRIMARY_STATE_ACTIVE,
        )
        self.motors_enabled = state_id == State.PRIMARY_STATE_ACTIVE
        self.hardware_state = response.state.label or label

    def switch_motion_controllers(self, activate):
        request = SwitchController.Request()
        request.activate_controllers = list(MOTION_CONTROLLERS if activate else ())
        request.deactivate_controllers = list(() if activate else MOTION_CONTROLLERS)
        request.strictness = SwitchController.Request.STRICT
        request.activate_asap = True
        request.timeout.sec = 10
        response = self.call_service(
            self.switch_controllers,
            request,
            15.0,
            "激活运动控制器" if activate else "停止运动控制器",
        )
        if not response.ok:
            raise RuntimeError("运动控制器切换失败")
        self.controllers_active = activate

    def enable_hardware(self):
        state = self.get_component_state()
        if state.id == State.PRIMARY_STATE_UNCONFIGURED:
            self.set_component_state(State.PRIMARY_STATE_INACTIVE, "inactive")
            state = self.get_component_state()
        if state.id != State.PRIMARY_STATE_ACTIVE:
            self.set_component_state(State.PRIMARY_STATE_ACTIVE, "active")
        self.switch_motion_controllers(True)
        confirmed = self.get_component_state()
        if confirmed.id != State.PRIMARY_STATE_ACTIVE:
            raise RuntimeError("使能后未从 ROS 真机组件确认 active 状态")

    def disable_hardware(self):
        self.stop()
        try:
            self.switch_motion_controllers(False)
        except Exception:  # Still attempt the motor lifecycle transition.
            self.controllers_active = False
        state = self.get_component_state()
        if state.id == State.PRIMARY_STATE_ACTIVE:
            self.set_component_state(State.PRIMARY_STATE_INACTIVE, "inactive")
        confirmed = self.get_component_state()
        if confirmed.id == State.PRIMARY_STATE_ACTIVE:
            raise RuntimeError("失能后 ROS 真机组件仍为 active")

    def wait_home_feedback(self, timeout=10.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            measured = self.measured
            if measured is not None and not self.feedback_timed_out:
                error = max(abs(actual - target) for actual, target in zip(measured, self.safe_home))
                if error <= HOME_TOLERANCE:
                    return error
            time.sleep(0.05)
        raise RuntimeError("回零执行完成，但实测关节未在容差内到达安全零位")

    def run_operation(self, operation_id, name):
        if not self.operation_lock.acquire(blocking=False):
            publish(
                event="operation",
                operation_id=operation_id,
                ok=False,
                last_failure_stage="busy",
                error="另一个 ROS 状态操作尚未完成",
            )
            return
        failure_stage = name
        try:
            if name == "enable":
                failure_stage = "enable"
                self.enable_hardware()
            elif name == "disable":
                failure_stage = "safe_stop"
                self.disable_hardware()
            elif name == "safe_disconnect":
                if self.safe_home is None:
                    failure_stage = "configuration"
                    raise RuntimeError("未配置 SRDF arm/home 安全零位")
                if not self.motors_enabled or not self.controllers_active:
                    failure_stage = "control_lease"
                    raise RuntimeError("电机或 ROS 运动控制器状态无法确认")
                failure_stage = "planning_execution"
                self.executing = True
                self.stop_requested.clear()
                if not self._execute_group("arm", JOINTS, self.safe_home, 0.2):
                    raise RuntimeError("安全零位规划已停止")
                failure_stage = "feedback_confirmation"
                home_error = self.wait_home_feedback()
                failure_stage = "disable"
                self.disable_hardware()
                publish(
                    event="operation",
                    operation_id=operation_id,
                    ok=True,
                    state="connected",
                    motors_enabled=False,
                    control_ready=False,
                    executing=False,
                    home_error=home_error,
                    last_failure_stage=None,
                    error=None,
                )
                return
            else:
                raise ValueError(f"未知 ROS 状态操作: {name}")
            self.last_error = None
            publish(
                event="operation",
                operation_id=operation_id,
                ok=True,
                state="connected",
                hardware_ready=self.hardware_ready,
                hardware_recoverable=self.hardware_recoverable,
                motors_enabled=self.motors_enabled,
                control_ready=self.interfaces_ready(),
                executing=False,
                last_failure_stage=None,
                error=None,
            )
        except Exception as exc:  # noqa: BLE001
            self.last_error = str(exc)
            publish(
                event="operation",
                operation_id=operation_id,
                ok=False,
                hardware_ready=self.hardware_ready,
                hardware_recoverable=self.hardware_recoverable,
                motors_enabled=self.motors_enabled,
                control_ready=self.interfaces_ready(),
                executing=False,
                last_failure_stage=failure_stage,
                error=str(exc),
            )
        finally:
            self.executing = False
            self.operation_lock.release()

    def start_move(self, positions, velocity_scaling, gripper_position=None):
        if not self.motion_lock.acquire(blocking=False):
            raise RuntimeError("上一条 ROS 轨迹仍在执行")
        try:
            if self.executing or self.follow_active:
                raise RuntimeError("上一条 ROS 轨迹仍在执行")
            self.validate_target(positions, gripper_position)
            if self.measured is None or self.feedback_timed_out:
                raise RuntimeError("关节反馈无效，已拒绝运动")
            if not self.interfaces_ready():
                raise RuntimeError("MoveIt 或 FollowJointTrajectory 尚未就绪")
            if not 0.0 < velocity_scaling <= 1.0:
                raise ValueError("速度比例必须在 (0, 1] 范围内")
            self.executing = True
            self.last_error = None
            self.stop_requested.clear()
        finally:
            self.motion_lock.release()
        thread = threading.Thread(
            target=self._run_move,
            args=(positions, velocity_scaling, gripper_position),
            daemon=True,
        )
        thread.start()

    def start_demo_move(self, positions, velocity_scaling, gripper_position=None):
        """Execute the already-reviewed Demo segment on the existing controllers.

        The banana Demo performs its own swept collision/path review before this
        call.  Sending that exact endpoint directly to the active POS_VEL joint
        trajectory controllers avoids asking MoveIt to replace the reviewed path
        with a different plan, and never opens the witd socket or serial device.
        """
        if not self.motion_lock.acquire(blocking=False):
            raise RuntimeError("上一条 ROS 轨迹仍在执行")
        try:
            if self.executing or self.follow_active:
                raise RuntimeError("上一条 ROS 轨迹仍在执行")
            self.validate_target(positions, gripper_position)
            if self.measured is None or self.feedback_timed_out:
                raise RuntimeError("关节反馈无效，已拒绝 Demo 运动")
            if not self.interfaces_ready():
                raise RuntimeError("FollowJointTrajectory 或 ROS 真机接口尚未就绪")
            if not 0.0 < velocity_scaling <= 1.0:
                raise ValueError("速度比例必须在 (0, 1] 范围内")
            self.executing = True
            self.last_error = None
            self.stop_requested.clear()
        finally:
            self.motion_lock.release()
        threading.Thread(
            target=self._run_demo_move,
            args=(positions, velocity_scaling, gripper_position),
            daemon=True,
        ).start()

    def _execute_joint_controller(
        self, client, joint_names, positions, measured, max_velocities,
        velocity_scaling, label,
    ):
        if measured is None or len(measured) != len(positions):
            raise RuntimeError(f"{label}缺少有效起点反馈")
        duration = cubic_segment_duration(
            positions, measured, max_velocities, velocity_scaling,
        )
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(joint_names)
        point = JointTrajectoryPoint()
        point.positions = list(positions)
        point.time_from_start = self.duration_message(duration)
        goal.trajectory.points = [point]
        handle = self.wait_future(
            client.send_goal_async(goal), 5.0, f"{label}轨迹请求", self.stop_requested,
        )
        if handle is None:
            return False
        if not handle.accepted:
            raise RuntimeError(f"{label}控制器拒绝轨迹")
        self.goal_handle = handle
        wrapped = self.wait_future(
            handle.get_result_async(), duration + 15.0, f"{label}轨迹结果",
            self.stop_requested,
        )
        if wrapped is None:
            return False
        error_code = int(getattr(wrapped.result, "error_code", -1))
        if wrapped.status != GoalStatus.STATUS_SUCCEEDED or error_code != 0:
            detail = getattr(wrapped.result, "error_string", "")
            raise RuntimeError(
                f"{label}轨迹失败（状态 {wrapped.status}，错误码 {error_code}）"
                + (f": {detail}" if detail else "")
            )
        self.goal_handle = None
        return True

    def _run_demo_move(self, positions, velocity_scaling, gripper_position=None):
        try:
            if positions is not None:
                self.target = list(positions)
                if not self._execute_joint_controller(
                    self.arm_trajectory, JOINTS, positions, self.measured,
                    ARM_MAX_VELOCITY, velocity_scaling, "机械臂 Demo",
                ):
                    return
            if gripper_position is not None:
                self.gripper_target = float(gripper_position)
                if not self._execute_joint_controller(
                    self.gripper_trajectory, ["L_finger_joint"],
                    [gripper_position], [self.gripper_measured],
                    [GRIPPER_MAX_VELOCITY], velocity_scaling, "夹爪 Demo",
                ):
                    return
            publish(event="status", state="control_ready", executing=False,
                    control_ready=True, error=None)
        except Exception as exc:  # noqa: BLE001
            self.last_error = str(exc)
            publish(
                event="motion_error",
                state="control_ready" if self.interfaces_ready() else "connected",
                executing=False, hardware_ready=self.hardware_ready,
                motors_enabled=self.motors_enabled,
                control_ready=self.interfaces_ready(), error=str(exc),
            )
        finally:
            self.goal_handle = None
            self.executing = False
            self.stop_requested.clear()

    def publish_gripper_target(self, position, horizon=0.05):
        trajectory = JointTrajectory()
        trajectory.joint_names = ["L_finger_joint"]
        point = JointTrajectoryPoint()
        point.positions = [float(position)]
        point.time_from_start = self.duration_message(max(0.03, float(horizon)))
        trajectory.points = [point]
        self.gripper_stream.publish(trajectory)
        self.gripper_target = float(position)

    def _run_gripper_grasp(self, operation_id, grip, minimum_travel_rad):
        """Incrementally close J7 using ROS feedback without opening witd."""
        if not self.operation_lock.acquire(blocking=False):
            publish(event="operation", operation_id=operation_id, ok=False,
                    error="已有 ROS 状态操作正在执行")
            return
        result = "FAULT"
        final_position = self.gripper_measured
        final_target = self.gripper_target
        final_velocity = self.gripper_velocity
        final_torque = self.gripper_effort
        start_motor = None
        minimum_travel = None
        contact_lag = None
        torque_threshold = None
        contact_since = None
        def grasp_diagnostics(now=None):
            return grasp_diagnostic_payload(
                start_position_rad=start_motor,
                target_position_rad=final_target,
                measured_position_rad=final_position,
                velocity_rad_s=final_velocity,
                torque_nm=final_torque,
                required_travel_rad=minimum_travel,
                required_lag_rad=contact_lag,
                required_torque_nm=torque_threshold,
                contact_since=contact_since,
                now=now,
            )
        try:
            if grip not in {"soft", "standard"}:
                raise ValueError("夹爪模式必须为 soft 或 standard")
            if self.executing or self.follow_active:
                raise RuntimeError("上一条 ROS 轨迹仍在执行")
            if not self.interfaces_ready() or self.feedback_timed_out:
                raise RuntimeError("ROS 夹爪控制或反馈未就绪")
            if any(value is None for value in (
                self.gripper_measured, self.gripper_velocity, self.gripper_effort
            )):
                raise RuntimeError("/joint_states 缺少 J7 位置、速度或力矩反馈")

            # runtime_ros2_control maps J7 [0, 2] rad to L_finger [0, .04] m.
            scale = 0.02
            start_motor = float(self.gripper_measured) / scale
            initial_torque = abs(float(self.gripper_effort))
            if start_motor <= 0.04:
                raise RuntimeError("J7 必须先张开，才能执行接触闭合")
            hard_torque = 0.35 if grip == "soft" else 0.65
            close_velocity = 0.50 if grip == "soft" else 0.60
            max_lead = 0.014 if grip == "soft" else 0.024
            contact_lag = 0.005 if grip == "soft" else 0.008
            minimum_travel = max(0.0, float(minimum_travel_rad) - 0.005)
            torque_threshold = max(0.10, initial_torque + 0.05)
            target_motor = start_motor
            contact_since = None
            started = time.monotonic()
            previous = started
            self.executing = True
            self.last_error = None
            publish(event="status", state="executing", executing=True,
                    control_ready=True, error=None)
            while not self.stop_requested.is_set():
                now = time.monotonic()
                if time.monotonic() - self.last_feedback > 0.10:
                    raise RuntimeError("J7 接触闭合期间反馈超时")
                if any(value is None for value in (
                    self.gripper_measured, self.gripper_velocity, self.gripper_effort
                )):
                    raise RuntimeError("J7 接触闭合期间反馈消失")
                motor_position = float(self.gripper_measured) / scale
                motor_velocity = abs(float(self.gripper_velocity) / scale)
                torque = abs(float(self.gripper_effort))
                final_position = motor_position
                final_target = target_motor
                final_velocity = motor_velocity
                final_torque = torque
                remaining = motor_position
                lag = motor_position - target_motor
                snapshot = grasp_diagnostics(now)
                candidate = all(
                    snapshot["grasp_held_criteria"][key]
                    for key in ("travel", "velocity", "torque", "lag")
                )
                if torque >= hard_torque:
                    result = "FORCE_LIMIT"
                elif remaining <= 0.04:
                    result = "EMPTY"
                elif now - started >= 22.0:
                    result = "TIMEOUT"
                elif candidate:
                    contact_since = contact_since or now
                    if now - contact_since >= 0.12:
                        result = "HELD"
                else:
                    contact_since = None
                if result != "FAULT":
                    break
                dt = min(max(now - previous, 0.0), 0.05)
                advance = 0.0 if candidate else close_velocity * dt
                next_remaining = min(
                    motor_position,
                    max(max(0.0, motor_position - max_lead), target_motor - advance),
                )
                target_motor = next_remaining
                self.publish_gripper_target(target_motor * scale)
                previous = now
                time.sleep(0.01)

            hold_motor = target_motor if result == "HELD" else float(final_position)
            self.publish_gripper_target(hold_motor * scale, 0.10)
            publish(
                event="operation", operation_id=operation_id, ok=True,
                state="control_ready", executing=False,
                hardware_ready=self.hardware_ready,
                motors_enabled=self.motors_enabled,
                control_ready=self.interfaces_ready(), error=None,
                grasp_result=result,
                gripper_motor_position_rad=float(final_position),
                gripper_torque_nm=float(final_torque),
                **grasp_diagnostics(now),
            )
        except Exception as exc:  # noqa: BLE001
            if self.gripper_measured is not None:
                self.publish_gripper_target(float(self.gripper_measured), 0.10)
            publish(
                event="operation", operation_id=operation_id, ok=False,
                state="control_ready" if self.interfaces_ready() else "connected",
                executing=False, hardware_ready=self.hardware_ready,
                motors_enabled=self.motors_enabled,
                control_ready=self.interfaces_ready(), error=str(exc),
                grasp_result=result,
                **grasp_diagnostics(time.monotonic()),
            )
        finally:
            self.executing = False
            self.stop_requested.clear()
            self.operation_lock.release()

    @staticmethod
    def duration_message(seconds):
        whole = int(seconds)
        return Duration(sec=whole, nanosec=int((seconds - whole) * 1_000_000_000))

    def start_follow(self, positions, velocity_scaling):
        """Replace the controller's rolling drag target without MoveIt latency."""
        self.validate_target(positions)
        if self.measured is None or self.feedback_timed_out:
            raise RuntimeError("关节反馈无效，已拒绝跟随")
        if not self.interfaces_ready():
            raise RuntimeError("ROS 真机运动控制接口尚未就绪")
        if self.executing and not self.follow_active:
            raise RuntimeError("上一条 ROS 轨迹仍在执行")
        if not 0.0 < velocity_scaling <= 1.0:
            raise ValueError("速度比例必须在 (0, 1] 范围内")

        horizon = max(
            FOLLOW_MIN_HORIZON,
            *(abs(target - actual) / (limit * velocity_scaling)
              for target, actual, limit in zip(
                  positions, self.measured, ARM_MAX_VELOCITY
              )),
        )
        trajectory = JointTrajectory()
        trajectory.joint_names = list(JOINTS)
        point = JointTrajectoryPoint()
        point.positions = list(positions)
        point.time_from_start = self.duration_message(horizon)
        trajectory.points = [point]
        self.arm_stream.publish(trajectory)
        self.follow_active = True
        self.executing = True
        self.target = list(positions)
        self.last_error = None
        publish(
            event="status", state="executing", executing=True,
            control_ready=True, error=None,
        )

    def stop_follow(self):
        """Replace the rolling target with the latest measured hold position."""
        was_active = self.follow_active
        self.follow_active = False
        if was_active and self.measured is not None and not self.feedback_timed_out:
            trajectory = JointTrajectory()
            trajectory.joint_names = list(JOINTS)
            point = JointTrajectoryPoint()
            point.positions = list(self.measured)
            point.time_from_start = self.duration_message(FOLLOW_MIN_HORIZON)
            trajectory.points = [point]
            self.arm_stream.publish(trajectory)
            self.target = list(self.measured)
        if was_active:
            self.executing = False
            publish(
                event="status",
                state="control_ready" if self.interfaces_ready() else "connected",
                executing=False,
                control_ready=self.interfaces_ready(),
                error=None,
            )

    def publish_measured_hold(self):
        """Preempt motion with the latest measured pose without disabling drives."""
        if self.feedback_timed_out or self.measured is None:
            return
        arm = JointTrajectory()
        arm.joint_names = list(JOINTS)
        arm_point = JointTrajectoryPoint()
        arm_point.positions = list(self.measured)
        arm_point.time_from_start = self.duration_message(0.20)
        arm.points = [arm_point]
        self.arm_stream.publish(arm)
        self.target = list(self.measured)
        if self.gripper_measured is not None:
            self.publish_gripper_target(float(self.gripper_measured), 0.20)

    def _execute_group(self, group_name, joint_names, positions, velocity_scaling):
        constraints = Constraints()
        constraints.name = f"wit_web_{group_name}_target"
        constraints.joint_constraints = [
            JointConstraint(
                joint_name=name,
                position=value,
                tolerance_above=JOINT_TOLERANCE,
                tolerance_below=JOINT_TOLERANCE,
                weight=1.0,
            )
            for name, value in zip(joint_names, positions)
        ]
        goal = MoveGroup.Goal()
        goal.request.group_name = group_name
        goal.request.num_planning_attempts = 3
        goal.request.allowed_planning_time = 5.0
        goal.request.max_velocity_scaling_factor = velocity_scaling
        goal.request.max_acceleration_scaling_factor = min(0.2, velocity_scaling)
        goal.request.start_state.is_diff = True
        goal.request.goal_constraints = [constraints]
        goal.planning_options.plan_only = False
        goal.planning_options.look_around = False
        goal.planning_options.replan = False
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.planning_scene_diff.robot_state.is_diff = True

        handle = self.wait_future(
            self.planner.send_goal_async(goal), 5.0, f"{group_name} MoveIt 规划请求",
            self.stop_requested,
        )
        if handle is None:
            return False
        if not handle.accepted:
            raise RuntimeError(f"MoveIt 拒绝 {group_name} 规划请求")
        self.goal_handle = handle
        wrapped = self.wait_future(
            handle.get_result_async(), 90.0, f"{group_name} MoveIt 规划执行结果",
            self.stop_requested,
        )
        if wrapped is None:
            return False
        code = wrapped.result.error_code.val
        if wrapped.status != GoalStatus.STATUS_SUCCEEDED or code != MoveItErrorCodes.SUCCESS:
            raise RuntimeError(f"{group_name} MoveIt 规划或执行失败（错误码 {code}）")
        self.goal_handle = None
        return True

    def _run_move(self, positions, velocity_scaling, gripper_position=None):
        try:
            if positions is not None and not self._execute_group("arm", JOINTS, positions, velocity_scaling):
                return
            if gripper_position is not None:
                if not self._execute_group(
                    "gripper", ["L_finger_joint"], [gripper_position], velocity_scaling
                ):
                    return
            publish(event="status", state="control_ready", executing=False,
                    control_ready=True, error=None)
        except Exception as exc:  # noqa: BLE001
            self.last_error = str(exc)
            # A rejected/aborted trajectory is a completed motion outcome, not
            # a lost ROS session.  Report it separately so the Web backend can
            # preserve the user's authorization when feedback, hardware and
            # controllers are still healthy.  There is deliberately no retry.
            publish(
                event="motion_error",
                state="control_ready" if self.interfaces_ready() else "connected",
                executing=False,
                hardware_ready=self.hardware_ready,
                motors_enabled=self.motors_enabled,
                control_ready=self.interfaces_ready(),
                error=str(exc),
            )
        finally:
            self.goal_handle = None
            self.executing = False
            self.stop_requested.clear()

    def stop(self):
        self.stop_follow()
        self.stop_requested.set()
        handle = self.goal_handle
        if handle is not None:
            handle.cancel_goal_async()
        self.stop_execution.publish(String(data="stop"))
        # A cancelled controller goal is not a safe reason to remove motor
        # torque while the arm may be elevated.  Replace it with a measured
        # hold.  Motor disable remains a separate, explicit operation.
        self.publish_measured_hold()
        if self.executing:
            publish(event="status", state="connected", executing=False,
                    error="轨迹已请求停止")
        self.executing = False

    def handle_command(self, command):
        name = command.get("command")
        if name == "move":
            positions = command.get("positions")
            self.start_move(
                None if positions is None else [float(value) for value in positions],
                float(command.get("velocity_scaling", 0.2)),
                (None if command.get("gripper_position") is None
                 else float(command["gripper_position"])),
            )
        elif name == "demo_move":
            positions = command.get("positions")
            self.start_demo_move(
                None if positions is None else [float(value) for value in positions],
                float(command.get("velocity_scaling", 0.2)),
                (None if command.get("gripper_position") is None
                 else float(command["gripper_position"])),
            )
        elif name == "follow":
            positions = command.get("positions")
            self.start_follow(
                [float(value) for value in positions],
                float(command.get("velocity_scaling", 1.0)),
            )
        elif name == "follow_stop":
            self.stop_follow()
        elif name == "stop":
            self.stop()
        elif name in ("enable", "disable", "safe_disconnect"):
            operation_id = str(command.get("operation_id") or "")
            if not operation_id:
                raise ValueError("ROS 状态操作缺少 operation_id")
            threading.Thread(
                target=self.run_operation,
                args=(operation_id, name),
                daemon=True,
            ).start()
        elif name == "gripper_grasp":
            operation_id = str(command.get("operation_id") or "")
            if not operation_id:
                raise ValueError("夹爪接触闭合缺少 operation_id")
            threading.Thread(
                target=self._run_gripper_grasp,
                args=(
                    operation_id,
                    str(command.get("grip") or "soft"),
                    float(command.get("minimum_travel_rad", 0.0)),
                ),
                daemon=True,
            ).start()
        elif name == "shutdown":
            self.stop()
            self.shutdown_requested.set()
        elif name == "clear_error":
            self.last_error = None
        else:
            raise ValueError(f"未知 ROS Web 命令: {name}")


def read_commands(commands):
    for line in sys.stdin:
        try:
            commands.put(json.loads(line))
        except Exception as exc:  # noqa: BLE001
            publish(event="error", error=f"无效控制请求: {exc}")


def main():
    rclpy.init()
    node = WebRosControl()
    signal.signal(signal.SIGINT, lambda _signal, _frame: node.shutdown_requested.set())
    signal.signal(signal.SIGTERM, lambda _signal, _frame: node.shutdown_requested.set())
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    commands = queue.Queue()
    threading.Thread(target=read_commands, args=(commands,), daemon=True).start()
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()
    try:
        while not node.shutdown_requested.is_set():
            try:
                command = commands.get(timeout=0.1)
            except queue.Empty:
                continue
            try:
                node.handle_command(command)
            except Exception as exc:  # noqa: BLE001
                node.executing = False
                publish(event="error", executing=False, error=str(exc))
    finally:
        node.stop()
        try:
            if node.motors_enabled:
                node.disable_hardware()
        except Exception as exc:  # noqa: BLE001
            publish(event="error", error=f"关闭 ROS 会话时失能失败: {exc}")
        executor.shutdown()
        spin_thread.join(timeout=2)
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())



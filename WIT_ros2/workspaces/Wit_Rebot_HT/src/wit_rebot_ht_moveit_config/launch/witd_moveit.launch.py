import json
import math
import os
import socket
import time
from importlib.machinery import SourceFileLoader
from xml.etree import ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


visual_compat = SourceFileLoader(
    "wit_rebot_ht_visual_compat_runtime",
    os.path.join(os.path.dirname(__file__), "Wit_Rebot_HT_visual_compat.py"),
).load_module()


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("use_rviz", default_value="true"),
            DeclareLaunchArgument("runtime_host", default_value="127.0.0.1"),
            DeclareLaunchArgument("runtime_port", default_value="8765"),
            DeclareLaunchArgument(
                "runtime_backend", default_value="hardware",
                choices=["hardware", "mujoco", "isaac", "gazebo"],
            ),
            DeclareLaunchArgument("velocity_limit", default_value="0.5"),
            DeclareLaunchArgument("gripper_velocity_limit", default_value="1.0"),
            DeclareLaunchArgument("safe_home_velocity_limit", default_value="0.3"),
            DeclareLaunchArgument("runtime_wait_timeout", default_value="5.0"),
            DeclareLaunchArgument(
                "controller_config",
                default_value="runtime_ros2_controllers.yaml",
            ),
            OpaqueFunction(function=_require_witd),
            OpaqueFunction(function=_launch_setup),
        ]
    )


def _require_witd(context):
    host = LaunchConfiguration("runtime_host").perform(context)
    port = int(LaunchConfiguration("runtime_port").perform(context))
    if host not in ("127.0.0.1", "localhost") or not 1 <= port <= 65535:
        raise ValueError("runtime 需要有效的本机 witd 地址")

    wait_timeout = float(LaunchConfiguration("runtime_wait_timeout").perform(context))
    if not math.isfinite(wait_timeout) or wait_timeout <= 0.0:
        raise ValueError("runtime_wait_timeout must be finite and positive")

    # 使用只读状态确认控制服务已就绪。使能仍由 ros2_control 负责。
    deadline = time.monotonic() + wait_timeout
    last_error = None
    while True:
        try:
            with socket.create_connection((host, port), timeout=1.0) as connection:
                with connection.makefile("rb") as reader:
                    connection.sendall(b"TELEMETRY\n")
                    status = json.loads(reader.readline(1024 * 1024))
            break
        except (OSError, ValueError) as error:
            last_error = error
            if time.monotonic() >= deadline:
                raise RuntimeError(
                    f"无法读取 witd（{host}:{port}），等待 {wait_timeout:g} 秒后超时。"
                    f"请先启动 witd --serve，再启动 runtime。{last_error}"
                ) from error
            time.sleep(0.2)
    if not isinstance(status, dict) or not status.get("ok"):
        raise RuntimeError(f"witd（{host}:{port}）未返回有效状态")
    if status.get("state") != "ready":
        detail = status.get("fault") or status.get("state")
        raise RuntimeError(f"witd 当前未就绪（{detail}）。先处理原控制会话，再启动 runtime。")


def _check_control_exit(event, context):
    if not context.is_shutdown:
        raise RuntimeError(f"ros2_control_node 已退出（{event.returncode}），请检查 witd 和控制器日志")


def _initial_state(description, backend):
    # An unlisted system can be activated automatically by controller_manager.
    # Reject mismatched overlays before creating the control node.
    state = {
        "inactive": ["WitRebotHTRuntimeSystem"]
        if backend == "hardware" else ["WitRebotHTSimulationSystem"]
    }
    systems = ET.fromstring(description).findall("ros2_control")
    if (len(systems) != 1 or systems[0].get("name") != state["inactive"][0]
            or systems[0].findtext("hardware/plugin") != "wit_runtime_ros2_control/RuntimeSystem"
            or systems[0].findtext("hardware/param[@name='runtime_backend']") != backend):
        raise RuntimeError("HT 控制组件与预期后端不一致，请重新构建 ROS 2 工作区。")
    return state


def _launch_setup(context, *args, **kwargs):
    del args, kwargs
    config_share = get_package_share_directory("wit_rebot_ht_moveit_config")
    controller_config_name = LaunchConfiguration("controller_config").perform(context)
    if os.path.basename(controller_config_name) != controller_config_name:
        raise ValueError("controller_config must be a file name in the package config directory")
    controller_config = os.path.join(config_share, "config", controller_config_name)
    if not os.path.isfile(controller_config):
        raise ValueError(f"controller_config does not exist: {controller_config}")
    mappings = {
        "runtime_backend": LaunchConfiguration("runtime_backend").perform(context),
        "runtime_host": LaunchConfiguration("runtime_host").perform(context),
        "runtime_port": LaunchConfiguration("runtime_port").perform(context),
        "velocity_limit": LaunchConfiguration("velocity_limit").perform(context),
        "gripper_velocity_limit": LaunchConfiguration(
            "gripper_velocity_limit"
        ).perform(context),
        "safe_home_velocity_limit": LaunchConfiguration(
            "safe_home_velocity_limit"
        ).perform(context),
    }
    arm_velocity_limit = float(mappings["velocity_limit"])
    if not math.isfinite(arm_velocity_limit) or arm_velocity_limit <= 0.0:
        raise ValueError("velocity_limit must be finite and positive (rad/s)")

    moveit_config = (
        MoveItConfigsBuilder(
            "wit_rebot_ht_description", package_name="wit_rebot_ht_moveit_config"
        )
        .robot_description(
            file_path=os.path.join(config_share, "config", "Wit_Rebot_HT_runtime.urdf.xacro"),
            mappings=mappings,
        )
        .robot_description_semantic(
            file_path=os.path.join(
                config_share, "config", "Wit_Rebot_HT_gripper.srdf"
            )
        )
        .robot_description_kinematics(
            file_path=os.path.join(config_share, "config", "kinematics.yaml")
        )
        .joint_limits(
            file_path=os.path.join(config_share, "config", "joint_limits_runtime.yaml")
        )
        .trajectory_execution(
            file_path=os.path.join(config_share, "config", "moveit_controllers_runtime.yaml")
        )
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
    )
    planning_limits = moveit_config.joint_limits["robot_description_planning"]["joint_limits"]
    # 桥接层把同一个限速传给六轴驱动。规划速度还要遵守各轴的配置上限。
    for index in range(1, 7):
        limits = planning_limits[f"joint{index}"]
        limits["max_velocity"] = min(limits["max_velocity"], arm_velocity_limit)

    description = moveit_config.robot_description["robot_description"]
    moveit_config.robot_description["robot_description"] = (
        visual_compat.make_wit_rebot_ht_visuals(description)
    )
    parameters = moveit_config.to_dict()
    control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        output="screen",
        parameters=[
            moveit_config.robot_description,
            controller_config,
            {
                # Keep startup read-only until an operator confirms activation.
                "hardware_components_initial_state": _initial_state(
                    description, mappings["runtime_backend"]
                )
            },
        ],
        on_exit=_check_control_exit,
    )
    planning_nodes = [
        Node(
            package="wit_moveit_humble_compat",
            executable="move_group_humble_safe",
            output="screen",
            parameters=[
                parameters,
                {
                    # MoveGroupInterface clients are separate processes.  The
                    # semantic model must be published with transient-local
                    # durability so clients started later can construct the
                    # same arm/gripper groups reliably.
                    "publish_robot_description": True,
                    "publish_robot_description_semantic": True,
                },
            ],
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            output="screen",
            arguments=["-d", os.path.join(config_share, "config", "moveit.rviz")],
            parameters=[parameters],
            condition=IfCondition(LaunchConfiguration("use_rviz")),
        ),
    ]

    inactive_controllers = TimerAction(
        period=2.0,
        actions=[
            Node(
                package="controller_manager",
                executable="spawner",
                output="screen",
                arguments=[
                    "arm_controller", "--inactive", "--controller-manager-timeout", "10"
                ],
            ),
            Node(
                package="controller_manager",
                executable="spawner",
                output="screen",
                arguments=[
                    "gripper_controller", "--inactive", "--controller-manager-timeout", "10"
                ],
            ),
        ],
    )

    return [
        Node(
            package="wit_runtime_ros2_control",
            executable="witd_joint_state_publisher",
            prefix="/usr/bin/python3",
            name="witd_joint_state_publisher",
            output="screen",
            parameters=[{
                "host": mappings["runtime_host"],
                "port": int(mappings["runtime_port"]),
                "runtime_backend": mappings["runtime_backend"],
            }],
        ),
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            arguments=["--frame-id", "world", "--child-frame-id", "base_link"],
        ),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            output="screen",
            parameters=[moveit_config.robot_description],
        ),
        control_node,
        inactive_controllers,
        *planning_nodes,
    ]

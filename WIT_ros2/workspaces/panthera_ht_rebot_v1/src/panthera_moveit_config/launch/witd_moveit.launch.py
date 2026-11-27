import os
from importlib.machinery import SourceFileLoader

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


visual_compat = SourceFileLoader(
    "panthera_visual_compat_runtime",
    os.path.join(os.path.dirname(__file__), "panthera_visual_compat.py"),
).load_module()


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("use_rviz", default_value="true"),
            DeclareLaunchArgument("runtime_host", default_value="127.0.0.1"),
            DeclareLaunchArgument("runtime_port", default_value="8765"),
            DeclareLaunchArgument("velocity_limit", default_value="0.5"),
            DeclareLaunchArgument("gripper_velocity_limit", default_value="1.0"),
            DeclareLaunchArgument("safe_home_velocity_limit", default_value="0.3"),
            OpaqueFunction(function=_launch_setup),
        ]
    )


def _launch_setup(context, *args, **kwargs):
    del args, kwargs
    config_share = get_package_share_directory("panthera_moveit_config")
    mappings = {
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
    moveit_config = (
        MoveItConfigsBuilder(
            "panthera_ht_ros_description", package_name="panthera_moveit_config"
        )
        .robot_description(
            file_path=os.path.join(config_share, "config", "panthera_runtime.urdf.xacro"),
            mappings=mappings,
        )
        .robot_description_semantic(
            file_path=os.path.join(
                config_share, "config", "panthera_ht_ros_description_gripper.srdf"
            )
        )
        .robot_description_kinematics(
            file_path=os.path.join(config_share, "config", "kinematics.yaml")
        )
        .joint_limits(
            file_path=os.path.join(config_share, "config", "joint_limits_sim.yaml")
        )
        .trajectory_execution(
            file_path=os.path.join(config_share, "config", "moveit_controllers_runtime.yaml")
        )
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
    )
    description = moveit_config.robot_description["robot_description"]
    moveit_config.robot_description["robot_description"] = (
        visual_compat.make_panthera_visuals(description)
    )
    parameters = moveit_config.to_dict()
    control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        output="screen",
        parameters=[
            moveit_config.robot_description,
            os.path.join(config_share, "config", "runtime_ros2_controllers.yaml"),
        ],
    )
    spawners = TimerAction(
        period=2.0,
        actions=[
            Node(package="controller_manager", executable="spawner", arguments=["joint_state_broadcaster"]),
            Node(package="controller_manager", executable="spawner", arguments=["arm_controller"]),
            Node(package="controller_manager", executable="spawner", arguments=["gripper_controller"]),
        ],
    )
    return [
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
        spawners,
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

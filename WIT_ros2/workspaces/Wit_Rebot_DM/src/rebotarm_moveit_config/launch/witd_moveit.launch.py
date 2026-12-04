import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("use_rviz", default_value="true"),
            DeclareLaunchArgument("runtime_host", default_value="127.0.0.1"),
            DeclareLaunchArgument("runtime_port", default_value="8765"),
            DeclareLaunchArgument("velocity_limit", default_value="0.5"),
            OpaqueFunction(function=_launch_setup),
        ]
    )


def _launch_setup(context, *args, **kwargs):
    del args, kwargs
    mappings = {
        "runtime_host": LaunchConfiguration("runtime_host").perform(context),
        "runtime_port": LaunchConfiguration("runtime_port").perform(context),
        "velocity_limit": LaunchConfiguration("velocity_limit").perform(context),
    }
    moveit_config = (
        MoveItConfigsBuilder("rebotarm", package_name="rebotarm_moveit_config")
        .robot_description(file_path="config/Wit_Rebot_DM_runtime.urdf.xacro", mappings=mappings)
        .robot_description_semantic(file_path="config/Wit_Rebot_DM.srdf")
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .joint_limits(file_path="config/joint_limits.yaml")
        .trajectory_execution(file_path="config/moveit_controllers_runtime.yaml")
        .planning_scene_monitor(
            publish_robot_description=True,
            publish_robot_description_semantic=True,
        )
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
    )
    config_share = get_package_share_directory("rebotarm_moveit_config")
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
            Node(package="controller_manager", executable="spawner", arguments=["rebotarm_controller"]),
        ],
    )
    return [
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            arguments=["0", "0", "0", "0", "0", "0", "world", "base_link"],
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
            parameters=[parameters],
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            output="screen",
            arguments=[
                "-d",
                PathJoinSubstitution(
                    [FindPackageShare("rebotarm_moveit_config"), "launch", "moveit.rviz"]
                ),
            ],
            parameters=[parameters],
            condition=IfCondition(LaunchConfiguration("use_rviz")),
        ),
    ]

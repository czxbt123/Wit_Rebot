from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config_file = PathJoinSubstitution(
        [
            FindPackageShare("rebotarm_moveit_demos"),
            "config",
            "cartesian_orientation_control.yaml",
        ]
    )
    angle_names = (
        "approach_angle_deg",
        "pitch_angle_deg",
        "pitch_up_angle_deg",
        "vertical_yaw_angle_deg",
    )
    angle_arguments = [
        DeclareLaunchArgument(name, default_value=default)
        for name, default in zip(angle_names, ("30.0", "25.0", "10.0", "20.0"))
    ]
    angle_parameters = {
        name: ParameterValue(LaunchConfiguration(name), value_type=float)
        for name in angle_names
    }
    return LaunchDescription(
        angle_arguments
        + [
            Node(
                package="rebotarm_moveit_demos",
                executable="cartesian_orientation_control",
                name="cartesian_orientation_control",
                output="screen",
                parameters=[config_file, angle_parameters],
            )
        ]
    )

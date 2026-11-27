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
            "cartesian_axis_control.yaml",
        ]
    )
    distance_arguments = [
        DeclareLaunchArgument("x_distance", default_value="0.03"),
        DeclareLaunchArgument("y_distance", default_value="0.03"),
        DeclareLaunchArgument("z_distance", default_value="0.03"),
    ]
    distance_parameters = {
        name: ParameterValue(LaunchConfiguration(name), value_type=float)
        for name in ("x_distance", "y_distance", "z_distance")
    }
    return LaunchDescription(
        distance_arguments
        + [
            Node(
                package="rebotarm_moveit_demos",
                executable="cartesian_axis_control",
                name="cartesian_axis_control",
                output="screen",
                parameters=[config_file, distance_parameters],
            )
        ]
    )

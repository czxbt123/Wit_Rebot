import os
from importlib.machinery import SourceFileLoader
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launch_utils import DeclareBooleanLaunchArg


visual_compat = SourceFileLoader(
    "wit_rebot_ht_visual_compat_demo",
    os.path.join(os.path.dirname(__file__), "Wit_Rebot_HT_visual_compat.py"),
).load_module()


def generate_launch_description():
    return LaunchDescription([
        DeclareBooleanLaunchArg("use_rviz", default_value=True),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        OpaqueFunction(function=launch_demo),
    ])


def launch_demo(context):
    config_share = get_package_share_directory("wit_rebot_ht_moveit_config")
    semantic_file = Path(config_share) / "config/Wit_Rebot_HT_gripper.srdf"
    # The demo uses an in-process mock system and standard Humble controller
    # parameter files. It never connects to WIT_runtime or physical hardware.
    moveit_config = (
        MoveItConfigsBuilder(
            "wit_rebot_ht_description", package_name="wit_rebot_ht_moveit_config"
        )
        .robot_description(
            file_path=os.path.join(
                config_share, "config", "Wit_Rebot_HT_mock.urdf.xacro"
            ),
            mappings={
                "initial_positions_file": os.path.join(
                    config_share, "config", "initial_positions.yaml"
                ),
            },
        )
        .robot_description_semantic(file_path=str(semantic_file))
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .joint_limits(
            file_path=os.path.join(config_share, "config", "joint_limits_sim.yaml")
        )
        .trajectory_execution(
            file_path=os.path.join(config_share, "config", "moveit_controllers_sim.yaml")
        )
        .to_moveit_configs()
    )
    description = moveit_config.robot_description["robot_description"]
    moveit_config.robot_description["robot_description"] = (
        visual_compat.make_wit_rebot_ht_visuals(description)
    )

    use_rviz = LaunchConfiguration("use_rviz")
    use_sim_time = LaunchConfiguration("use_sim_time")
    fake_controller_parameters = os.path.join(
        config_share, "config", "fake_ros2_controllers.yaml"
    )
    fake_arm_controller_parameters = os.path.join(
        config_share, "config", "fake_arm_controller.yaml"
    )
    fake_gripper_controller_parameters = os.path.join(
        config_share, "config", "fake_gripper_controller.yaml"
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[
            {"robot_description": moveit_config.robot_description["robot_description"]},
            {"use_sim_time": use_sim_time, "publish_frequency": 100.0},
        ],
    )
    ros2_control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        output="screen",
        parameters=[
            fake_controller_parameters,
            {"use_sim_time": use_sim_time, "enforce_command_limits": False},
        ],
        remappings=[("/controller_manager/robot_description", "/robot_description")],
    )
    move_group = Node(
        package="wit_moveit_humble_compat",
        executable="move_group_humble_safe",
        output="screen",
        parameters=[
            moveit_config.to_dict(),
            {
                "use_sim_time": use_sim_time,
                "publish_robot_description": False,
                "publish_robot_description_semantic": True,
            },
        ],
    )
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", os.path.join(config_share, "config", "moveit.rviz")],
        parameters=[moveit_config.to_dict(), {"use_sim_time": use_sim_time}],
        condition=IfCondition(use_rviz),
    )
    static_world_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="static_world_to_base",
        arguments=["--frame-id", "world", "--child-frame-id", "base_link"],
    )

    controller_spawners = TimerAction(
        period=2.0,
        actions=[
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=["joint_state_broadcaster"],
                output="screen",
            ),
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=[
                    "arm_controller",
                    "--param-file",
                    fake_arm_controller_parameters,
                ],
                output="screen",
            ),
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=[
                    "gripper_controller",
                    "--param-file",
                    fake_gripper_controller_parameters,
                ],
                output="screen",
            ),
        ],
    )

    return [
        static_world_tf,
        robot_state_publisher,
        ros2_control_node,
        move_group,
        rviz,
        controller_spawners,
    ]

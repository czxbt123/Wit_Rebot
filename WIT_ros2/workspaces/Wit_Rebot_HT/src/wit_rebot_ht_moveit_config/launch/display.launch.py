#!/usr/bin/env python3

import os
from importlib.machinery import SourceFileLoader

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro
import yaml


visual_compat = SourceFileLoader(
    "wit_rebot_ht_visual_compat_display",
    os.path.join(os.path.dirname(__file__), "Wit_Rebot_HT_visual_compat.py"),
).load_module()


def generate_launch_description():
    description_share = get_package_share_directory('wit_description_ros')
    moveit_share = get_package_share_directory('wit_rebot_ht_moveit_config')
    xacro_file = os.path.join(
        description_share, 'urdf', 'Wit_Rebot_HT.xacro'
    )

    robot_description_config = xacro.process_file(
        xacro_file, mappings=visual_compat.active_accessory_mappings()
    )
    robot_desc = visual_compat.make_wit_rebot_ht_visuals(
        robot_description_config.toxml()
    )

    srdf_file = os.path.join(
        moveit_share, 'config', 'Wit_Rebot_HT_gripper.srdf'
    )
    with open(srdf_file, encoding='utf-8') as srdf_stream:
        robot_description_semantic = srdf_stream.read()

    kinematics_file = os.path.join(moveit_share, 'config', 'kinematics.yaml')
    with open(kinematics_file, encoding='utf-8') as kinematics_stream:
        robot_description_kinematics = yaml.safe_load(kinematics_stream)

    use_sim_time = LaunchConfiguration('use_sim_time', default='false')

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_desc,
            'use_sim_time': use_sim_time
        }]
    )

    joint_state_publisher_gui_node = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        name='joint_state_publisher_gui',
        output='screen'
    )

    rviz_config_file = os.path.join(moveit_share, 'config', 'display.rviz')
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_file],
        parameters=[{
            'robot_description': robot_desc,
            'robot_description_semantic': robot_description_semantic,
            'robot_description_kinematics': robot_description_kinematics,
            'use_sim_time': use_sim_time
        }]
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use a simulation clock if true'
        ),
        robot_state_publisher_node,
        joint_state_publisher_gui_node,
        rviz_node
    ])

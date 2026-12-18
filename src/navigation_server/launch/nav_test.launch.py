"""Manual navigation testing with fake robot odometry."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    package_share = get_package_share_directory('navigation_server')
    return LaunchDescription([
        DeclareLaunchArgument('pure_pursuit', default_value='true'),
        DeclareLaunchArgument(
            'rviz_config',
            default_value=os.path.join(package_share, 'config', 'nav_odom.rviz')),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(package_share, 'launch', 'navigation.launch.py')),
            launch_arguments={
                'pure_pursuit': LaunchConfiguration('pure_pursuit'),
            }.items()),
        Node(
            package='navigation_server', executable='cmd_vel_test_publisher',
            name='cmd_vel_test_publisher', output='screen'),
        Node(
            package='tf2_ros', executable='static_transform_publisher',
            name='map_to_odom', output='screen',
            arguments=[
                '--x', '0', '--y', '0', '--z', '0',
                '--yaw', '0', '--pitch', '0', '--roll', '0',
                '--frame-id', 'map', '--child-frame-id', 'odom']),
        Node(
            package='rviz2', executable='rviz2', name='rviz2',
            arguments=['-d', LaunchConfiguration('rviz_config')],
            output='screen'),
    ])

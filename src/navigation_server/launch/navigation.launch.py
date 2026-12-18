"""Start planning, map verification, and optionally path following."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'pure_pursuit', default_value='true',
            description='Use pure pursuit; false selects the waypoint controller.'),
        DeclareLaunchArgument(
            'publish_cmd_vel', default_value='true',
            description='Start the path-following controller.'),
        Node(
            package='navigation_server', executable='navsrv',
            name='navigation_server', output='screen'),
        Node(
            package='navigation_server', executable='map_verifier_server',
            name='map_verifier_server', output='screen'),
        Node(
            package='navigation_server', executable='cmd_vel_publisher',
            name='cmd_vel_publisher', output='screen',
            condition=IfCondition(LaunchConfiguration('publish_cmd_vel')),
            parameters=[{'pure_pursuit': ParameterValue(
                LaunchConfiguration('pure_pursuit'), value_type=bool)}]),
    ])

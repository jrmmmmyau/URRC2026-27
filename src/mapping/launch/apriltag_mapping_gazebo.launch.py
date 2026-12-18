"""Run the camera-based AprilTag/voxel pipeline using the Gazebo robot."""

import os
import shlex

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    mapping_share = get_package_share_directory('mapping')
    rviz_share = get_package_share_directory('rviz')
    description_share = get_package_share_directory('description')
    perception_share = get_package_share_directory('perception')
    gazebo_share = get_package_share_directory('ros_gz_sim')
    robot_file = os.path.join(description_share, 'urdf', 'basic_robot.urdf')
    sim_time = {'use_sim_time': True}

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('enable_teleop', default_value='true'),
        DeclareLaunchArgument('spawn_x', default_value='0.0'),
        DeclareLaunchArgument('spawn_y', default_value='0.0'),
        DeclareLaunchArgument('spawn_yaw', default_value='0.0'),
        DeclareLaunchArgument(
            'gz_args',
            default_value='-r',
            description='Additional Gazebo arguments, e.g. "-r -s" for server only',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(gazebo_share, 'launch', 'gz_sim.launch.py')),
            launch_arguments={
                'gz_args': [
                    shlex.quote(os.path.join(mapping_share, 'worlds', 'apriltag_mapping.sdf')),
                    ' ', LaunchConfiguration('gz_args'),
                ],
            }.items(),
        ),
        Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            output='screen',
            parameters=[sim_time, {
                'robot_description': ParameterValue(Command([
                    'xacro ', shlex.quote(robot_file),
                    ' camera_width:=1280 camera_height:=720 camera_rate:=10',
                    ' camera_noise:=0.0 camera_world_sensor_system:=true',
                ]), value_type=str),
            }],
        ),
        Node(
            package='ros_gz_sim', executable='create', output='screen',
            arguments=[
                '-world', 'apriltag_mapping', '-topic', 'robot_description',
                '-name', 'melbot', '-x', LaunchConfiguration('spawn_x'),
                '-y', LaunchConfiguration('spawn_y'), '-z', '0.08',
                '-Y', LaunchConfiguration('spawn_yaw'),
            ],
        ),
        Node(
            package='ros_gz_bridge', executable='parameter_bridge',
            name='mapping_gazebo_bridge', output='screen',
            parameters=[sim_time, {
                'config_file': os.path.join(mapping_share, 'config', 'gazebo_bridge.yaml'),
            }],
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(perception_share, 'launch', 'apriltag_detection.launch.py')
            ),
            launch_arguments={
                'use_sim_time': 'true',
                'detector_config': os.path.join(mapping_share, 'config', 'apriltag_gazebo.yaml'),
            }.items(),
        ),
        Node(
            package='perception', executable='tag_observer', name='tag_observer',
            output='screen',
            parameters=[sim_time, {'output_frame': 'camera_link', 'tag_frame_prefix': 'tag_'}],
            remappings=[('detections', '/detections'),
                        ('tag/observations', '/perception/tag/observations')],
        ),
        Node(
            package='apriltag_localization', executable='tag_localizer', name='tag_localizer',
            output='screen', parameters=[
                os.path.join(mapping_share, 'config', 'localization_gazebo.yaml'), sim_time,
            ],
            remappings=[('tag/observations', '/perception/tag/observations')],
        ),
        Node(
            package='mapping', executable='mapping_3d_node', name='mapping_3D',
            output='screen', parameters=[sim_time, {
                'pose_frame': 'camera_link', 'tf_child_frame': 'base_link',
            }],
        ),
        # No IMU/ground-truth odometry TF: map->base_link comes from tag localization.
        Node(
            package='driver', executable='teleop_driver_node', output='screen',
            parameters=[sim_time], condition=IfCondition(LaunchConfiguration('enable_teleop')),
        ),
        Node(
            package='rviz2', executable='rviz2', name='rviz2',
            parameters=[sim_time], condition=IfCondition(LaunchConfiguration('rviz')),
            arguments=['-d', PathJoinSubstitution([rviz_share, 'gazebo_mapping.rviz'])],
        ),
    ])

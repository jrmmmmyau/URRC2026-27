import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, GroupAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetRemap
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    camera_share = get_package_share_directory('realsense2_camera')
    perception_share = get_package_share_directory('perception')

    localization_share = get_package_share_directory('apriltag_localization')

    return LaunchDescription([
        DeclareLaunchArgument(
            'localization_config',
            default_value=os.path.join(localization_share, 'config', 'localization_camera.yaml'),
        ),
        DeclareLaunchArgument('base_frame', default_value='camera_link'),
        DeclareLaunchArgument('tag_frame_prefix', default_value='tag_'),

        DeclareLaunchArgument(
            'color_profile',
            default_value='1280x720x30',
            description='RealSense RGB stream resolution and frame rate',
        ),

        # Start one camera for both AprilTag and 3D mapping.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(camera_share, 'launch', 'rs_launch.py')
            ),
            launch_arguments={
                'camera_namespace': 'camera',
                'camera_name': 'camera',
                'enable_color': 'true',
                'enable_depth': 'true',
                'enable_sync': 'true',
                'rgb_camera.color_profile': LaunchConfiguration('color_profile'),
            }.items(),
        ),

        # Adapt the existing AprilTag detection to the shared camera topics.
        GroupAction([
            SetRemap(
                src='/camera/camera/color/image_raw',
                dst='/camera/camera/color/image_raw',
            ),
            SetRemap(
                src='/camera/camera/color/camera_info',
                dst='/camera/camera/color/camera_info',
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(
                        perception_share, 'launch', 'apriltag_detection.launch.py'
                    )
                ),
            ),
        ]),

        # Convert AprilTag detections into observations in the robot frame.
        Node(
            package='perception',
            executable='tag_observer',
            name='tag_observer',
            output='screen',
            parameters=[{
                'output_frame': ParameterValue(LaunchConfiguration('base_frame'), value_type=str),
                'tag_frame_prefix': ParameterValue(LaunchConfiguration('tag_frame_prefix'), value_type=str),
            }],
            remappings=[
                ('detections', '/detections'),
                ('tag/observations', '/perception/tag/observations'),
            ],
        ),

        # Estimate the robot pose in the global map frame.
        Node(
            package='apriltag_localization',
            executable='tag_localizer',
            name='tag_localizer',
            output='screen',
            parameters=[
                LaunchConfiguration('localization_config'),
                {'base_frame': ParameterValue(LaunchConfiguration('base_frame'), value_type=str)},
            ],
            remappings=[
                ('tag/observations', '/perception/tag/observations'),
                ('tag_pose', '/tag_pose'),

            ],
        ),
        #the mapping node
        Node(
            package='mapping',
            executable='mapping_3d_node',
            name='mapping_3D',
            output='screen',

        )
    ])

#launch teleop in another terminal if neccsary

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch.substitutions import Command, LaunchConfiguration
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pkg_share=get_package_share_directory('description')
    urdf_path=os.path.join(pkg_share, 'urdf', 'basic_robot.urdf')
    ros_gz_sim=get_package_share_directory('ros_gz_sim')
    
    rsp_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': ParameterValue(Command(['xacro ', urdf_path]), value_type=str),
            'use_sim_time': True,
        }]
    )
    
    gazebo=IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(ros_gz_sim, 'launch','gz_sim.launch.py')]),
        launch_arguments={'gz_args':'empty.sdf -r'}.items()
    )
   
    spawn_node=Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic','robot_description','-name','melbot','-x','10','-y','10','-z','0.01'],
        output='screen'
    )
    # convert to gz format
    bridge_node = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/deposition/position/door@std_msgs/msg/Float64]gz.msgs.Double',
            '/deposition/position/base@std_msgs/msg/Float64]gz.msgs.Double',
            '/deposition/position/extension@std_msgs/msg/Float64]gz.msgs.Double',
            '/deposition/position/tip@std_msgs/msg/Float64]gz.msgs.Double',
            '/cmd_pos/extraction_extension@std_msgs/msg/Float64]gz.msgs.Double',
            '/cmd_vel/extraction_chain@std_msgs/msg/Float64]gz.msgs.Double',
            '/cmd_pos/fl_steering@std_msgs/msg/Float64]gz.msgs.Double',
            '/cmd_pos/fr_steering@std_msgs/msg/Float64]gz.msgs.Double',
            '/cmd_pos/rl_steering@std_msgs/msg/Float64]gz.msgs.Double',
            '/cmd_pos/rr_steering@std_msgs/msg/Float64]gz.msgs.Double',
            '/cmd_vel/fl_wheel@std_msgs/msg/Float64]gz.msgs.Double',
            '/cmd_vel/fr_wheel@std_msgs/msg/Float64]gz.msgs.Double',
            '/cmd_vel/rl_wheel@std_msgs/msg/Float64]gz.msgs.Double',
            '/cmd_vel/rr_wheel@std_msgs/msg/Float64]gz.msgs.Double',
            '/world/empty/model/melbot/joint_state@sensor_msgs/msg/JointState[gz.msgs.Model',
            '/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/top_camera/image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/top_camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/top_camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
        ],
        remappings=[
            ('/world/empty/model/melbot/joint_state', '/joint_states'),
            ('/imu','/imu_data')
        ],
        output='screen'
    )

    # run driver code
    driver_node = Node(
        package='driver',
        executable='teleop_driver_node',
        condition=IfCondition(LaunchConfiguration('enable_teleop')),
        output='screen',
        parameters=[{'use_sim_time': True}]
    )

    #run imu
    imu_driver = Node(
        package='imu_driver',
        executable='imu_odom',
        output='screen',
        parameters=[{'use_sim_time': True}]
    )

    deposition_node = Node(
        package='script',
        executable='deposition_coupling',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'enable_teleop', default_value='true',
            description='Start the wheel/steering driver; disable for direct joint tests',
        ),
        rsp_node, gazebo, spawn_node, bridge_node, driver_node, imu_driver,
        deposition_node,
    ])

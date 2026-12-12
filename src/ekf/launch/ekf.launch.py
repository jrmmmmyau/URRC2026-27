from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    sim = {'use_sim_time': True}       # follow Gazebo's clock

    return LaunchDescription([
        # wheels + IMU -> best (v, w); listens on /imu_data and /wheel_odom/twist
        Node(package='ekf', executable='speed_ekf',
             parameters=[sim]),

        # (v, w) -> location, and TF odom -> base_link
        Node(package='ekf', executable='integrate',
             parameters=[sim]),
    ])
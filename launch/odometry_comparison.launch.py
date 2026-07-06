from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    rviz_file = os.path.join(
        get_package_share_directory('my_robot_controller'),
        'rviz',
        'odometry_comparison.rviz'
    )
    
    return LaunchDescription([
        Node(
            package='my_robot_controller',
            executable='imu_simulator',
            name='imu_simulator',
            output='screen'
        ),
        Node(
            package='my_robot_controller',
            executable='encoder_simulator',
            name='encoder_simulator',
            output='screen'
        ),
        Node(
            package='my_robot_controller',
            executable='wheel_odometry_no_check',
            name='wheel_odometry_no_check',
            output='screen'
        ),
        Node(
            package='my_robot_controller',
            executable='sensor_fusion',
            name='sensor_fusion',
            output='screen'
        ),
        Node(
            package='my_robot_controller',
            executable='odometry_comparison',
            name='odometry_comparison',
            output='screen'
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_file]
        ),
    ])
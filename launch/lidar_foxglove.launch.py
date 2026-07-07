from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='my_robot_controller',
            executable='lidar_room_simulator_fixed',
            name='lidar_room_simulator_fixed',
            output='screen'
        ),
        Node(
            package='my_robot_controller',
            executable='lidar_processor_fixed',
            name='lidar_processor_fixed',
            output='screen'
        ),
        Node(
            package='my_robot_controller',
            executable='free_space_detector_foxglove',
            name='free_space_detector_foxglove',
            output='screen'
        ),
        Node(
            package='my_robot_controller',
            executable='nearest_obstacle',
            name='nearest_obstacle',
            output='screen'
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='static_transform_publisher',
            arguments=['0', '0', '0', '0', '0', '0', 'odom', 'laser_link']
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='static_transform_publisher',
            arguments=['0', '0', '0', '0', '0', '0', 'map', 'odom']
        ),
        Node(
            package='foxglove_bridge',
            executable='foxglove_bridge',
            name='foxglove_bridge',
            output='screen',
            parameters=[{'port': 8765, 'address': '0.0.0.0'}]
        ),
    ])
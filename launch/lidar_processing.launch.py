from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='my_robot_controller',
            executable='lidar_room_simulator_fixed',
            name='lidar_room_simulator',
            output='screen'
        ),
        Node(
            package='my_robot_controller',
            executable='lidar_processor_fixed',
            name='lidar_processor',
            output='screen'
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='static_transform_publisher',
            arguments=['0', '0', '0.12', '0', '0', '0', 'base_link', 'laser_link']
        ),
        Node(
            package='foxglove_bridge',
            executable='foxglove_bridge',
            name='foxglove_bridge',
            output='screen',
            parameters=[{'port': 8765, 'address': '0.0.0.0'}]
        ),
    ])
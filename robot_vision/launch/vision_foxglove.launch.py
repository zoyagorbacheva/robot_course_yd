#!/usr/bin/env python3
import os
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import ExecuteProcess

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='robot_vision',
            executable='calibration_simulator',
            name='calibration_simulator',
            output='screen'
        ),
        Node(
            package='robot_vision',
            executable='targeted_detector',
            name='targeted_detector',
            output='screen'
        ),
        Node(
            package='robot_vision',
            executable='object_localizer_markers',
            name='object_localizer_markers',
            output='screen'
        ),
        ExecuteProcess(
            cmd=['ros2', 'run', 'foxglove_bridge', 'foxglove_bridge'],
            output='screen'
        ),
    ])
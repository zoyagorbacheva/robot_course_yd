from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'my_robot_controller'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # Добавляем launch файлы
        (os.path.join('share', package_name, 'launch'), 
        glob('launch/*.launch.py')),
        # URDF файлы
        (os.path.join('share', package_name, 'urdf'), 
        glob('urdf/*.urdf')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'config'), glob('config/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='student',
    maintainer_email='115223735+zoyagorbacheva@users.noreply.github.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
    'console_scripts': [
        'my_first_node = my_robot_controller.my_first_node:main',
        'my_second_node = my_robot_controller.my_second_node:main',
        'robot_news_station = my_robot_controller.robot_news_station:main',
        'smartphone = my_robot_controller.smartphone:main',
        'traffic_light = my_robot_controller.traffic_light:main',
        'car = my_robot_controller.car:main',
        'battery_node = my_robot_controller.battery_node:main',
        'motor_simulator = my_robot_controller.motor_simulator:main',
        'system_monitor = my_robot_controller.system_monitor:main',
        'temperature_sensor = my_robot_controller.temperature_sensor:main',
        'imu_simulator = my_robot_controller.imu_simulator:main',
        'imu_reader = my_robot_controller.imu_reader:main',
        'encoder_simulator = my_robot_controller.encoder_simulator:main',
        'wheel_odometry = my_robot_controller.wheel_odometry:main',
        'lidar_simulator = my_robot_controller.lidar_simulator:main',
        'tof_simulator = my_robot_controller.tof_simulator:main',
        'dtof_lidar_simulator = my_robot_controller.dtof_lidar_simulator:main',
        'static_transform_publisher = my_robot_controller.static_transform_publisher:main',
        'robot_tf_broadcaster = my_robot_controller.robot_tf_broadcaster:main',
        'path_publisher = my_robot_controller.path_publisher:main',
        'odometry_publisher = my_robot_controller.odometry_publisher:main',
        'encoder_error_simulator = my_robot_controller.encoder_error_simulator:main',
        'wheel_error_odometry = my_robot_controller.wheel_error_odometry:main',
        'calibration_helper = my_robot_controller.calibration_helper:main',
        'wheel_odometry_no_check = my_robot_controller.wheel_odometry_no_check:main',
        'slip_detector = my_robot_controller.slip_detector:main',
        'sensor_fusion = my_robot_controller.sensor_fusion:main',
        'imu_simulator_no_noise = my_robot_controller.imu_simulator_no_noise:main',
        'odometry_comparison = my_robot_controller.odometry_comparison:main',
        'lidar_room_simulator = my_robot_controller.lidar_room_simulator:main',
        'free_space_detector = my_robot_controller.free_space_detector:main',
        'lidar_processor = my_robot_controller.lidar_processor:main',
        'lidar_room_simulator_fixed = my_robot_controller.lidar_room_simulator_fixed:main',
        'lidar_processor_fixed = my_robot_controller.lidar_processor_fixed:main',
        'free_space_detector_foxglove = my_robot_controller.free_space_detector_foxglove:main',
        'nearest_obstacle = my_robot_controller.nearest_obstacle:main',
        'slam_world_simulator = my_robot_controller.slam_world_simulator:main',
        'explorer = my_robot_controller.explorer:main',
        'explorer_room = my_robot_controller.explorer_room:main',
        'slam_world_simulator_modified = my_robot_controller.slam_world_simulator_modified:main',
    ],
},
)

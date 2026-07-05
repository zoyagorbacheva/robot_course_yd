# TF2 Guide для робота simple_robot

## Дерево фреймов

map
  └── odom
      └── base_link
          ├── camera_link
          ├── lidar_link
          ├── imu_link
          ├── wheel_left_front_link
          ├── wheel_right_front_link
          ├── wheel_left_back_link
          ├── wheel_right_back_link
          ├── led_front_left_link
          ├── led_front_right_link
          ├── led_back_left_link
          └── led_back_right_link

## Фреймы координат

map - глобальная карта мира, неподвижный
odom - одометрия, начало координат робота, дрейфует
base_link - центр базы робота, движется вместе с роботом
camera_link - камера, статический относительно base_link
lidar_link - лидар, статический относительно base_link
imu_link - IMU сенсор, статический относительно base_link
wheel_*_link - колёса, вращаются
led_*_link - светодиоды, статические относительно base_link

## Команды для работы с tf2

Просмотр дерева фреймов:
ros2 run tf2_tools view_frames

Чтение трансформации между фреймами:
ros2 run tf2_ros tf2_echo base_link camera_link
ros2 run tf2_ros tf2_echo odom base_link

Мониторинг трансформаций:
ros2 run tf2_ros tf2_monitor base_link camera_link

Визуализация в GUI:
ros2 run rqt_tf_tree rqt_tf_tree

## Запуск системы

cd ~/ros2_ws
colcon build --packages-select my_robot_controller --symlink-install
source install/setup.bash
ros2 launch my_robot_controller view_robot.launch.py

## Проверка работы tf2

ros2 run tf2_ros tf2_echo odom base_link

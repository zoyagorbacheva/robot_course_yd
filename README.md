# Мой пакет для ROS 2

## Узлы
- robot_news_station - публикует случайные числа от 1 до 100 в топик /robot_news
- smartphone - подписывается на /robot_news и выводит полученные числа
- traffic_light - публикует цвета светофора RED/YELLOW/GREEN в топик /traffic_light каждые 3 секунды
- car - подписывается на /traffic_light и реагирует на цвета: RED - Остановка, YELLOW - Замедляюсь, GREEN - Еду

## Топики
- /robot_news - тип std_msgs/msg/Int32
- /traffic_light - тип std_msgs/msg/String

## Запуск
cd ~/ros2_ws
colcon build --packages-select my_robot_controller --symlink-install
source install/setup.bash

Терминал 1 (robot_news_station):
ros2 run my_robot_controller robot_news_station

Терминал 2 (smartphone):
source ~/ros2_ws/install/setup.bash
ros2 run my_robot_controller smartphone

Терминал 1 (traffic_light):
ros2 run my_robot_controller traffic_light

Терминал 2 (car):
source ~/ros2_ws/install/setup.bash
ros2 run my_robot_controller car

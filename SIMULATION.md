# Симуляция виртуального робота

## Узлы
- battery_node - симуляция батареи, публикует уровень заряда в процентах
- motor_simulator - симуляция моторов, получает команды движения и публикует состояние
- system_monitor - мониторинг системы, собирает данные со всех узлов и публикует статус
- temperature_sensor - симуляция температуры процессора, публикует температуру в градусах

## Топики
- /battery_level - std_msgs/msg/Float32 - уровень заряда батареи
- /cmd_vel - geometry_msgs/msg/Twist - команды движения
- /motor_state - std_msgs/msg/Bool - состояние моторов (движется или нет)
- /system_status - std_msgs/msg/String - общий статус системы
- /temperature - std_msgs/msg/Float32 - температура процессора

## Схема связей

                    /cmd_vel
                       |
                       v
              +-----------------+
              |                 |
              |  motor_simulator |
              |                 |
              +--------+--------+
                       |
                       | /motor_state
                       |
                       v
+-----------------+    |    +---------------------+
|                 |    |    |                     |
|  battery_node   |    |    |  temperature_sensor |
|                 |    |    |                     |
+--------+--------+    |    +----------+----------+
         |             |               |
         | /battery_level              | /temperature
         |             |               |
         v             v               v
         +-------------+---------------+
         |                             |
         |      system_monitor         |
         |                             |
         +-------------+---------------+
                       |
                       | /system_status
                       |
                       v
                 [общий статус]

## Запуск через launch
cd ~/ros2_ws
colcon build --packages-select my_robot_controller --symlink-install
source install/setup.bash
ros2 launch my_robot_controller robot_simulation.launch.py

## Запуск по отдельности
Терминал 1: ros2 run my_robot_controller battery_node
Терминал 2: ros2 run my_robot_controller motor_simulator
Терминал 3: ros2 run my_robot_controller temperature_sensor
Терминал 4: ros2 run my_robot_controller system_monitor

## Управление роботом
Движение:
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 1.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}"

Остановка:
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}"

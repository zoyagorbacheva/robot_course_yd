# Интеграция прошивки STM32 с ROS 2

## Протокол связи

Команда скорости (Raspberry Pi -> STM32)
Тип 0xA0 (11 байт)

Байт 0: 0x7E (стартовый байт)
Байт 1: 0xA0 (тип сообщения)
Байты 2-5: v_left (float, рад/с)
Байты 6-9: v_right (float, рад/с)
Байт 10: LED (uint8, резерв)
Байт 11: CRC8 (контрольная сумма, полином 0x31)

Телеметрия (STM32 -> Raspberry Pi)
39 байт @ 100 Гц

Байт 0: 0x7E (стартовый байт)
Байты 1-2: accel_x (int16, LSB)
Байты 3-4: accel_y (int16, LSB)
Байты 5-6: accel_z (int16, LSB)
Байты 7-8: gyro_x (int16, LSB)
Байты 9-10: gyro_y (int16, LSB)
Байты 11-12: gyro_z (int16, LSB)
Байты 13-14: mag_x (int16, LSB)
Байты 15-16: mag_y (int16, LSB)
Байты 17-18: mag_z (int16, LSB)
Байты 19-22: pos_left (float, рад)
Байты 23-26: pos_right (float, рад)
Байты 27-30: vel_left (float, рад/с)
Байты 31-34: vel_right (float, рад/с)
Байты 35-36: tof_left (int16, мм)
Байты 37-38: tof_right (int16, мм)

## Схема подключения

Raspberry Pi 5 -> STM32F405RG

GPIO14 (TX) -> PB7 (RX)
GPIO15 (RX) -> PB6 (TX)
GND -> GND

UART: 115200 бод, 8 бит, 1 стоп-бит, без чётности

## Инструкция по запуску

На реальном роботе:

1. Подключить Raspberry Pi к STM32 через UART
2. Загрузить прошивку в STM32
3. Запустить драйвер:

ros2 run my_robot_controller stm32_bridge --ros-args -p serial_port:=/dev/ttyAMA0

В симуляции:

Терминал 1:
socat -d -d pty,raw,echo=0,link=/tmp/ttyV0 pty,raw,echo=0,link=/tmp/ttyV1

Терминал 2:
ros2 run my_robot_controller stm32_simulator

Терминал 3:
ros2 run my_robot_controller stm32_bridge --ros-args -p serial_port:=/tmp/ttyV1

## Troubleshooting

Проблема: Нет связи с STM32
Проверка: ls -la /dev/ttyAMA0
Решение: sudo usermod -a -G dialout $USER

Проблема: Ошибки CRC в телеметрии
Проверка: ros2 topic echo /stm32/diagnostics
Решение: Проверить скорость порта, качество соединения

Проблема: Робот не едет
Проверка: ros2 topic echo /cmd_vel
Решение: Проверить публикацию команд, состояние моторов

Проблема: Порт занят
Проверка: sudo lsof /dev/ttyAMA0
Решение: sudo kill -9 PID

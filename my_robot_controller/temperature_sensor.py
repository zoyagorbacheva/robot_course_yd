#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, Bool


class TemperatureSensor(Node):
    def __init__(self):
        super().__init__('temperature_sensor')
        self.temperature = 25.0
        self.is_moving = False

        self.temperature_publisher = self.create_publisher(
            Float32,
            '/temperature',
            10
        )

        self.motor_subscriber = self.create_subscription(
            Bool,
            '/motor_state',
            self.motor_state_callback,
            10
        )

        self.timer = self.create_timer(2.0, self.update_temperature)
        self.get_logger().info('Датчик температуры запущен - Начальная: 25°C')

    def motor_state_callback(self, msg):
        self.is_moving = msg.data
        if self.is_moving:
            self.get_logger().info('Робот движется - нагрев процессора')
        else:
            self.get_logger().info('Робот остановлен - охлаждение процессора')

    def update_temperature(self):
        if self.is_moving:
            self.temperature += 2.0
            self.get_logger().info(f'Движение - Температура: {self.temperature:.1f}°C')
        else:
            self.temperature -= 1.0
            self.get_logger().info(f'Покой - Температура: {self.temperature:.1f}°C')

        self.temperature = max(25.0, min(80.0, self.temperature))

        if self.temperature > 70.0:
            self.get_logger().warn(f'ПЕРЕГРЕВ! {self.temperature:.1f}°C - Снизьте нагрузку!')
        elif self.temperature > 60.0:
            self.get_logger().warn(f'Температура повышена: {self.temperature:.1f}°C')

        msg = Float32()
        msg.data = self.temperature
        self.temperature_publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = TemperatureSensor()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
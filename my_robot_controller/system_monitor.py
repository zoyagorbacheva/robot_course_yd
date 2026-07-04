#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, Bool, String


class SystemMonitor(Node):
    def __init__(self):
        super().__init__('system_monitor')
        self.battery_level = 100.0
        self.is_moving = False
        self.temperature = 25.0

        self.battery_sub = self.create_subscription(
            Float32, '/battery_level', self.battery_callback, 10)
        self.motor_sub = self.create_subscription(
            Bool, '/motor_state', self.motor_callback, 10)
        self.temperature_sub = self.create_subscription(
            Float32, '/temperature', self.temperature_callback, 10)
        self.status_pub = self.create_publisher(
            String, '/system_status', 10)
        self.timer = self.create_timer(3.0, self.publish_status)
        self.get_logger().info('System Monitor started')

    def battery_callback(self, msg):
        self.battery_level = msg.data

    def motor_callback(self, msg):
        self.is_moving = msg.data

    def temperature_callback(self, msg):
        self.temperature = msg.data

    def publish_status(self):
        if self.battery_level < 5.0:
            status = "КРИТИЧЕСКАЯ ОШИБКА - Отключение системы"
        elif self.battery_level < 20.0:
            status = f"ПРЕДУПРЕЖДЕНИЕ - Низкий заряд батареи ({self.battery_level:.1f}%)"
        else:
            status = f"Батарея: {self.battery_level:.1f}%"

        if self.temperature > 75.0:
            status += f" | КРИТИЧЕСКАЯ ТЕМПЕРАТУРА {self.temperature:.1f}°C!"
            self.get_logger().error(f'КРИТИЧЕСКАЯ ТЕМПЕРАТУРА! {self.temperature:.1f}°C')
        elif self.temperature > 70.0:
            status += f" | ПЕРЕГРЕВ {self.temperature:.1f}°C"
            self.get_logger().warn(f'ПЕРЕГРЕВ! {self.temperature:.1f}°C')
        else:
            status += f" | Температура: {self.temperature:.1f}°C"

        if self.is_moving:
            status += " | Движение"
        else:
            status += " | Остановлен"

        msg = String()
        msg.data = status
        self.status_pub.publish(msg)
        self.get_logger().info(f'Статус: {status}')


def main(args=None):
    rclpy.init(args=args)
    node = SystemMonitor()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
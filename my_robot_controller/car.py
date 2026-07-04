#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class Car(Node):
    def __init__(self):
        super().__init__('car')
        self.subscriber_ = self.create_subscription(
            String,
            '/traffic_light',
            self.callback,
            10
        )
        self.get_logger().info('Машина запущена!')

    def callback(self, msg):
        color = msg.data
        if color == 'RED':
            self.get_logger().info('Остановка!')
        elif color == 'YELLOW':
            self.get_logger().info('Замедляюсь...')
        elif color == 'GREEN':
            self.get_logger().info('Еду!')


def main(args=None):
    rclpy.init(args=args)
    node = Car()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
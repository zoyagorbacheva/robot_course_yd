#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32  


class Smartphone(Node):
    def __init__(self):
        super().__init__('smartphone')
        self.subscriber_ = self.create_subscription(
            Int32,  
            'robot_news',
            self.callback_news,
            10
        )
        self.get_logger().info('Smartphone готов принимать числа!')

    def callback_news(self, msg):
        self.get_logger().info(f'📱 Получено число: {msg.data}')


def main(args=None):
    rclpy.init(args=args)
    node = Smartphone()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import time

class MyFirstNode(Node):
    """Мой первый узел ROS 2"""

    def __init__(self):
        super().__init__('my_first_node')
        self.get_logger().info('Привет из ROS 2!')

        self.counter = 0
        self.create_timer(0.5, self.timer_callback)

    def timer_callback(self):
        self.counter += 1
        current_time = time.strftime('%Y-%m-%d %H:%M:%S')
        self.get_logger().info(f'Таймер сработал {self.counter}, текущее время: {current_time}')

def main(args=None):
    rclpy.init(args=args)
    node = MyFirstNode()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()
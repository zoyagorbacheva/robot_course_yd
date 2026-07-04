#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class TrafficLight(Node):
    def __init__(self):
        super().__init__('traffic_light')
        self.publisher_ = self.create_publisher(String, '/traffic_light', 10)
        self.colors = ['RED', 'YELLOW', 'GREEN']
        self.index = 0
        self.timer = self.create_timer(3.0, self.publish_color)
        self.get_logger().info('Светофор запущен!')

    def publish_color(self):
        color = self.colors[self.index]
        msg = String()
        msg.data = color
        self.publisher_.publish(msg)
        self.get_logger().info(f'Цвет: {color}')
        self.index = (self.index + 1) % len(self.colors)


def main(args=None):
    rclpy.init(args=args)
    node = TrafficLight()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
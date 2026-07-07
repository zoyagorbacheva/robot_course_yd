#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32
import math


class NearestObstacle(Node):
    def __init__(self):
        super().__init__('nearest_obstacle')
        
        self.sub = self.create_subscription(LaserScan, '/scan', self.callback, 10)
        self.pub = self.create_publisher(Float32, '/nearest_distance', 10)
        
        self.get_logger().info('Nearest Obstacle started')
    
    def callback(self, msg):
        min_dist = float('inf')
        for r in msg.ranges:
            if math.isfinite(r) and 0.1 < r < 10.0:
                if r < min_dist:
                    min_dist = r
        
        if min_dist == float('inf'):
            min_dist = 0.0
        
        pub_msg = Float32()
        pub_msg.data = min_dist
        self.pub.publish(pub_msg)


def main(args=None):
    rclpy.init(args=args)
    node = NearestObstacle()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Vector3
import math


class FreeSpaceDetectorFoxglove(Node):
    def __init__(self):
        super().__init__('free_space_detector_foxglove')
        self.sub = self.create_subscription(LaserScan, '/scan', self.callback, 10)
        self.pub = self.create_publisher(Vector3, '/free_direction', 10)
        self.get_logger().info('Free Space Detector for Foxglove started')
    
    def callback(self, msg):
        best_start = 0
        best_end = 0
        best_size = 0
        in_gap = False
        start = 0
        
        for i, r in enumerate(msg.ranges):
            if r > 1.0 and math.isfinite(r):
                if not in_gap:
                    start = i
                    in_gap = True
            else:
                if in_gap:
                    size = i - start
                    if size > best_size:
                        best_size = size
                        best_start = start
                        best_end = i
                    in_gap = False
        
        if in_gap:
            size = len(msg.ranges) - start
            if size > best_size:
                best_size = size
                best_start = start
                best_end = len(msg.ranges)
        
        if best_size > 0:
            center = (best_start + best_end) // 2
            angle = msg.angle_min + center * msg.angle_increment
            min_dist = min(msg.ranges[best_start:best_end])
            
            v = Vector3()
            v.x = angle
            v.y = min_dist if math.isfinite(min_dist) else 0.0
            v.z = best_size * msg.angle_increment
            self.pub.publish(v)


def main(args=None):
    rclpy.init(args=args)
    node = FreeSpaceDetectorFoxglove()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Vector3
import math


class FreeSpaceDetector(Node):
    def __init__(self):
        super().__init__('free_space_detector')
        
        self.subscription = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            10
        )
        
        self.publisher = self.create_publisher(
            Vector3,
            '/free_direction',
            10
        )
        
        self.get_logger().info('Free Space Detector started')
    
    def scan_callback(self, msg):
        ranges = msg.ranges
        angle_min = msg.angle_min
        angle_increment = msg.angle_increment
        range_max = msg.range_max
        
        n = len(ranges)
        
        max_gap_start = 0
        max_gap_end = 0
        max_gap_size = 0
        
        current_start = 0
        in_gap = False
        
        # Ищем сектора, где расстояние > 1.0 м (свободное пространство)
        for i in range(n):
            if ranges[i] > 1.0 and math.isfinite(ranges[i]):
                if not in_gap:
                    current_start = i
                    in_gap = True
            else:
                if in_gap:
                    gap_size = i - current_start
                    if gap_size > max_gap_size:
                        max_gap_size = gap_size
                        max_gap_start = current_start
                        max_gap_end = i
                    in_gap = False
        
        if in_gap:
            gap_size = n - current_start
            if gap_size > max_gap_size:
                max_gap_size = gap_size
                max_gap_start = current_start
                max_gap_end = n
        
        if max_gap_size > 0:
            center_idx = (max_gap_start + max_gap_end) // 2
            angle = angle_min + center_idx * angle_increment
            
            min_dist = float('inf')
            for i in range(max_gap_start, max_gap_end):
                if ranges[i] < min_dist:
                    min_dist = ranges[i]
            
            msg_out = Vector3()
            msg_out.x = angle
            msg_out.y = min_dist if min_dist != float('inf') else 0.0
            msg_out.z = max_gap_size * angle_increment
            
            self.publisher.publish(msg_out)
            
            self.get_logger().info(
                f'Free direction: angle={angle:.2f} rad, '
                f'distance={msg_out.y:.2f} m, width={msg_out.z:.2f} rad'
            )
        else:
            msg_out = Vector3()
            msg_out.x = 0.0
            msg_out.y = 0.0
            msg_out.z = 0.0
            self.publisher.publish(msg_out)
            self.get_logger().warn('No free space found!')


def main(args=None):
    rclpy.init(args=args)
    node = FreeSpaceDetector()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
import math


class LidarRoomSimulator(Node):
    def __init__(self):
        super().__init__('lidar_room_simulator')
        
        self.publisher = self.create_publisher(LaserScan, '/scan', 10)
        self.subscription = self.create_subscription(
            Twist, '/cmd_vel', self.cmd_callback, 10
        )
        
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        
        self.timer = self.create_timer(0.1, self.publish_scan)
        self.get_logger().info('Lidar Room Simulator started')
        self.get_logger().info('Room size: 5x5 meters')
    
    def cmd_callback(self, msg):
        dt = 0.1
        self.x += msg.linear.x * dt * math.cos(self.theta)
        self.y += msg.linear.x * dt * math.sin(self.theta)
        self.theta += msg.angular.z * dt
    
    def publish_scan(self):
        scan = LaserScan()
        scan.header.stamp = self.get_clock().now().to_msg()
        scan.header.frame_id = 'laser_link'
        
        scan.angle_min = -math.pi
        scan.angle_max = math.pi
        scan.angle_increment = 2 * math.pi / 720
        scan.scan_time = 0.1
        scan.range_min = 0.1
        scan.range_max = 10.0
        
        ranges = []
        for i in range(720):
            angle = scan.angle_min + i * scan.angle_increment
            global_angle = angle + self.theta
            
            dist = float('inf')
            
            # Левая стена (x = -2.5)
            if math.cos(global_angle) < 0:
                d = (-2.5 - self.x) / math.cos(global_angle)
                if d > 0.1 and d < dist:
                    dist = d
            
            # Правая стена (x = 2.5)
            if math.cos(global_angle) > 0:
                d = (2.5 - self.x) / math.cos(global_angle)
                if d > 0.1 and d < dist:
                    dist = d
            
            # Нижняя стена (y = -2.5)
            if math.sin(global_angle) < 0:
                d = (-2.5 - self.y) / math.sin(global_angle)
                if d > 0.1 and d < dist:
                    dist = d
            
            # Верхняя стена (y = 2.5)
            if math.sin(global_angle) > 0:
                d = (2.5 - self.y) / math.sin(global_angle)
                if d > 0.1 and d < dist:
                    dist = d
            
            if math.isinf(dist) or dist > scan.range_max:
                ranges.append(float('inf'))
            else:
                ranges.append(dist)
        
        scan.ranges = ranges
        self.publisher.publish(scan)


def main(args=None):
    rclpy.init(args=args)
    node = LidarRoomSimulator()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
import math


class LidarRoomSimulatorFoxglove(Node):
    def __init__(self):
        super().__init__('lidar_room_simulator_foxglove')
        
        self.pub = self.create_publisher(LaserScan, '/scan', 10)
        self.sub = self.create_subscription(Twist, '/cmd_vel', self.cmd_callback, 10)
        
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        
        self.timer = self.create_timer(0.1, self.publish_scan)
        self.get_logger().info('Lidar Room Simulator for Foxglove started')
    
    def cmd_callback(self, msg):
        dt = 0.1
        self.x += msg.linear.x * dt * math.cos(self.theta)
        self.y += msg.linear.x * dt * math.sin(self.theta)
        self.theta += msg.angular.z * dt
    
    def publish_scan(self):
        scan = LaserScan()
        scan.header.stamp = self.get_clock().now().to_msg()
        scan.header.frame_id = 'odom'
        scan.angle_min = -math.pi
        scan.angle_max = math.pi
        scan.angle_increment = 2 * math.pi / 720
        scan.scan_time = 0.1
        scan.range_min = 0.1
        scan.range_max = 10.0
        
        ranges = []
        for i in range(720):
            angle = scan.angle_min + i * scan.angle_increment
            ga = angle + self.theta
            dist = float('inf')
            
            # Стены
            if math.cos(ga) < 0:
                d = (-2.5 - self.x) / math.cos(ga)
                if d > 0.1: dist = min(dist, d)
            if math.cos(ga) > 0:
                d = (2.5 - self.x) / math.cos(ga)
                if d > 0.1: dist = min(dist, d)
            if math.sin(ga) < 0:
                d = (-2.5 - self.y) / math.sin(ga)
                if d > 0.1: dist = min(dist, d)
            if math.sin(ga) > 0:
                d = (2.5 - self.y) / math.sin(ga)
                if d > 0.1: dist = min(dist, d)
            
            # Препятствие
            ox, oy = 0.8, 0.8
            dx = ox - self.x
            dy = oy - self.y
            do = math.sqrt(dx*dx + dy*dy)
            oa = math.atan2(dy, dx) - self.theta
            if abs(angle - oa) < 0.15:
                d = do - 0.3
                if d > 0.1: dist = min(dist, d)
            
            ranges.append(dist if math.isfinite(dist) and dist < 10.0 else float('inf'))
        
        scan.ranges = ranges
        self.pub.publish(scan)


def main(args=None):
    rclpy.init(args=args)
    node = LidarRoomSimulatorFoxglove()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
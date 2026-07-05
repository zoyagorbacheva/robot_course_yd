#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Range
from geometry_msgs.msg import Twist
import math


class DtofLidarSimulator(Node):
    def __init__(self):
        super().__init__('dtof_lidar_simulator')
        
        self.linear_vel = 0.0
        self.angular_vel = 0.0
        
        self.left_distance = 5.0
        self.right_distance = 5.0
        
        self.left_pub = self.create_publisher(Range, '/dtof/left', 10)
        self.right_pub = self.create_publisher(Range, '/dtof/right', 10)
        
        self.cmd_sub = self.create_subscription(Twist, '/cmd_vel', self.cmd_callback, 10)
        
        self.timer = self.create_timer(0.01, self.publish_dtof)
        
        self.get_logger().info('DTOF Lidar Simulator started (100 Hz)')
    
    def cmd_callback(self, msg):
        self.linear_vel = msg.linear.x
        self.angular_vel = msg.angular.z
    
    def publish_dtof(self):
        dt = 0.01
        
        if self.linear_vel > 0:
            self.left_distance -= 0.5 * dt
            self.right_distance -= 0.5 * dt
        elif self.linear_vel < 0:
            self.left_distance += 0.5 * dt
            self.right_distance += 0.5 * dt
        
        if self.angular_vel > 0:
            self.left_distance -= 0.3 * dt
            self.right_distance += 0.3 * dt
        elif self.angular_vel < 0:
            self.left_distance += 0.3 * dt
            self.right_distance -= 0.3 * dt
        
        self.left_distance = max(0.05, min(10.0, self.left_distance))
        self.right_distance = max(0.05, min(10.0, self.right_distance))
        
        left_msg = Range()
        left_msg.header.stamp = self.get_clock().now().to_msg()
        left_msg.header.frame_id = 'dtof_left_link'
        left_msg.radiation_type = Range.INFRARED
        left_msg.field_of_view = 0.15
        left_msg.min_range = 0.05
        left_msg.max_range = 10.0
        left_msg.range = self.left_distance
        self.left_pub.publish(left_msg)
        
        right_msg = Range()
        right_msg.header.stamp = self.get_clock().now().to_msg()
        right_msg.header.frame_id = 'dtof_right_link'
        right_msg.radiation_type = Range.INFRARED
        right_msg.field_of_view = 0.15
        right_msg.min_range = 0.05
        right_msg.max_range = 10.0
        right_msg.range = self.right_distance
        self.right_pub.publish(right_msg)


def main(args=None):
    rclpy.init(args=args)
    node = DtofLidarSimulator()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
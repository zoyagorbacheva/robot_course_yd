#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32MultiArray
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
import math


class WheelOdometryNoCheck(Node):
    def __init__(self):
        super().__init__('wheel_odometry_no_check')
        
        self.counts_per_rev = 16384
        self.wheel_diameter = 0.065
        self.wheel_base = 0.25
        self.wheel_circumference = math.pi * self.wheel_diameter
        
        self.prev_counts = [0, 0, 0, 0]
        self.first_reading = True
        
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.total_distance = 0.0
        
        self.encoder_sub = self.create_subscription(
            Int32MultiArray, '/encoders/raw', self.encoder_callback, 10)
        
        self.odom_pub = self.create_publisher(
            Odometry, '/odom/wheel', 10)
        
        # Добавляем TF broadcaster
        self.tf_broadcaster = TransformBroadcaster(self)
        
        self.get_logger().info('Wheel Odometry No Check started')
    
    def encoder_callback(self, msg):
        counts = list(msg.data)
        
        if self.first_reading:
            self.prev_counts = counts
            self.first_reading = False
            return
        
        delta_left = ((counts[0] - self.prev_counts[0]) + 
                      (counts[1] - self.prev_counts[1])) / 2.0
        delta_right = ((counts[2] - self.prev_counts[2]) + 
                       (counts[3] - self.prev_counts[3])) / 2.0
        
        dist_left = (delta_left / self.counts_per_rev) * self.wheel_circumference
        dist_right = (delta_right / self.counts_per_rev) * self.wheel_circumference
        
        dist_center = (dist_left + dist_right) / 2.0
        delta_theta = (dist_right - dist_left) / self.wheel_base
        
        self.x += dist_center * math.cos(self.theta + delta_theta / 2.0)
        self.y += dist_center * math.sin(self.theta + delta_theta / 2.0)
        self.theta += delta_theta
        self.total_distance += abs(dist_center)
        
        self.theta = math.atan2(math.sin(self.theta), math.cos(self.theta))
        
        self.publish_odometry()
        self.publish_tf()
        self.prev_counts = counts
    
    def publish_odometry(self):
        odom = Odometry()
        odom.header.stamp = self.get_clock().now().to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0
        
        odom.pose.pose.orientation.w = math.cos(self.theta / 2.0)
        odom.pose.pose.orientation.z = math.sin(self.theta / 2.0)
        
        self.odom_pub.publish(odom)
    
    def publish_tf(self):
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'
        
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.translation.z = 0.0
        
        t.transform.rotation.w = math.cos(self.theta / 2.0)
        t.transform.rotation.z = math.sin(self.theta / 2.0)
        
        self.tf_broadcaster.sendTransform(t)


def main(args=None):
    rclpy.init(args=args)
    node = WheelOdometryNoCheck()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
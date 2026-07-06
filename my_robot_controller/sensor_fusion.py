#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry
import math
import numpy as np


class SensorFusion(Node):
    def __init__(self):
        super().__init__('sensor_fusion')
        
        # alpha = 0.80 (80% гироскоп, 20% энкодеры)
        self.declare_parameter('alpha', 0.94)
        self.alpha = self.get_parameter('alpha').value

        self.theta_gyro = 0.0
        self.theta_encoders = 0.0
        self.theta_fused = 0.0
        self.gyro_initialized = False
        
        self.errors = []
        self.max_errors = 100
        self.last_time = None
        self.count = 0
        self.odom_count = 0

        self.imu_sub = self.create_subscription(
            Imu, '/imu/data', self.imu_callback, 10)
        self.odom_sub = self.create_subscription(
            Odometry, '/odom/wheel', self.odom_callback, 10)
        self.fused_pub = self.create_publisher(
            Odometry, '/odom/fused', 10)
        
        self.get_logger().info(f'Sensor Fusion started with alpha={self.alpha}')

    def imu_callback(self, msg):
        if self.last_time is None:
            self.last_time = self.get_clock().now()
            return
        
        dt = (self.get_clock().now() - self.last_time).nanoseconds / 1e9
        if dt > 0.001 and dt < 0.05:
            self.theta_gyro += msg.angular_velocity.z * dt
        self.last_time = self.get_clock().now()

    def odom_callback(self, msg):
        self.odom_count += 1
        q = msg.pose.pose.orientation
        self.theta_encoders = math.atan2(
            2 * (q.w * q.z + q.x * q.y),
            1 - 2 * (q.y**2 + q.z**2)
        )
        
        if not self.gyro_initialized:
            self.theta_gyro = self.theta_encoders
            self.gyro_initialized = True
            self.get_logger().info(f'GYRO initialized to {math.degrees(self.theta_encoders):.1f}°')

        # Комплементарный фильтр
        self.theta_fused = self.alpha * self.theta_gyro + (1 - self.alpha) * self.theta_encoders
        
        if self.odom_count % 100 == 0:
            diff_deg = math.degrees(self.theta_gyro - self.theta_encoders)
            self.get_logger().info(f'DIFF: {diff_deg:.2f}°, alpha={self.alpha}')
        
        self.count += 1
        if self.count % 10 == 0:
            error = abs(self.theta_fused - self.theta_encoders)
            self.errors.append(error)
            if len(self.errors) > self.max_errors:
                self.errors.pop(0)
            
            if len(self.errors) > 5:
                rms_error = math.sqrt(np.mean(np.square(self.errors)))
                self.get_logger().info(f'Fusion RMS error: {rms_error:.4f} rad')

        self.publish_fused_odometry(msg)
    
    def publish_fused_odometry(self, odom_msg):
        fused = Odometry()
        fused.header.stamp = self.get_clock().now().to_msg()
        fused.header.frame_id = 'odom'
        fused.child_frame_id = 'base_link'
        
        fused.pose.pose.position.x = odom_msg.pose.pose.position.x
        fused.pose.pose.position.y = odom_msg.pose.pose.position.y
        fused.pose.pose.position.z = 0.0
        
        fused.pose.pose.orientation.w = math.cos(self.theta_fused / 2.0)
        fused.pose.pose.orientation.z = math.sin(self.theta_fused / 2.0)
        
        self.fused_pub.publish(fused)


def main(args=None):
    rclpy.init(args=args)
    node = SensorFusion()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
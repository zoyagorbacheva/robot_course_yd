#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from geometry_msgs.msg import Twist
import math
import random


class ImuSimulator(Node):
    def __init__(self):
        super().__init__('imu_simulator')
        
        self.angular_velocity = 0.0
        self.yaw = 0.0
        
        # Очень маленький bias (0.0005 рад/с ≈ 0.03°/с)
        self.gyro_bias = 0.0005
        
        self.imu_publisher = self.create_publisher(
            Imu,
            '/imu/data',
            10
        )
        
        self.cmd_subscriber = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.cmd_vel_callback,
            10
        )
        
        self.timer = self.create_timer(0.01, self.publish_imu_data)
        
        self.get_logger().info('IMU Simulator started')
        self.get_logger().info('Publishing at 100 Hz on /imu/data')
    
    def cmd_vel_callback(self, msg):
        self.angular_velocity = msg.angular.z
    
    def publish_imu_data(self):
        dt = 0.01
        
        gyro_z = self.angular_velocity + self.gyro_bias
        
        gyro_noise = random.gauss(0, 0.0005)
        gyro_z += gyro_noise
        
        self.yaw += gyro_z * dt
        self.yaw = math.atan2(math.sin(self.yaw), math.cos(self.yaw))
        
        accel_z = 9.81
        
        q_w = math.cos(self.yaw / 2.0)
        q_z = math.sin(self.yaw / 2.0)
        
        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'imu_link'
        
        msg.orientation.w = q_w
        msg.orientation.x = 0.0
        msg.orientation.y = 0.0
        msg.orientation.z = q_z
        
        msg.angular_velocity.x = 0.0
        msg.angular_velocity.y = 0.0
        msg.angular_velocity.z = gyro_z
        
        msg.linear_acceleration.x = 0.0
        msg.linear_acceleration.y = 0.0
        msg.linear_acceleration.z = accel_z
        
        self.imu_publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = ImuSimulator()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
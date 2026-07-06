#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry
import math


class SlipDetector(Node):
    def __init__(self):
        super().__init__('slip_detector')
        
        self.imu_accel = 0.0
        self.odom_accel = 0.0
        self.slip_events = 0
        self.total_time = 0.0
        self.slip_time = 0.0
        self.last_update = self.get_clock().now()
        self.first_reading = True
        
        self.imu_sub = self.create_subscription(
            Imu,
            '/imu/data',
            self.imu_callback,
            10
        )
        
        self.odom_sub = self.create_subscription(
            Odometry,
            '/odom/wheel',
            self.odom_callback,
            10
        )
        
        self.slip_pub = self.create_publisher(
            String,
            '/slip_stats',
            10
        )
        
        self.timer = self.create_timer(1.0, self.publish_stats)
        self.get_logger().info('Slip Detector started')
    
    def imu_callback(self, msg):
        accel = msg.linear_acceleration
        self.imu_accel = math.sqrt(accel.x**2 + accel.y**2 + accel.z**2)
    
    def odom_callback(self, msg):
        accel = msg.twist.twist.linear
        self.odom_accel = math.sqrt(accel.x**2 + accel.y**2 + accel.z**2)
        
        now = self.get_clock().now()
        if self.first_reading:
            self.last_update = now
            self.first_reading = False
            return
        
        dt = (now - self.last_update).nanoseconds / 1e9
        self.total_time += dt
        
        if abs(self.odom_accel - self.imu_accel) > 0.5:
            self.slip_events += 1
            self.slip_time += dt
            self.get_logger().warn(
                f'SLIP DETECTED! Event #{self.slip_events} | '
                f'Odom: {self.odom_accel:.3f} m/s², IMU: {self.imu_accel:.3f} m/s²'
            )
        
        self.last_update = now
    
    def publish_stats(self):
        if self.total_time > 0:
            slip_percent = (self.slip_time / self.total_time) * 100.0
        else:
            slip_percent = 0.0
        
        msg = String()
        msg.data = f'Slip events: {self.slip_events}, Slip time: {slip_percent:.1f}%'
        self.slip_pub.publish(msg)
        self.get_logger().info(f'Stats: {msg.data}')


def main(args=None):
    rclpy.init(args=args)
    node = SlipDetector()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
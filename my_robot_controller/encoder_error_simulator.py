#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Int32MultiArray
from nav_msgs.msg import Odometry
import math
import random


class EncoderErrorSimulator(Node):
    def __init__(self):
        super().__init__('encoder_error_simulator')
        
        self.counts_per_rev = 16384
        self.wheel_diameter_nominal = 0.065
        self.wheel_base_nominal = 0.25
        
        self.diameter_error = 0.05
        self.base_error = 0.03
        
        # РЕАЛЬНЫЕ параметры (это физика робота)
        self.wheel_diameter_real = self.wheel_diameter_nominal * (1 + self.diameter_error)
        self.wheel_base_real = self.wheel_base_nominal * (1 + self.base_error)
        self.wheel_circumference_real = math.pi * self.wheel_diameter_real
        
        # Реальное положение робота
        self.real_x = 0.0
        self.real_y = 0.0
        self.real_theta = 0.0
        
        self.encoder_counts = [0, 0, 0, 0]
        self.linear_vel = 0.0
        self.angular_vel = 0.0
        
        self.cmd_subscriber = self.create_subscription(
            Twist, '/cmd_vel', self.cmd_vel_callback, 10)
        
        self.encoder_publisher = self.create_publisher(
            Int32MultiArray, '/encoders/raw', 10)
        
        # Публикуем РЕАЛЬНОЕ положение (для калибратора)
        self.real_odom_pub = self.create_publisher(
            Odometry, '/real_odom', 10)
        
        self.timer = self.create_timer(0.01, self.update_encoders)
        
        self.get_logger().info('Encoder Error Simulator started')
        self.get_logger().info(f'Nominal diameter: {self.wheel_diameter_nominal*1000:.1f} mm')
        self.get_logger().info(f'Real diameter: {self.wheel_diameter_real*1000:.1f} mm (error: {self.diameter_error*100:.1f}%)')
        self.get_logger().info(f'Nominal wheelbase: {self.wheel_base_nominal*1000:.1f} mm')
        self.get_logger().info(f'Real wheelbase: {self.wheel_base_real*1000:.1f} mm (error: {self.base_error*100:.1f}%)')
    
    def cmd_vel_callback(self, msg):
        self.linear_vel = msg.linear.x
        self.angular_vel = msg.angular.z
    
    def update_encoders(self):
        dt = 0.01
        
        # Обновляем РЕАЛЬНОЕ положение
        v_left = self.linear_vel - (self.angular_vel * self.wheel_base_real / 2.0)
        v_right = self.linear_vel + (self.angular_vel * self.wheel_base_real / 2.0)
        
        dist_left = v_left * dt
        dist_right = v_right * dt
        
        dist_center = (dist_left + dist_right) / 2.0
        delta_theta = (dist_right - dist_left) / self.wheel_base_real
        
        self.real_x += dist_center * math.cos(self.real_theta + delta_theta / 2.0)
        self.real_y += dist_center * math.sin(self.real_theta + delta_theta / 2.0)
        self.real_theta += delta_theta
        
        # Публикуем РЕАЛЬНУЮ одометрию
        real_odom = Odometry()
        real_odom.header.stamp = self.get_clock().now().to_msg()
        real_odom.header.frame_id = 'odom'
        real_odom.child_frame_id = 'base_link'
        real_odom.pose.pose.position.x = self.real_x
        real_odom.pose.pose.position.y = self.real_y
        real_odom.pose.pose.position.z = 0.0
        real_odom.pose.pose.orientation.w = math.cos(self.real_theta / 2.0)
        real_odom.pose.pose.orientation.z = math.sin(self.real_theta / 2.0)
        self.real_odom_pub.publish(real_odom)
        
        # Публикуем энкодеры (с НОМИНАЛЬНЫМ диаметром для одометрии)
        delta_left = round((dist_left / self.wheel_circumference_real) * self.counts_per_rev)
        delta_right = round((dist_right / self.wheel_circumference_real) * self.counts_per_rev)
        
        self.encoder_counts[0] += delta_left
        self.encoder_counts[1] += delta_left
        self.encoder_counts[2] += delta_right
        self.encoder_counts[3] += delta_right
        
        msg = Int32MultiArray()
        msg.data = self.encoder_counts.copy()
        self.encoder_publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = EncoderErrorSimulator()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
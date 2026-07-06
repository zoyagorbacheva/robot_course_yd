#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import math
import os


class CalibrationHelper(Node):
    def __init__(self):
        super().__init__('calibration_helper')
        
        self.wheel_diameter_nominal = 0.065
        self.wheel_base_nominal = 0.25
        
        self.start_real_x = None
        self.start_real_y = None
        self.start_real_theta = None
        self.real_total_angle = 0.0
        self.real_prev_theta = None
        self.angle_reached = False
        
        self.real_distance = 0.0
        self.odom_reading = 0.0
        
        self.odom_start_x = None
        self.odom_start_y = None
        self.odom_start_theta = None
        self.odom_prev_theta = None
        self.odom_total_angle = 0.0
        self.odom_actual_degrees = 0.0
        self.odom_angle_saved = False
        
        self.distance_result = None
        self.angle_result = None
        self.step = 0
        
        self.real_odom_sub = self.create_subscription(
            Odometry,
            '/real_odom',
            self.real_odom_callback,
            10
        )
        
        self.odom_sub = self.create_subscription(
            Odometry,
            '/odom/wheel',
            self.odom_callback,
            10
        )
        
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        
        self.get_logger().info('Calibration Helper started')
        self.calibrate_distance()
    
    def real_odom_callback(self, msg):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        theta = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
        
        if not hasattr(self, 'calibrating') or not self.calibrating:
            return
        
        if self.calib_type == 'distance':
            if self.start_real_x is None:
                self.start_real_x = x
                self.start_real_y = y
                self.get_logger().info(f'Real start: ({x:.3f}, {y:.3f})')
                return
            
            self.real_distance = math.sqrt((x - self.start_real_x)**2 + (y - self.start_real_y)**2)
            
            if self.real_distance >= 2.0:
                self.calibrating = False
                self.calc_distance()
        
        elif self.calib_type == 'angle':
            if self.start_real_theta is None:
                self.start_real_theta = theta
                self.real_prev_theta = theta
                self.real_total_angle = 0.0
                self.angle_reached = False
                self.get_logger().info(f'Real start angle: {math.degrees(theta):.1f}°')
                return
            
            delta = theta - self.real_prev_theta
            if delta > math.pi:
                delta -= 2 * math.pi
            elif delta < -math.pi:
                delta += 2 * math.pi
            
            self.real_total_angle += delta
            self.real_prev_theta = theta
            
            deg = math.degrees(self.real_total_angle)
            if abs(deg) % 10 < 1:
                self.get_logger().info(f'Real total angle: {deg:.1f}°')
            
            if abs(self.real_total_angle) >= 2 * math.pi and not self.angle_reached:
                self.angle_reached = True
                self.calibrating = False
                self.calc_angle()
    
    def odom_callback(self, msg):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        theta = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
        
        if self.odom_start_x is None:
            self.odom_start_x = x
            self.odom_start_y = y
            self.odom_start_theta = theta
            self.odom_prev_theta = theta
            self.odom_total_angle = 0.0
            return
        
        # Сохраняем показания одометрии для расстояния
        if hasattr(self, 'real_distance') and self.real_distance > 0:
            if abs(self.real_distance - 2.0) < 0.05:
                self.odom_reading = math.sqrt((x - self.odom_start_x)**2 + (y - self.odom_start_y)**2)
        
        # Сохраняем показания одометрии для угла
        if hasattr(self, 'real_total_angle') and self.real_total_angle > 0:
            if not self.odom_angle_saved:
                delta = theta - self.odom_prev_theta
                if delta > math.pi:
                    delta -= 2 * math.pi
                elif delta < -math.pi:
                    delta += 2 * math.pi
                self.odom_total_angle += delta
                self.odom_prev_theta = theta
                
                if abs(self.real_total_angle - 2 * math.pi) < 0.05:
                    self.odom_angle_saved = True
                    self.odom_actual_degrees = math.degrees(abs(self.odom_total_angle))
                    self.get_logger().info(f'SAVED ODOM ANGLE: {self.odom_actual_degrees:.1f}°')
    
    def calc_distance(self):
        odom_reading = self.odom_reading if self.odom_reading > 0 else 2.0
        
        correction = 2.0 / odom_reading
        calibrated_diameter = self.wheel_diameter_nominal * correction
        
        self.distance_result = {
            'nominal': self.wheel_diameter_nominal * 1000,
            'odometry_reading': odom_reading,
            'correction': correction,
            'calibrated': calibrated_diameter * 1000
        }
        
        self.get_logger().info('=== DISTANCE CALIBRATION ===')
        self.get_logger().info(f'Nominal diameter: {self.distance_result["nominal"]:.1f} mm')
        self.get_logger().info(f'Odometry reading: {self.distance_result["odometry_reading"]:.3f} m')
        self.get_logger().info(f'Real distance: 2.000 m')
        self.get_logger().info(f'Correction factor: {self.distance_result["correction"]:.4f}')
        self.get_logger().info(f'Calibrated diameter: {self.distance_result["calibrated"]:.1f} mm')
        
        self.start_real_x = None
        self.start_real_y = None
        self.odom_start_x = None
        self.odom_start_y = None
        self.real_distance = 0.0
        self.step = 0
        
        cmd = Twist()
        self.cmd_pub.publish(cmd)
        
        self.calibrate_angle()
    
    def calc_angle(self):
        actual_degrees = self.odom_actual_degrees if self.odom_actual_degrees > 0 else 360.0
        
        correction = 360.0 / actual_degrees
        calibrated_base = self.wheel_base_nominal * correction
        
        self.angle_result = {
            'nominal': self.wheel_base_nominal * 1000,
            'actual_degrees': actual_degrees,
            'correction': correction,
            'calibrated': calibrated_base * 1000
        }
        
        self.get_logger().info('=== ANGLE CALIBRATION ===')
        self.get_logger().info(f'Nominal wheelbase: {self.angle_result["nominal"]:.1f} mm')
        self.get_logger().info(f'Odometry angle: {self.angle_result["actual_degrees"]:.1f} deg')
        self.get_logger().info(f'Real angle: 360.0 deg')
        self.get_logger().info(f'Correction factor: {self.angle_result["correction"]:.4f}')
        self.get_logger().info(f'Calibrated wheelbase: {self.angle_result["calibrated"]:.1f} mm')
        
        self.start_real_theta = None
        self.real_total_angle = 0.0
        self.odom_total_angle = 0.0
        self.odom_actual_degrees = 0.0
        self.odom_angle_saved = False
        
        cmd = Twist()
        self.cmd_pub.publish(cmd)
        
        self.save_report()
    
    def calibrate_distance(self):
        self.calibrating = True
        self.calib_type = 'distance'
        self.start_real_x = None
        self.start_real_y = None
        self.odom_start_x = None
        self.odom_start_y = None
        self.real_distance = 0.0
        self.odom_reading = 0.0
        cmd = Twist()
        cmd.linear.x = 0.2
        self.cmd_pub.publish(cmd)
        self.get_logger().info('Moving forward 2 meters (real distance)...')
    
    def calibrate_angle(self):
        self.calibrating = True
        self.calib_type = 'angle'
        self.start_real_theta = None
        self.real_prev_theta = None
        self.real_total_angle = 0.0
        self.angle_reached = False
        self.odom_angle_saved = False
        self.odom_total_angle = 0.0
        self.odom_actual_degrees = 0.0
        cmd = Twist()
        cmd.angular.z = 0.5
        self.cmd_pub.publish(cmd)
        self.get_logger().info('Rotating 360 degrees (real angle)...')
    
    def save_report(self):
        report_path = os.path.expanduser('~/calibration_report.txt')
        
        with open(report_path, 'w') as f:
            f.write('=' * 60 + '\n')
            f.write('CALIBRATION REPORT\n')
            f.write('=' * 60 + '\n\n')
            
            f.write('PARAMETERS BEFORE CALIBRATION\n')
            f.write('-' * 40 + '\n')
            f.write(f'Wheel diameter: {self.wheel_diameter_nominal*1000:.1f} mm\n')
            f.write(f'Wheelbase: {self.wheel_base_nominal*1000:.1f} mm\n\n')
            
            if self.distance_result:
                f.write('DISTANCE CALIBRATION\n')
                f.write('-' * 40 + '\n')
                f.write(f'Odometry reading: {self.distance_result["odometry_reading"]:.3f} m\n')
                f.write(f'Real distance: 2.000 m\n')
                f.write(f'Correction factor: {self.distance_result["correction"]:.4f}\n')
                f.write(f'Calibrated diameter: {self.distance_result["calibrated"]:.1f} mm\n\n')
            
            if self.angle_result:
                f.write('ANGLE CALIBRATION\n')
                f.write('-' * 40 + '\n')
                f.write(f'Odometry angle: {self.angle_result["actual_degrees"]:.1f} deg\n')
                f.write(f'Real angle: 360.0 deg\n')
                f.write(f'Correction factor: {self.angle_result["correction"]:.4f}\n')
                f.write(f'Calibrated wheelbase: {self.angle_result["calibrated"]:.1f} mm\n\n')
            
            f.write('=' * 60 + '\n')
            f.write('FINAL RESULTS\n')
            f.write('=' * 60 + '\n\n')
            f.write('| Parameter | Nominal | Calibrated |\n')
            f.write('|-----------|---------|------------|\n')
            
            if self.distance_result:
                f.write(f'| Diameter | {self.distance_result["nominal"]:.1f} mm | {self.distance_result["calibrated"]:.1f} mm |\n')
            
            if self.angle_result:
                f.write(f'| Wheelbase | {self.angle_result["nominal"]:.1f} mm | {self.angle_result["calibrated"]:.1f} mm |\n')
            
            f.write('\nCalibration complete!\n')
        
        self.get_logger().info(f'Report saved to: {report_path}')
        self.get_logger().info('Calibration complete!')


def main(args=None):
    rclpy.init(args=args)
    node = CalibrationHelper()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
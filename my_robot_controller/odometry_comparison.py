#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped
import math
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import os


class OdometryComparison(Node):
    def __init__(self):
        super().__init__('odometry_comparison')
        
        self.odom_data = {'encoders': [], 'fused': []}
        self.start_pos = {'encoders': None, 'fused': None}
        self.start_theta = {'encoders': None, 'fused': None}
        self.recording = False
        
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        
        self.odom_sub = self.create_subscription(
            Odometry, '/odom/wheel', self.odom_callback, 10)
        self.fused_sub = self.create_subscription(
            Odometry, '/odom/fused', self.fused_callback, 10)
        
        self.path_enc_pub = self.create_publisher(Path, '/path/encoders', 10)
        self.path_fused_pub = self.create_publisher(Path, '/path/complementary', 10)
        
        self.path_enc = Path()
        self.path_enc.header.frame_id = 'odom'
        self.path_fused = Path()
        self.path_fused.header.frame_id = 'odom'
        
        # Переменные для управления движением
        self.linear_speed = 0.3          # м/с
        self.angular_speed = 0.5         # рад/с
        self.target_distance = 2.0       # метра
        self.target_angle = math.pi/2    # 90 градусов
        
        self.start_x = None
        self.start_y = None
        self.start_angle = None
        self.total_angle = 0.0
        self.prev_theta = None
        self.side_count = 0
        self.moving_forward = False
        self.turning = False
        self.finished = False
        
        self.timer = self.create_timer(0.05, self.control_loop)
        self.get_logger().info('Odometry Comparison started')
    
    def control_loop(self):
        if self.finished:
            return
        
        if not self.recording:
            self.recording = True
            self.moving_forward = True
            self.start_x = None
            self.start_y = None
            self.side_count = 0
            self.get_logger().info('Moving forward 2 meters...')
            self.send_cmd(self.linear_speed, 0.0)
            return
        
        # Получаем текущую позицию из одометрии
        if not self.odom_data['encoders']:
            return
        
        x, y, theta = self.odom_data['encoders'][-1]
        
        if self.moving_forward:
            if self.start_x is None:
                self.start_x = x
                self.start_y = y
                return
            
            dist = math.sqrt((x - self.start_x)**2 + (y - self.start_y)**2)
            if dist >= self.target_distance:
                self.send_cmd(0.0, 0.0)
                self.moving_forward = False
                self.turning = True
                self.side_count += 1
                self.start_angle = None
                self.total_angle = 0.0
                self.prev_theta = None
                self.get_logger().info(f'Turning 90° (side {self.side_count} done)...')
                self.send_cmd(0.0, self.angular_speed)
        
        elif self.turning:
            if self.start_angle is None:
                self.start_angle = theta
                self.prev_theta = theta
                return
            
            delta = theta - self.prev_theta
            if delta > math.pi:
                delta -= 2 * math.pi
            elif delta < -math.pi:
                delta += 2 * math.pi
            self.total_angle += delta
            self.prev_theta = theta
            
            if abs(self.total_angle) >= self.target_angle:
                self.send_cmd(0.0, 0.0)
                self.turning = False
                
                if self.side_count >= 4:
                    self.finished = True
                    self.recording = False
                    self.get_logger().info('Movement finished. Calculating errors...')
                    self.save_plots()
                    self.save_table()
                    self.get_logger().info('Done!')
                    self.destroy_node()
                    return
                
                self.moving_forward = True
                self.start_x = None
                self.start_y = None
                self.get_logger().info(f'Moving forward 2 meters...')
                self.send_cmd(self.linear_speed, 0.0)
    
    def send_cmd(self, linear, angular):
        cmd = Twist()
        cmd.linear.x = linear
        cmd.angular.z = angular
        self.cmd_pub.publish(cmd)
    
    def odom_callback(self, msg):
        if not self.recording:
            return
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        theta = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
        
        self.odom_data['encoders'].append((x, y, theta))
        if self.start_pos['encoders'] is None:
            self.start_pos['encoders'] = (x, y)
            self.start_theta['encoders'] = theta
        
        pose = PoseStamped()
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.header.frame_id = 'odom'
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.position.z = 0.0
        pose.pose.orientation = q
        self.path_enc.poses.append(pose)
        self.path_enc.header.stamp = self.get_clock().now().to_msg()
        self.path_enc_pub.publish(self.path_enc)
    
    def fused_callback(self, msg):
        if not self.recording:
            return
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        theta = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
        
        self.odom_data['fused'].append((x, y, theta))
        if self.start_pos['fused'] is None:
            self.start_pos['fused'] = (x, y)
            self.start_theta['fused'] = theta
        
        pose = PoseStamped()
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.header.frame_id = 'odom'
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.position.z = 0.0
        pose.pose.orientation = q
        self.path_fused.poses.append(pose)
        self.path_fused.header.stamp = self.get_clock().now().to_msg()
        self.path_fused_pub.publish(self.path_fused)
    
    def save_plots(self):
        fig, axes = plt.subplots(1, 2, figsize=(14, 6))
        
        colors = {'encoders': 'red', 'fused': 'blue'}
        labels = {'encoders': 'Encoders only', 'fused': 'Complementary filter'}
        
        for key in self.odom_data:
            if self.odom_data[key]:
                points = self.odom_data[key]
                x = [p[0] for p in points]
                y = [p[1] for p in points]
                if len(x) > 1:
                    axes[0].plot(x, y, color=colors[key], label=labels[key], linewidth=2)
                    axes[0].scatter(x[0], y[0], color='green', s=100)
                    axes[0].scatter(x[-1], y[-1], color='orange', s=100)
        
        axes[0].grid(True, alpha=0.3)
        axes[0].set_xlabel('X (m)')
        axes[0].set_ylabel('Y (m)')
        axes[0].set_title('Trajectories')
        axes[0].legend()
        axes[0].axis('equal')
        
        for key in self.odom_data:
            if self.odom_data[key]:
                points = self.odom_data[key]
                theta = [math.degrees(p[2]) for p in points]
                if len(theta) > 1:
                    axes[1].plot(theta, color=colors[key], label=labels[key], linewidth=2)
        
        axes[1].grid(True, alpha=0.3)
        axes[1].set_xlabel('Time step')
        axes[1].set_ylabel('Theta (deg)')
        axes[1].set_title('Orientation over time')
        axes[1].legend()
        
        plt.tight_layout()
        plt.savefig(os.path.expanduser('~/odometry_comparison.png'), dpi=150)
        self.get_logger().info('Plot saved to: ~/odometry_comparison.png')
    
    def save_table(self):
        pos_err = {}
        theta_err = {}
        
        for key in ['encoders', 'fused']:
            if self.start_pos[key] is not None and self.odom_data[key]:
                sx, sy = self.start_pos[key]
                ex, ey = self.odom_data[key][-1][0], self.odom_data[key][-1][1]
                pos_err[key] = math.sqrt((ex - sx)**2 + (ey - sy)**2)
            else:
                pos_err[key] = 0.0
            
            if self.start_theta[key] is not None and self.odom_data[key]:
                theta_err[key] = abs(math.degrees(self.start_theta[key] - self.odom_data[key][-1][2]))
            else:
                theta_err[key] = 0.0
        
        self.get_logger().info(f'Start encoders: {self.start_pos["encoders"]}')
        self.get_logger().info(f'End encoders: {self.odom_data["encoders"][-1][:2] if self.odom_data["encoders"] else "None"}')
        self.get_logger().info(f'Start fused: {self.start_pos["fused"]}')
        self.get_logger().info(f'End fused: {self.odom_data["fused"][-1][:2] if self.odom_data["fused"] else "None"}')
        self.get_logger().info(f'Theta error encoders: {theta_err.get("encoders", 0):.2f}°')
        self.get_logger().info(f'Theta error fused: {theta_err.get("fused", 0):.2f}°')
        
        table_path = os.path.expanduser('~/odometry_errors.txt')
        with open(table_path, 'w') as f:
            f.write('=' * 60 + '\n')
            f.write('ODOMETRY DRIFT ERROR\n')
            f.write('=' * 60 + '\n\n')
            
            f.write('Position error (return to start):\n')
            f.write('| Method                | Drift error (m) |\n')
            f.write('|-----------------------|-----------------|\n')
            for key in pos_err:
                label = 'Encoders only' if key == 'encoders' else 'Complementary filter'
                f.write(f'| {label:<21} | {pos_err[key]:<15.4f} |\n')
            
            f.write('\nAngle error (orientation drift):\n')
            f.write('| Method                | Angle error (°) |\n')
            f.write('|-----------------------|-----------------|\n')
            for key in theta_err:
                label = 'Encoders only' if key == 'encoders' else 'Complementary filter'
                f.write(f'| {label:<21} | {theta_err[key]:<15.2f} |\n')
        
        self.get_logger().info(f'Table saved to: {table_path}')
        self.get_logger().info(f'Position errors: encoders={pos_err.get("encoders", 0):.4f}, fused={pos_err.get("fused", 0):.4f}')
        self.get_logger().info(f'Angle errors: encoders={theta_err.get("encoders", 0):.2f}°, fused={theta_err.get("fused", 0):.2f}°')


def main(args=None):
    rclpy.init(args=args)
    node = OdometryComparison()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
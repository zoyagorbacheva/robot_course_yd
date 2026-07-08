#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist, TransformStamped
from tf2_ros import TransformBroadcaster
import math
import random


class SlamWorldSimulatorModified(Node):
    def __init__(self):
        super().__init__('slam_world_simulator_modified')
        
        self.angle_min = 0.0
        self.angle_max = 2 * math.pi
        self.angle_increment = math.radians(0.5)
        self.num_readings = 720
        self.range_min = 0.1
        self.range_max = 12.0
        self.noise_std = 0.02
        
        self.robot_x = 2.0
        self.robot_y = 2.0
        self.robot_theta = 0.0
        self.robot_vx = 0.0
        self.robot_vtheta = 0.0
        
        self.walls = [
            (0.0, 0.0, 12.0, 0.0),
            (12.0, 0.0, 12.0, 10.0),
            (12.0, 10.0, 0.0, 10.0),
            (0.0, 10.0, 0.0, 0.0),
            (0.0, 4.0, 4.0, 4.0),
            (4.8, 4.0, 6.0, 4.0),
            (6.0, 0.0, 6.0, 3.5),
            (6.0, 4.5, 6.0, 5.0),
            (0.0, 6.0, 4.0, 6.0),
            (4.0, 6.0, 4.0, 10.0),
            (8.0, 5.0, 8.0, 10.0),
            (8.0, 5.0, 12.0, 5.0),
        ]
        
        self.obstacles = [
            {'type': 'rect', 'x': 1.0, 'y': 1.0, 'w': 2.0, 'h': 0.8},
            {'type': 'circle', 'x': 2.5, 'y': 2.5, 'r': 0.4},
            {'type': 'rect', 'x': 8.0, 'y': 1.0, 'w': 2.0, 'h': 1.5},
            {'type': 'rect', 'x': 1.0, 'y': 7.5, 'w': 1.2, 'h': 1.2},
            {'type': 'rect', 'x': 0.1, 'y': 9.0, 'w': 0.7, 'h': 0.7},
            {'type': 'rect', 'x': 9.0, 'y': 6.0, 'w': 1.0, 'h': 2.0},
            {'type': 'rect', 'x': 3.0, 'y': 2.0, 'w': 0.6, 'h': 0.6},
            {'type': 'circle', 'x': 4.0, 'y': 2.0, 'r': 0.3},
            {'type': 'rect', 'x': 3.5, 'y': 1.0, 'w': 1.5, 'h': 0.5},
            {'type': 'rect', 'x': 10.5, 'y': 7.0, 'w': 1.0, 'h': 1.0},
        ]
        
        self.scan_pub = self.create_publisher(LaserScan, '/scan', 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.cmd_sub = self.create_subscription(Twist, '/cmd_vel', self.cmd_callback, 10)
        self.tf_broadcaster = TransformBroadcaster(self)
        
        self.scan_timer = self.create_timer(0.1, self.publish_scan)
        self.odom_timer = self.create_timer(0.02, self.update_odom)
        
        self.last_time = self.get_clock().now()
        self.get_logger().info('SLAM World Simulator Modified started')
        self.get_logger().info('Added: table, chairs, sofa, extra obstacles')
    
    def cmd_callback(self, msg):
        self.robot_vx = msg.linear.x
        self.robot_vtheta = msg.angular.z
    
    def update_odom(self):
        current_time = self.get_clock().now()
        dt = (current_time - self.last_time).nanoseconds / 1e9
        self.last_time = current_time
        
        if abs(self.robot_vtheta) < 0.001:
            self.robot_x += self.robot_vx * math.cos(self.robot_theta) * dt
            self.robot_y += self.robot_vx * math.sin(self.robot_theta) * dt
        else:
            radius = self.robot_vx / self.robot_vtheta
            self.robot_x += radius * (math.sin(self.robot_theta + self.robot_vtheta * dt) - math.sin(self.robot_theta))
            self.robot_y += radius * (math.cos(self.robot_theta) - math.cos(self.robot_theta + self.robot_vtheta * dt))
        
        self.robot_theta += self.robot_vtheta * dt
        self.robot_theta = math.atan2(math.sin(self.robot_theta), math.cos(self.robot_theta))
        
        self.robot_x = max(0.3, min(11.7, self.robot_x))
        self.robot_y = max(0.3, min(9.7, self.robot_y))
        
        odom = Odometry()
        odom.header.stamp = current_time.to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = self.robot_x
        odom.pose.pose.position.y = self.robot_y
        odom.pose.pose.orientation.z = math.sin(self.robot_theta / 2)
        odom.pose.pose.orientation.w = math.cos(self.robot_theta / 2)
        odom.twist.twist.linear.x = self.robot_vx
        odom.twist.twist.angular.z = self.robot_vtheta
        self.odom_pub.publish(odom)
        
        t = TransformStamped()
        t.header.stamp = current_time.to_msg()
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'
        t.transform.translation.x = self.robot_x
        t.transform.translation.y = self.robot_y
        t.transform.rotation.z = math.sin(self.robot_theta / 2)
        t.transform.rotation.w = math.cos(self.robot_theta / 2)
        self.tf_broadcaster.sendTransform(t)
        
        t_laser = TransformStamped()
        t_laser.header.stamp = current_time.to_msg()
        t_laser.header.frame_id = 'base_link'
        t_laser.child_frame_id = 'laser_link'
        t_laser.transform.translation.z = 0.1
        t_laser.transform.rotation.w = 1.0
        self.tf_broadcaster.sendTransform(t_laser)
    
    def publish_scan(self):
        ranges = []
        for i in range(self.num_readings):
            angle = self.angle_min + i * self.angle_increment
            world_angle = self.robot_theta + angle
            min_dist = self.range_max
            
            for wall in self.walls:
                dist = self.ray_line_intersection(self.robot_x, self.robot_y, world_angle, wall[0], wall[1], wall[2], wall[3])
                if dist is not None and dist < min_dist:
                    min_dist = dist
            
            for obs in self.obstacles:
                if obs['type'] == 'circle':
                    dist = self.ray_circle_intersection(self.robot_x, self.robot_y, world_angle, obs['x'], obs['y'], obs['r'])
                elif obs['type'] == 'rect':
                    dist = self.ray_rect_intersection(self.robot_x, self.robot_y, world_angle, obs['x'], obs['y'], obs['w'], obs['h'])
                if dist is not None and dist < min_dist:
                    min_dist = dist
            
            if min_dist < self.range_max:
                min_dist += random.gauss(0, self.noise_std)
                min_dist = max(self.range_min, min(self.range_max, min_dist))
            
            if random.random() < 0.02:
                min_dist = float('inf')
            
            ranges.append(min_dist)
        
        scan = LaserScan()
        scan.header.stamp = self.get_clock().now().to_msg()
        scan.header.frame_id = 'laser_link'
        scan.angle_min = self.angle_min
        scan.angle_max = self.angle_max
        scan.angle_increment = self.angle_increment
        scan.time_increment = 0.0
        scan.scan_time = 0.1
        scan.range_min = self.range_min
        scan.range_max = self.range_max
        scan.ranges = ranges
        self.scan_pub.publish(scan)
    
    def ray_line_intersection(self, rx, ry, angle, x1, y1, x2, y2):
        dx = math.cos(angle)
        dy = math.sin(angle)
        denom = (x1 - x2) * (ry - ry - dy * 100) - (y1 - y2) * (rx - rx - dx * 100)
        if abs(denom) < 1e-10:
            return None
        t = ((x1 - rx) * (ry - ry - dy * 100) - (y1 - ry) * (rx - rx - dx * 100)) / denom
        u = -((x1 - x2) * (y1 - ry) - (y1 - y2) * (x1 - rx)) / denom
        if 0 <= t <= 1 and u > 0:
            ix = x1 + t * (x2 - x1)
            iy = y1 + t * (y2 - y1)
            return math.sqrt((ix - rx)**2 + (iy - ry)**2)
        return None
    
    def ray_circle_intersection(self, rx, ry, angle, cx, cy, radius):
        dx = math.cos(angle)
        dy = math.sin(angle)
        fx = rx - cx
        fy = ry - cy
        a = dx * dx + dy * dy
        b = 2 * (fx * dx + fy * dy)
        c = fx * fx + fy * fy - radius * radius
        d = b * b - 4 * a * c
        if d < 0:
            return None
        d = math.sqrt(d)
        t1 = (-b - d) / (2 * a)
        t2 = (-b + d) / (2 * a)
        if t1 > 0:
            return t1
        if t2 > 0:
            return t2
        return None
    
    def ray_rect_intersection(self, rx, ry, angle, ox, oy, w, h):
        edges = [
            (ox, oy, ox + w, oy),
            (ox + w, oy, ox + w, oy + h),
            (ox + w, oy + h, ox, oy + h),
            (ox, oy + h, ox, oy),
        ]
        min_dist = None
        for edge in edges:
            dist = self.ray_line_intersection(rx, ry, angle, *edge)
            if dist is not None:
                if min_dist is None or dist < min_dist:
                    min_dist = dist
        return min_dist


def main(args=None):
    rclpy.init(args=args)
    node = SlamWorldSimulatorModified()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
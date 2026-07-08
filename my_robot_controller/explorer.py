#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import math


class ExplorerFullLoop(Node):
    def __init__(self):
        super().__init__('explorer_full_loop')
        
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        
        self.start_x = None
        self.start_y = None
        self.start_theta = None
        
        self.loop_count = 0
        self.max_loops = 4
        
        self.phase = 0
        self.step = 0
        self.forward_pass = 0
        self.max_passes = 10
        
        self.timer = self.create_timer(0.1, self.control_loop)
        self.get_logger().info('Explorer Full Loop started - Room 10x12m, 4 full cycles')
    
    def odom_callback(self, msg):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self.theta = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
    
    def control_loop(self):
        if self.start_x is None:
            self.start_x = self.x
            self.start_y = self.y
            self.start_theta = self.theta
            self.get_logger().info('Starting full lawnmower pattern (room 10x12m)...')
            self.send_cmd(0.3, 0.0)
            return
        
        if self.loop_count >= self.max_loops:
            self.send_cmd(0.0, 0.0)
            self.get_logger().info(f'All {self.max_loops} loops complete!')
            self.timer.cancel()
            rclpy.shutdown()
            return
        
        if self.phase == 0:
            if self.step < 300:
                self.send_cmd(0.3, 0.0)
                self.step += 1
            else:
                self.send_cmd(0.0, 0.0)
                self.phase = 1
                self.step = 0
                self.forward_pass += 1
                self.get_logger().info(f'Pass {self.forward_pass}/{self.max_passes} complete. Turning...')
                self.send_cmd(0.0, 0.5)
        
        elif self.phase == 1:
            if self.step < 30:
                self.send_cmd(0.0, 0.5)
                self.step += 1
            else:
                self.send_cmd(0.0, 0.0)
                self.phase = 2
                self.step = 0
                self.get_logger().info('Moving back...')
                self.send_cmd(-0.3, 0.0)
        
        elif self.phase == 2:
            if self.step < 300:
                self.send_cmd(-0.3, 0.0)
                self.step += 1
            else:
                self.send_cmd(0.0, 0.0)
                self.phase = 3
                self.step = 0
                self.forward_pass += 1
                self.get_logger().info(f'Pass {self.forward_pass}/{self.max_passes} complete. Turning...')
                self.send_cmd(0.0, 0.5)
        
        elif self.phase == 3:
            if self.step < 30:
                self.send_cmd(0.0, 0.5)
                self.step += 1
            else:
                self.send_cmd(0.0, 0.0)
                self.phase = 4
                self.step = 0
                self.get_logger().info('Returning home...')
                self.go_home()
        
        elif self.phase == 4:
            self.loop_count += 1
            self.phase = 0
            self.step = 0
            self.start_x = self.x
            self.start_y = self.y
            self.get_logger().info(f'Loop {self.loop_count}/{self.max_loops} complete. Starting next cycle...')
            self.send_cmd(0.3, 0.0)
    
    def go_home(self):
        dx = self.start_x - self.x
        dy = self.start_y - self.y
        dist = math.sqrt(dx*dx + dy*dy)
        target_angle = math.atan2(dy, dx)
        angle_diff = target_angle - self.theta
        angle_diff = math.atan2(math.sin(angle_diff), math.cos(angle_diff))
        
        self.get_logger().info(f'Distance to home: {dist:.2f}m')
        
        if abs(angle_diff) > 0.05:
            self.send_cmd(0.0, 0.5 if angle_diff > 0 else -0.5)
        elif dist > 0.2:
            self.send_cmd(0.3, 0.0)
        else:
            self.send_cmd(0.0, 0.0)
            self.get_logger().info('Returned home! Loop closure should trigger!')
            self.phase = 4
    
    def send_cmd(self, linear, angular):
        cmd = Twist()
        cmd.linear.x = linear
        cmd.angular.z = angular
        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = ExplorerFullLoop()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
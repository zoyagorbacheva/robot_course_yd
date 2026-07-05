#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
import math


class RobotTFBroadcaster(Node):
    def __init__(self):
        super().__init__('robot_tf_broadcaster')
        self.tf_broadcaster = TransformBroadcaster(self)
        self.timer = self.create_timer(0.1, self.broadcast_timer_callback)
        self.time_start = self.get_clock().now()
        self.get_logger().info('Robot TF Broadcaster started')
    
    def broadcast_timer_callback(self):
        t = (self.get_clock().now() - self.time_start).nanoseconds / 1e9
        angle = 2 * math.pi * t / 30.0
        
        x = 2.0 * math.cos(angle)
        y = 2.0 * math.sin(angle)
        
        t_msg = TransformStamped()
        t_msg.header.stamp = self.get_clock().now().to_msg()
        t_msg.header.frame_id = 'odom'
        t_msg.child_frame_id = 'base_link'
        
        t_msg.transform.translation.x = x
        t_msg.transform.translation.y = y
        t_msg.transform.translation.z = 0.0
        
        t_msg.transform.rotation.x = 0.0
        t_msg.transform.rotation.y = 0.0
        t_msg.transform.rotation.z = math.sin(angle / 2.0)
        t_msg.transform.rotation.w = math.cos(angle / 2.0)
        
        self.tf_broadcaster.sendTransform(t_msg)


def main(args=None):
    rclpy.init(args=args)
    node = RobotTFBroadcaster()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
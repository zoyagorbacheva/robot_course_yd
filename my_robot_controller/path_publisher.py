#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped


class PathPublisher(Node):
    def __init__(self):
        super().__init__('path_publisher')
        self.path = Path()
        self.path.header.frame_id = 'odom'
        self.path_pub = self.create_publisher(Path, '/odom/path', 10)
        self.odom_sub = self.create_subscription(
            Odometry,
            '/odom/wheel',
            self.odom_callback,
            10
        )
        self.get_logger().info('Path Publisher started')
    
    def odom_callback(self, msg):
        pose = PoseStamped()
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.header.frame_id = 'odom'
        pose.pose = msg.pose.pose
        self.path.poses.append(pose)
        self.path.header.stamp = self.get_clock().now().to_msg()
        self.path_pub.publish(self.path)


def main(args=None):
    rclpy.init(args=args)
    node = PathPublisher()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import TransformStamped, PoseStamped
from tf2_ros import TransformBroadcaster
import math


class OdometryPublisher(Node):
    def __init__(self):
        super().__init__('odometry_publisher')
        
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        
        self.odom_pub = self.create_publisher(Odometry, '/odom/wheel', 10)
        self.path_pub = self.create_publisher(Path, '/odom/path', 10)
        self.tf_broadcaster = TransformBroadcaster(self)
        
        self.path = Path()
        self.path.header.frame_id = 'odom'
        
        self.timer = self.create_timer(0.1, self.publish_odom)
        self.get_logger().info('Odometry Publisher started')
    
    def publish_odom(self):
        t = self.get_clock().now().to_msg()
        
        self.theta += 0.02
        self.x = 2.0 * math.cos(self.theta)
        self.y = 2.0 * math.sin(self.theta)
        
        # Публикуем Odometry
        odom = Odometry()
        odom.header.stamp = t
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0
        
        odom.pose.pose.orientation.w = math.cos(self.theta / 2.0)
        odom.pose.pose.orientation.z = math.sin(self.theta / 2.0)
        
        self.odom_pub.publish(odom)
        
        # Публикуем трансформацию
        t_msg = TransformStamped()
        t_msg.header.stamp = t
        t_msg.header.frame_id = 'odom'
        t_msg.child_frame_id = 'base_link'
        t_msg.transform.translation.x = self.x
        t_msg.transform.translation.y = self.y
        t_msg.transform.translation.z = 0.0
        t_msg.transform.rotation.w = math.cos(self.theta / 2.0)
        t_msg.transform.rotation.z = math.sin(self.theta / 2.0)
        self.tf_broadcaster.sendTransform(t_msg)
        
        # Публикуем Path
        pose = PoseStamped()
        pose.header.stamp = t
        pose.header.frame_id = 'odom'
        pose.pose.position.x = self.x
        pose.pose.position.y = self.y
        pose.pose.position.z = 0.0
        pose.pose.orientation.w = 1.0
        
        self.path.poses.append(pose)
        self.path.header.stamp = t
        self.path_pub.publish(self.path)


def main(args=None):
    rclpy.init(args=args)
    node = OdometryPublisher()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
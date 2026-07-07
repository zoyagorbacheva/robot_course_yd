#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import Int32
import math


class LidarProcessorFoxglove(Node):
    def __init__(self):
        super().__init__('lidar_processor_foxglove')
        
        self.sub = self.create_subscription(LaserScan, '/scan', self.callback, 10)
        self.pub = self.create_publisher(MarkerArray, '/obstacles', 10)
        self.count_pub = self.create_publisher(Int32, '/cluster_count', 10)
        
        self.get_logger().info('Lidar Processor for Foxglove started')
    
    def callback(self, msg):
        pts = []
        for i, r in enumerate(msg.ranges):
            if math.isfinite(r) and 0.1 < r < 10.0:
                a = msg.angle_min + i * msg.angle_increment
                pts.append((r * math.cos(a), r * math.sin(a)))
        
        clusters = self.cluster(pts, 0.15)
        
        # Публикуем количество кластеров
        count_msg = Int32()
        count_msg.data = len(clusters)
        self.count_pub.publish(count_msg)
        
        self.publish(clusters)
    
    def cluster(self, pts, thresh=0.15):
        if not pts:
            return []
        clusters = []
        visited = [False] * len(pts)
        for i in range(len(pts)):
            if visited[i]:
                continue
            cluster = []
            queue = [i]
            visited[i] = True
            while queue:
                idx = queue.pop(0)
                cluster.append(pts[idx])
                for j in range(len(pts)):
                    if visited[j]:
                        continue
                    dx = pts[idx][0] - pts[j][0]
                    dy = pts[idx][1] - pts[j][1]
                    if math.sqrt(dx*dx + dy*dy) < thresh:
                        visited[j] = True
                        queue.append(j)
            if len(cluster) > 3:
                clusters.append(cluster)
        return clusters
    
    def publish(self, clusters):
        arr = MarkerArray()
        for i, cl in enumerate(clusters):
            cx = sum(p[0] for p in cl) / len(cl)
            cy = sum(p[1] for p in cl) / len(cl)
            size = math.sqrt((max(p[0] for p in cl) - min(p[0] for p in cl))**2 +
                             (max(p[1] for p in cl) - min(p[1] for p in cl))**2)
            size = max(size, 0.01)
            
            if size < 0.3:
                color = [0.0, 1.0, 0.0]
                label = 'small'
            elif size < 1.0:
                color = [1.0, 1.0, 0.0]
                label = 'medium'
            else:
                color = [1.0, 0.0, 0.0]
                label = 'large'
            
            m = Marker()
            m.header.frame_id = 'odom'
            m.header.stamp = self.get_clock().now().to_msg()
            m.ns = 'obstacles'
            m.id = i
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.pose.position.x = cx
            m.pose.position.y = cy
            m.pose.position.z = 0.1
            m.scale.x = size
            m.scale.y = size
            m.scale.z = 0.2
            m.color.r, m.color.g, m.color.b, m.color.a = color[0], color[1], color[2], 0.7
            arr.markers.append(m)
            
            t = Marker()
            t.header.frame_id = 'odom'
            t.header.stamp = self.get_clock().now().to_msg()
            t.ns = 'labels'
            t.id = i + 100
            t.type = Marker.TEXT_VIEW_FACING
            t.action = Marker.ADD
            t.pose.position.x = cx
            t.pose.position.y = cy
            t.pose.position.z = 0.3
            t.scale.z = 0.15
            t.color.r, t.color.g, t.color.b, t.color.a = 1.0, 1.0, 1.0, 1.0
            t.text = f'{label} ({size:.2f}m)'
            arr.markers.append(t)
        
        self.pub.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = LidarProcessorFoxglove()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
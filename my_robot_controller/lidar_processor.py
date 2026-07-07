#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point
import math
import statistics
import numpy as np


class LidarProcessor(Node):
    def __init__(self):
        super().__init__('lidar_processor')
        
        self.subscription = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            10
        )
        
        self.marker_pub = self.create_publisher(
            MarkerArray,
            '/obstacles',
            10
        )
        
        self.prev_centroids = {}
        self.next_id = 0
        self.dt = 0.1
        
        self.get_logger().info('Lidar Processor started')
    
    def scan_callback(self, msg):
        ranges = msg.ranges
        angle_min = msg.angle_min
        angle_increment = msg.angle_increment
        range_min = msg.range_min
        range_max = msg.range_max
        
        # Фильтрация
        filtered = self.median_filter(ranges)
        
        # Конвертация в точки
        points = []
        for i, r in enumerate(filtered):
            if math.isfinite(r) and range_min < r < range_max:
                angle = angle_min + i * angle_increment
                x = r * math.cos(angle)
                y = r * math.sin(angle)
                points.append((x, y))
        
        # Кластеризация
        clusters = self.euclidean_clustering(points, 0.15)
        
        # Отслеживание кластеров
        tracked_clusters = self.track_clusters(clusters)
        
        # Публикация маркеров
        self.publish_markers(tracked_clusters)
    
    def median_filter(self, ranges, window=5):
        filtered = []
        n = len(ranges)
        half = window // 2
        
        for i in range(n):
            window_vals = []
            for j in range(max(0, i - half), min(n, i + half + 1)):
                if math.isfinite(ranges[j]):
                    window_vals.append(ranges[j])
            if window_vals:
                filtered.append(statistics.median(window_vals))
            else:
                filtered.append(float('inf'))
        
        return filtered
    
    def euclidean_clustering(self, points, threshold=0.15):
        if not points:
            return []
        
        clusters = []
        visited = [False] * len(points)
        
        for i in range(len(points)):
            if visited[i]:
                continue
            
            cluster = []
            queue = [i]
            visited[i] = True
            
            while queue:
                idx = queue.pop(0)
                cluster.append(points[idx])
                
                for j in range(len(points)):
                    if visited[j]:
                        continue
                    dx = points[idx][0] - points[j][0]
                    dy = points[idx][1] - points[j][1]
                    dist = math.sqrt(dx*dx + dy*dy)
                    if dist < threshold:
                        visited[j] = True
                        queue.append(j)
            
            if len(cluster) > 3:
                clusters.append(cluster)
        
        return clusters
    
    def track_clusters(self, clusters):
        tracked = []
        new_centroids = {}
        
        for cluster in clusters:
            cx = sum(p[0] for p in cluster) / len(cluster)
            cy = sum(p[1] for p in cluster) / len(cluster)
            size = max(math.sqrt((max(p[0] for p in cluster) - min(p[0] for p in cluster))**2 +
                                 (max(p[1] for p in cluster) - min(p[1] for p in cluster))**2), 0.01)
            
            # Поиск ближайшего предыдущего кластера
            min_dist = float('inf')
            best_id = None
            
            for cid, prev in self.prev_centroids.items():
                dx = cx - prev['cx']
                dy = cy - prev['cy']
                dist = math.sqrt(dx*dx + dy*dy)
                if dist < min_dist:
                    min_dist = dist
                    best_id = cid
            
            if best_id is not None and min_dist < 0.5:
                prev = self.prev_centroids[best_id]
                vx = (cx - prev['cx']) / self.dt
                vy = (cy - prev['cy']) / self.dt
                cid = best_id
            else:
                cid = self.next_id
                self.next_id += 1
                vx = 0.0
                vy = 0.0
            
            # Классификация размера
            if size < 0.3:
                size_label = 'small'
            elif size < 1.0:
                size_label = 'medium'
            else:
                size_label = 'large'
            
            new_centroids[cid] = {'cx': cx, 'cy': cy, 'size': size, 'label': size_label}
            
            tracked.append({
                'id': cid,
                'cx': cx,
                'cy': cy,
                'size': size,
                'label': size_label,
                'vx': vx,
                'vy': vy
            })
        
        self.prev_centroids = new_centroids
        return tracked
    
    def publish_markers(self, clusters):
        marker_array = MarkerArray()
        
        for i, cluster in enumerate(clusters):
            # Текст с размером
            text_marker = Marker()
            text_marker.header.frame_id = 'laser_link'
            text_marker.header.stamp = self.get_clock().now().to_msg()
            text_marker.ns = 'obstacle_labels'
            text_marker.id = cluster['id']
            text_marker.type = Marker.TEXT_VIEW_FACING
            text_marker.action = Marker.ADD
            text_marker.pose.position.x = cluster['cx']
            text_marker.pose.position.y = cluster['cy']
            text_marker.pose.position.z = 0.3
            text_marker.scale.z = 0.2
            text_marker.color.a = 1.0
            text_marker.color.r = 1.0
            text_marker.color.g = 1.0
            text_marker.color.b = 1.0
            text_marker.text = f'{cluster["label"]} ({cluster["size"]:.2f}m)'
            marker_array.markers.append(text_marker)
            
            # Сфера для кластера
            sphere_marker = Marker()
            sphere_marker.header.frame_id = 'laser_link'
            sphere_marker.header.stamp = self.get_clock().now().to_msg()
            sphere_marker.ns = 'obstacle_spheres'
            sphere_marker.id = cluster['id']
            sphere_marker.type = Marker.SPHERE
            sphere_marker.action = Marker.ADD
            sphere_marker.pose.position.x = cluster['cx']
            sphere_marker.pose.position.y = cluster['cy']
            sphere_marker.pose.position.z = 0.1
            sphere_marker.scale.x = cluster['size']
            sphere_marker.scale.y = cluster['size']
            sphere_marker.scale.z = 0.2
            
            # Цвет по размеру
            if cluster['label'] == 'small':
                sphere_marker.color.r = 0.0
                sphere_marker.color.g = 1.0
                sphere_marker.color.b = 0.0
            elif cluster['label'] == 'medium':
                sphere_marker.color.r = 1.0
                sphere_marker.color.g = 1.0
                sphere_marker.color.b = 0.0
            else:
                sphere_marker.color.r = 1.0
                sphere_marker.color.g = 0.0
                sphere_marker.color.b = 0.0
            sphere_marker.color.a = 0.6
            
            marker_array.markers.append(sphere_marker)
        
        self.marker_pub.publish(marker_array)


def main(args=None):
    rclpy.init(args=args)
    node = LidarProcessor()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
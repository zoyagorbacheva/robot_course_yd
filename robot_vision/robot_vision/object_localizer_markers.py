#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan, CameraInfo
from std_msgs.msg import String
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray
from collections import defaultdict, deque
import numpy as np
import json

class PositionSmoother:
    def __init__(self, window=5):
        self.history = defaultdict(lambda: deque(maxlen=window))

    def smooth(self, cls_name, x, y):
        self.history[cls_name].append((x, y))
        pts = np.array(self.history[cls_name])
        return float(np.mean(pts[:, 0])), float(np.mean(pts[:, 1]))

class ObjectLocalizerMarkers(Node):
    def __init__(self):
        super().__init__('object_localizer_markers')

        self.declare_parameter('camera_height', 0.15)
        self.declare_parameter('min_dist', 0.3)
        self.declare_parameter('max_dist', 5.0)
        self.declare_parameter('smoothing_window', 5)

        self.h_cam    = self.get_parameter('camera_height').value
        self.min_dist = self.get_parameter('min_dist').value
        self.max_dist = self.get_parameter('max_dist').value
        window = self.get_parameter('smoothing_window').value

        self.K         = None
        self.img_w     = 640
        self.img_h     = 480
        self.last_scan = None

        self.smoother = PositionSmoother(window=window)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.create_subscription(
            CameraInfo, '/camera/camera_info', self.camera_info_cb, 10)
        self.create_subscription(
            LaserScan, '/scan', self.scan_cb, 10)
        self.create_subscription(
            String, '/detections', self.detections_cb, 10)

        self.objects_pub = self.create_publisher(String, '/detected_objects_3d_markers', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/object_markers', 10)

        self.get_logger().info('Object Localizer with Markers started')

    def camera_info_cb(self, msg):
        self.K     = np.array(msg.k).reshape(3, 3)
        self.img_w = msg.width
        self.img_h = msg.height

    def scan_cb(self, msg):
        self.last_scan = msg

    def detections_cb(self, msg):
        if self.K is None:
            self.get_logger().warn('No camera_info', throttle_duration_sec=5)
            return

        try:
            detections = json.loads(msg.data)
        except json.JSONDecodeError:
            return

        objects_3d = []
        markers = MarkerArray()

        for i, det in enumerate(detections):
            bbox       = det['bbox']
            cls_name   = det['class']
            confidence = det['confidence']

            u_center = (bbox[0] + bbox[2]) / 2
            v_bottom = bbox[3]
            bbox_w   = bbox[2] - bbox[0]

            bearing  = self._pixel_to_bearing(u_center)
            distance = None
            method   = None

            if self.last_scan is not None:
                distance = self._depth_lidar(bearing, bbox_w)
                if distance is not None:
                    method = 'lidar'

            if distance is None:
                distance = self._depth_ground_plane(v_bottom)
                if distance is not None:
                    method = 'ground_plane'

            if distance is None and cls_name == 'person':
                distance = self._depth_known_size(bbox_w, 0.5)
                if distance is not None:
                    method = 'known_size'

            if distance is None:
                continue
            if not (self.min_dist <= distance <= self.max_dist):
                continue

            x = distance * np.cos(bearing)
            y = distance * np.sin(bearing)

            x_smooth, y_smooth = self.smoother.smooth(cls_name, x, y)

            obj = {
                'class':      cls_name,
                'confidence': confidence,
                'x':          round(float(x_smooth), 3),
                'y':          round(float(y_smooth), 3),
                'distance':   round(float(distance), 3),
                'bearing_deg': round(float(np.degrees(bearing)), 1),
                'method':     method
            }
            objects_3d.append(obj)

            self._publish_tf(cls_name, i, x_smooth, y_smooth)

            marker = Marker()
            marker.header.frame_id = 'base_link'
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns = 'objects'
            marker.id = i
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD
            marker.pose.position.x = x_smooth
            marker.pose.position.y = y_smooth
            marker.pose.position.z = 0.5
            marker.pose.orientation.w = 1.0
            marker.scale.x = 0.3
            marker.scale.y = 0.3
            marker.scale.z = 0.3

            if cls_name == 'person':
                marker.color.r = 0.0
                marker.color.g = 1.0
                marker.color.b = 0.0
            elif cls_name == 'bottle':
                marker.color.r = 0.0
                marker.color.g = 0.0
                marker.color.b = 1.0
            else:
                marker.color.r = 1.0
                marker.color.g = 0.5
                marker.color.b = 0.0

            marker.color.a = float(confidence)
            marker.lifetime.sec = 1
            markers.markers.append(marker)

            self.get_logger().info(
                f'{cls_name}: {distance:.2f} m, '
                f'angle {np.degrees(bearing):.1f}°, method={method}')

        if objects_3d:
            self.objects_pub.publish(String(data=json.dumps(objects_3d)))
            self.marker_pub.publish(markers)

    def _pixel_to_bearing(self, u):
        fx = self.K[0, 0]
        cx = self.K[0, 2]
        return np.arctan2(cx - u, fx)

    def _depth_lidar(self, bearing, bbox_w):
        scan = self.last_scan
        angle_tol = np.arctan2(bbox_w / 2, self.K[0, 0]) + 0.1

        distances = []
        for i, r in enumerate(scan.ranges):
            if not (scan.range_min <= r <= scan.range_max):
                continue
            if np.isnan(r) or np.isinf(r):
                continue
            angle = scan.angle_min + i * scan.angle_increment
            if abs(angle - bearing) < angle_tol:
                distances.append(r)

        return float(np.median(distances)) if distances else None

    def _depth_ground_plane(self, v_bottom):
        fy = self.K[1, 1]
        cy = self.K[1, 2]
        angle_pixel = np.arctan2(v_bottom - cy, fy)
        if angle_pixel > 0.01:
            return float(self.h_cam / np.tan(angle_pixel))
        return None

    def _depth_known_size(self, bbox_w_pixels, real_w):
        if bbox_w_pixels < 10:
            return None
        return float((real_w * self.K[0, 0]) / bbox_w_pixels)

    def _publish_tf(self, cls_name, obj_id, x, y):
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'base_link'
        t.child_frame_id  = f'detected_{cls_name}_{obj_id}'
        t.transform.translation.x = x
        t.transform.translation.y = y
        t.transform.translation.z = 0.0
        t.transform.rotation.w = 1.0
        self.tf_broadcaster.sendTransform(t)

def main():
    rclpy.init()
    node = ObjectLocalizerMarkers()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
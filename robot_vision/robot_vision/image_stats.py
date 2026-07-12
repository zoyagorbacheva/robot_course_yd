#!/usr/bin/env python3
"""
image_stats.py
Вычисляет статистику каждого кадра: яркость, доминирующий цвет, самый яркий пиксель
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import numpy as np

class ImageStats(Node):
    def __init__(self):
        super().__init__('image_stats')
        self.bridge = CvBridge()
        self.sub = self.create_subscription(
            Image, '/camera/image_raw', self.analyze, 10)
        self.frame_count = 0

    def analyze(self, msg):
        self.frame_count += 1
        if self.frame_count % 30 != 0:
            return

        cv_image = self.bridge.imgmsg_to_cv2(msg, 'bgr8')

        gray = cv2.cvtColor(cv_image, cv2.COLOR_BGR2GRAY)
        mean_brightness = float(np.mean(gray))

        max_idx = np.argmax(gray)
        max_y, max_x = np.unravel_index(max_idx, gray.shape)
        max_val = gray[max_y, max_x]

        b_mean = float(np.mean(cv_image[:, :, 0]))
        g_mean = float(np.mean(cv_image[:, :, 1]))
        r_mean = float(np.mean(cv_image[:, :, 2]))

        self.get_logger().info(
            f'Яркость: {mean_brightness:.1f} | '
            f'Макс. пиксель: ({max_x},{max_y})={max_val} | '
            f'Цвет B={b_mean:.0f} G={g_mean:.0f} R={r_mean:.0f}'
        )

def main():
    rclpy.init()
    node = ImageStats()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

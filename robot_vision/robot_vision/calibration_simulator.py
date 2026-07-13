#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import numpy as np
import time
import os

class CalibrationSimulator(Node):
    def __init__(self):
        super().__init__('calibration_simulator')
        self.publisher = self.create_publisher(Image, '/camera/image_raw', 10)
        self.bridge = CvBridge()
        self.width = 640
        self.height = 480
        self.fps = 30
        self.timer = self.create_timer(1.0 / self.fps, self.publish_frame)
        self.start_time = time.time()

        chessboard_path = os.path.expanduser('~/ros2_ws/chessboard_10x7.png')
        self.chessboard = cv2.imread(chessboard_path)
        if self.chessboard is None:
            self.get_logger().error(f'Cannot load chessboard from {chessboard_path}')
            return

        self.chessboard = cv2.resize(self.chessboard, (self.width, self.height))
        self.get_logger().info('Calibration simulator started')

    def publish_frame(self):
        t = time.time() - self.start_time

        img = self.chessboard.copy()
        rows, cols = img.shape[:2]

        angle = 10 * np.sin(t * 0.1)
        M_rot = cv2.getRotationMatrix2D((cols/2, rows/2), angle, 1.0)
        img = cv2.warpAffine(img, M_rot, (cols, rows), borderMode=cv2.BORDER_CONSTANT, borderValue=(200, 200, 200))

        tx = 30 * np.sin(t * 0.05)
        ty = 20 * np.cos(t * 0.07)
        M_trans = np.float32([[1, 0, tx], [0, 1, ty]])
        img = cv2.warpAffine(img, M_trans, (cols, rows), borderMode=cv2.BORDER_CONSTANT, borderValue=(200, 200, 200))

        msg = self.bridge.cv2_to_imgmsg(img, 'bgr8')
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'camera_link'
        self.publisher.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = CalibrationSimulator()
    if node.chessboard is not None:
        rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
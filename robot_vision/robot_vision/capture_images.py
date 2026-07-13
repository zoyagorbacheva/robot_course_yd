#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import os

class ImageCapture(Node):
    def __init__(self):
        super().__init__('image_capture')
        self.subscription = self.create_subscription(Image, '/camera/image_raw', self.image_callback, 10)
        self.bridge = CvBridge()
        self.output_dir = os.path.expanduser('~/calibration_images')
        os.makedirs(self.output_dir, exist_ok=True)
        self.count = 0
        cv2.namedWindow('Capture')

    def image_callback(self, msg):
        img = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        display = img.copy()
        cv2.putText(display, f'Images: {self.count}', (10, 30),
                   cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
        cv2.imshow('Capture', display)

        key = cv2.waitKey(10) & 0xFF
        if key == ord(' '):
            filename = f"{self.output_dir}/calib_{self.count:02d}.png"
            cv2.imwrite(filename, img)
            self.get_logger().info(f'Saved: {filename}')
            self.count += 1
        elif key == 27:
            self.get_logger().info(f'Captured {self.count} images')
            cv2.destroyAllWindows()
            rclpy.shutdown()
            exit(0)

def main(args=None):
    rclpy.init(args=args)
    node = ImageCapture()
    rclpy.spin(node)

if __name__ == '__main__':
    main()
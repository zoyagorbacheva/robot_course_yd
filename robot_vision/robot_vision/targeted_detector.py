#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from ultralytics import YOLO
import cv2
import os

class TargetedDetector(Node):
    def __init__(self):
        super().__init__('targeted_detector')
        
        self.model = YOLO('yolov8n.pt')
        
        self.target_classes = ['person', 'bottle', 'chair']
        self.class_ids = {'person': 0, 'bottle': 39, 'chair': 56}
        
        self.bridge = CvBridge()
        self.confidence = 0.5
        
        self.subscription = self.create_subscription(
            Image, '/camera/image_raw', self.image_callback, 10
        )
        
        self.publisher = self.create_publisher(
            Image, '/camera/targeted_detection', 10
        )
        
        self.get_logger().info('Targeted detector started')
        self.get_logger().info(f'Tracking: {self.target_classes}')
    
    def image_callback(self, msg):
        img = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        results = self.model(img, conf=self.confidence, verbose=False)
        
        counts = {'person': 0, 'bottle': 0, 'chair': 0}
        annotated = img.copy()
        
        for result in results:
            for box in result.boxes:
                class_id = int(box.cls[0])
                class_name = self.model.names[class_id]
                
                if class_name in self.target_classes:
                    counts[class_name] += 1
                    
                    x1, y1, x2, y2 = map(int, box.xyxy[0].tolist())
                    conf = float(box.conf[0])
                    
                    cv2.rectangle(annotated, (x1, y1), (x2, y2), (0, 255, 0), 2)
                    label = f"{class_name} {conf:.2f}"
                    cv2.putText(annotated, label, (x1, y1-10),
                               cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)
        
        total = sum(counts.values())
        if total > 0:
            log_msg = f"Found {counts['person']} person, {counts['bottle']} bottle, {counts['chair']} chair"
            self.get_logger().info(log_msg)
        
        annotated_msg = self.bridge.cv2_to_imgmsg(annotated, 'bgr8')
        annotated_msg.header = msg.header
        self.publisher.publish(annotated_msg)

def main(args=None):
    rclpy.init(args=args)
    node = TargetedDetector()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
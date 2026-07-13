#!/usr/bin/env python3
from ultralytics import YOLO
import cv2
import numpy as np

def main():
    model = YOLO('yolov8x.pt')

    test_img = np.zeros((480, 640, 3), dtype=np.uint8)
    cv2.putText(test_img, 'TEST IMAGE', (150, 250),
                cv2.FONT_HERSHEY_SIMPLEX, 3, (200, 200, 200), 5)

    for conf_threshold in [0.25, 0.5, 0.75, 0.9]:
        results = model(test_img, conf=conf_threshold, verbose=False)
        total = sum(len(r.boxes) for r in results)
        print(f"Confidence {conf_threshold:.2f}: найдено объектов = {total}")

if __name__ == '__main__':
    main()
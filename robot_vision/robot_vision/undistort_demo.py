#!/usr/bin/env python3
import cv2
import numpy as np
import os

def main():
    K = np.load('camera_matrix.npy')
    dist = np.load('dist_coeffs.npy')

    img = cv2.imread('test_image.jpg')
    if img is None:
        img = np.zeros((480, 640, 3), dtype=np.uint8)
        for x in range(0, 640, 40):
            cv2.line(img, (x, 0), (x, 480), (0, 255, 0), 1)
        for y in range(0, 480, 40):
            cv2.line(img, (0, y), (640, y), (0, 255, 0), 1)
        cv2.imwrite('test_image.jpg', img)
        print("Created test_image.jpg with grid lines")

    h, w = img.shape[:2]

    K_new, roi = cv2.getOptimalNewCameraMatrix(K, dist, (w, h), 1, (w, h))

    undistorted = cv2.undistort(img, K, dist, None, K_new)

    x, y, rw, rh = roi
    undistorted = undistorted[y:y+rh, x:x+rw]

    cv2.imwrite('original.png', img)
    cv2.imwrite('undistorted.png', undistorted)
    print(f"Original: {img.shape[:2]}, Undistorted: {undistorted.shape[:2]}")
    print("Compare files: original.png and undistorted.png")

if __name__ == '__main__':
    main()
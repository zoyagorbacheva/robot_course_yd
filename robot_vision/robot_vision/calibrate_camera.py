#!/usr/bin/env python3
import cv2
import numpy as np
import glob
import os

PATTERN_SIZE = (9, 6)
CELL_SIZE_MM = 25.0
IMAGES_DIR = '~/calibration_images/*.png'

def calibrate():
    obj_p = np.zeros((PATTERN_SIZE[0] * PATTERN_SIZE[1], 3), np.float32)
    obj_p[:, :2] = np.mgrid[0:PATTERN_SIZE[0], 0:PATTERN_SIZE[1]].T.reshape(-1, 2)
    obj_p *= CELL_SIZE_MM

    obj_points = []
    img_points = []

    images = glob.glob(os.path.expanduser(IMAGES_DIR))
    print(f"Found images: {len(images)}")

    success_count = 0
    for fname in images:
        img = cv2.imread(fname)
        if img is None:
            print(f"ERROR: Cannot read {fname}")
            continue
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)

        ret, corners = cv2.findChessboardCorners(gray, PATTERN_SIZE, None)

        if ret:
            criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
            corners_refined = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)

            obj_points.append(obj_p)
            img_points.append(corners_refined)
            success_count += 1
            print(f"OK: {os.path.basename(fname)}")
        else:
            print(f"NOT FOUND: {os.path.basename(fname)}")

    print(f"\nSuccessful: {success_count}/{len(images)}")

    if success_count < 10:
        print("Need at least 10 successful images!")
        return

    h, w = gray.shape
    ret, K, dist, rvecs, tvecs = cv2.calibrateCamera(
        obj_points, img_points, (w, h), None, None)

    print(f"\nReprojection error: {ret:.4f} pixels")
    print(f"\nIntrinsic matrix K:")
    print(K)
    print(f"\nDistortion coefficients:")
    print(dist)

    np.save('camera_matrix.npy', K)
    np.save('dist_coeffs.npy', dist)

    fs = cv2.FileStorage('camera_calibration.yaml', cv2.FILE_STORAGE_WRITE)
    fs.write('image_width', w)
    fs.write('image_height', h)
    fs.write('camera_matrix', K)
    fs.write('distortion_coefficients', dist)
    fs.release()

    print("\nCalibration saved: camera_calibration.yaml")

def main():
    calibrate()

if __name__ == '__main__':
    main()
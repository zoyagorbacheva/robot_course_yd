#!/usr/bin/env python3
import cv2
import glob
import os

def main():
    images = glob.glob(os.path.expanduser('~/calibration_images/*.png'))
    board_size = (9, 6)

    successful = 0

    for fname in images:
        img = cv2.imread(fname)
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        ret, corners = cv2.findChessboardCorners(gray, board_size,
            cv2.CALIB_CB_ADAPTIVE_THRESH + cv2.CALIB_CB_NORMALIZE_IMAGE)

        if ret:
            successful += 1
            print(f'✅ {os.path.basename(fname)}')
        else:
            print(f'❌ {os.path.basename(fname)}')

    print(f'\n{successful}/{len(images)} images valid')

if __name__ == '__main__':
    main()
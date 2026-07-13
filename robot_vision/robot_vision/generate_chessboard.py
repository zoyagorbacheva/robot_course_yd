#!/usr/bin/env python3
import cv2
import numpy as np

def main():
    COLS, ROWS = 10, 7
    CELL_SIZE = 80

    height = ROWS * CELL_SIZE
    width = COLS * CELL_SIZE

    board = np.zeros((height, width), dtype=np.uint8)

    for r in range(ROWS):
        for c in range(COLS):
            if (r + c) % 2 == 0:
                y1, y2 = r * CELL_SIZE, (r + 1) * CELL_SIZE
                x1, x2 = c * CELL_SIZE, (c + 1) * CELL_SIZE
                board[y1:y2, x1:x2] = 255

    cv2.imwrite('chessboard_10x7.png', board)
    print(f"chessboard_10x7.png saved: {width}x{height}")
    print(f"Internal corners: {COLS-1}x{ROWS-1}")

if __name__ == '__main__':
    main()
#!/usr/bin/env python3
"""Базовые операции с изображениями в OpenCV"""

import cv2
import numpy as np

# 1. Создать чёрное изображение 480x640
image = np.zeros((480, 640, 3), dtype=np.uint8)

# 2. Нарисовать цветные примитивы
cv2.rectangle(image, (50, 50), (200, 200), (0, 255, 0), 3)      # Зелёный прямоугольник
cv2.circle(image, (400, 240), 80, (0, 0, 255), -1)              # Красный круг (заполненный)
cv2.line(image, (0, 480), (640, 0), (255, 255, 0), 2)           # Жёлтая диагональ
cv2.putText(image, 'OpenCV!', (220, 400),
            cv2.FONT_HERSHEY_SIMPLEX, 1.5, (255, 255, 255), 3)

# 3. Вывести информацию
print(f"Форма изображения: {image.shape}")   # (480, 640, 3)
print(f"Тип данных: {image.dtype}")          # uint8
print(f"Размер в байтах: {image.nbytes}")

# 4. Прочитать значение пикселя (зелёный квадрат)
pixel = image[100, 100]
print(f"Пиксель (100,100): BGR = {pixel}")   # [0, 255, 0]

# 5. Сохранить результат
cv2.imwrite('/tmp/image_basics.png', image)
print("Сохранено: /tmp/image_basics.png")

# Дополнительно — конвертации цветовых пространств
img = cv2.imread('/tmp/image_basics.png')
gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)

cv2.imwrite('/tmp/gray.png', gray)
cv2.imwrite('/tmp/hsv.png', hsv)
print(f"Gray: {gray.shape}, HSV: {hsv.shape}")

#!/usr/bin/env python3
"""Трансформации изображений"""

import cv2
import numpy as np

# Загружаем или создаём тестовое изображение
src = np.zeros((480, 640, 3), dtype=np.uint8)
cv2.rectangle(src, (100, 100), (400, 350), (0, 120, 255), -1)
cv2.circle(src, (500, 150), 60, (255, 200, 0), -1)
cv2.putText(src, 'TEST', (200, 280), cv2.FONT_HERSHEY_SIMPLEX, 3, (255,255,255), 5)

# 1. Изменение размера
small = cv2.resize(src, None, fx=0.5, fy=0.5)
print(f"Оригинал: {src.shape[:2]}, Уменьшенное: {small.shape[:2]}")

# 2. Поворот на 30 градусов
h, w = src.shape[:2]
M = cv2.getRotationMatrix2D((w//2, h//2), 30, 1.0)
rotated = cv2.warpAffine(src, M, (w, h))

# 3. Горизонтальное отражение
flipped = cv2.flip(src, 1)

# 4. Извлечение ROI (прямоугольник из оригинала)
roi = src[100:350, 100:400]
print(f"ROI размер: {roi.shape}")

# 5. Вставка ROI в другое место
canvas = np.zeros_like(src)
canvas[10:260, 10:310] = cv2.resize(roi, (300, 250))

# Сохраняем
cv2.imwrite('/tmp/small.png', small)
cv2.imwrite('/tmp/rotated.png', rotated)
cv2.imwrite('/tmp/flipped.png', flipped)
cv2.imwrite('/tmp/roi_canvas.png', canvas)
print("Все файлы сохранены в /tmp/")

#!/usr/bin/env python3
import numpy as np

K = np.array([
    [600,   0, 320],
    [  0, 600, 240],
    [  0,   0,   1]
], dtype=np.float64)

def pixel_to_bearing(u, K):
    fx = K[0, 0]
    cx = K[0, 2]
    return np.arctan2(cx - u, fx)

def pixel_to_ray(u, v, K):
    fx, fy = K[0, 0], K[1, 1]
    cx, cy = K[0, 2], K[1, 2]
    x_norm = (u - cx) / fx
    y_norm = (v - cy) / fy
    ray = np.array([x_norm, y_norm, 1.0])
    return ray / np.linalg.norm(ray)

print("=== Test 1: Angles for different pixels ===")
test_pixels = [0, 160, 320, 480, 640]
for u in test_pixels:
    angle_deg = np.degrees(pixel_to_bearing(u, K))
    print(f"  u={u:3d} → angle = {angle_deg:+6.1f}°")

print("\n=== Test 2: Direction vectors ===")
for u, v in [(320, 240), (0, 240), (640, 240), (320, 0)]:
    ray = pixel_to_ray(u, v, K)
    print(f"  ({u:3d}, {v:3d}) → ray = [{ray[0]:+.3f}, {ray[1]:+.3f}, {ray[2]:+.3f}]")

print("\n=== Test 3: 3D position from known distance ===")
u, v = 400, 240
Z = 2.0
fx, fy = K[0, 0], K[1, 1]
cx, cy = K[0, 2], K[1, 2]
X = (u - cx) / fx * Z
Y = (v - cy) / fy * Z
print(f"  Pixel ({u}, {v}), distance {Z} m")
print(f"  3D position: X={X:.2f} m, Y={Y:.2f} m, Z={Z:.2f} m")
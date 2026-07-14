#!/usr/bin/env python3
import numpy as np

K = np.array([[600, 0, 320], [0, 600, 240], [0, 0, 1]], dtype=np.float64)

def depth_from_ground_plane(v_bottom, K, h_camera, pitch=0.0):
    fy = K[1, 1]
    cy = K[1, 2]
    angle_pixel = np.arctan2(v_bottom - cy, fy)
    angle_total = pitch + angle_pixel
    if angle_total > 0.01:
        return h_camera / np.tan(angle_total)
    return None

def depth_from_known_size(bbox_width_pixels, real_width_m, K):
    fx = K[0, 0]
    if bbox_width_pixels < 1:
        return None
    return (real_width_m * fx) / bbox_width_pixels

H_CAMERA = 0.15

print("=== Ground Plane Method ===")
print(f"Camera height: {H_CAMERA*100:.0f} cm")
for v_bottom in [250, 300, 350, 400, 450]:
    d = depth_from_ground_plane(v_bottom, K, H_CAMERA)
    status = f"{d:.2f} m" if d else "horizon (inf)"
    print(f"  v_bottom={v_bottom} → distance = {status}")

print("\n=== Known Size Method (person: width ~50 cm) ===")
for bbox_w in [50, 100, 150, 200, 300]:
    d = depth_from_known_size(bbox_w, 0.5, K)
    print(f"  bbox_width={bbox_w} px → distance = {d:.2f} m")

print("\n=== Calculation Task ===")
d = depth_from_ground_plane(350, K, 0.20)
print(f"  h_camera=20 cm, v_bottom=350 → distance = {d:.2f} m")
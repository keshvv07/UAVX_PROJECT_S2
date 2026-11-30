"""Locate red rescue markers in a calibrated downward-facing camera image."""
import math

import cv2


def locate_markers(rgb, intrinsics, e0, n0, height, yaw, min_area=120):
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    mask = cv2.inRange(hsv, (0, 120, 70), (10, 255, 255)) | cv2.inRange(hsv, (170, 120, 70), (180, 255, 255))
    count, _, stats, centroids = cv2.connectedComponentsWithStats(mask)
    fx, fy, cx, cy = intrinsics
    found = []
    for i in range(1, count):
        area = int(stats[i, cv2.CC_STAT_AREA])
        if area < min_area:
            continue
        u, v = centroids[i]
        fwd = -(v - cy) * height / fy
        left = -(u - cx) * height / fx
        east = e0 + fwd * math.cos(yaw) - left * math.sin(yaw)
        north = n0 + fwd * math.sin(yaw) + left * math.cos(yaw)
        found.append((east, north, area, u, v))
    return found

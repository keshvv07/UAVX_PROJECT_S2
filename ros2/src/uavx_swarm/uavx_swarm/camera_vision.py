"""Locate rescue targets in a calibrated downward-facing camera image.

Two detectors share one pixel -> ground projection:

* locate_markers: the red plate by colour (HSV threshold, connected components).
* locate_aruco: the ArUco plate (default DICT_4X4_50, the organisers' dictionary). It
  returns the decoded marker id with the plate centre. OpenCV's aruco module comes with
  opencv-contrib (Ubuntu's python3-opencv includes it); both the old (4.5, cv2.aruco.
  detectMarkers) and the new (>= 4.7, cv2.aruco.ArucoDetector) APIs are supported.
"""
import math

import cv2
import numpy as np

DEFAULT_DICTIONARY = "DICT_4X4_50"


def _ground(u, v, intrinsics, e0, n0, height, yaw):
    fx, fy, cx, cy = intrinsics
    fwd = -(v - cy) * height / fy
    left = -(u - cx) * height / fx
    east = e0 + fwd * math.cos(yaw) - left * math.sin(yaw)
    north = n0 + fwd * math.sin(yaw) + left * math.cos(yaw)
    return east, north


def locate_markers(rgb, intrinsics, e0, n0, height, yaw, min_area=120):
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    mask = cv2.inRange(hsv, (0, 120, 70), (10, 255, 255)) | cv2.inRange(hsv, (170, 120, 70), (180, 255, 255))
    count, _, stats, centroids = cv2.connectedComponentsWithStats(mask)
    found = []
    for i in range(1, count):
        area = int(stats[i, cv2.CC_STAT_AREA])
        if area < min_area:
            continue
        u, v = centroids[i]
        east, north = _ground(u, v, intrinsics, e0, n0, height, yaw)
        found.append((east, north, area, u, v))
    return found


def aruco_available() -> bool:
    return hasattr(cv2, "aruco")


def aruco_dictionary(name: str = DEFAULT_DICTIONARY):
    aruco = cv2.aruco
    key = getattr(aruco, name)
    if hasattr(aruco, "getPredefinedDictionary"):
        return aruco.getPredefinedDictionary(key)
    return aruco.Dictionary_get(key)                               # pragma: no cover (OpenCV < 4.7)


def _detect(gray, dictionary):
    aruco = cv2.aruco
    new_api = hasattr(aruco, "ArucoDetector")
    params = aruco.DetectorParameters() if new_api else aruco.DetectorParameters_create()
    # The marker sits on a white board only a little larger than itself; OpenCV 4.5 drops a
    # candidate whose corners are within minMarkerDistanceRate of a larger one (the board's
    # edge), which would discard the marker and keep the board. Allow close candidates.
    params.minMarkerDistanceRate = 0.01
    if new_api:
        corners, ids, _ = aruco.ArucoDetector(dictionary, params).detectMarkers(gray)
    else:                                                          # pragma: no cover (OpenCV < 4.7)
        corners, ids, _ = aruco.detectMarkers(gray, dictionary, parameters=params)
    return corners, ids


def read_aruco(rgb, dictionary: str = DEFAULT_DICTIONARY):
    """Marker ids and pixel centres/areas: [(id, u, v, area_px)]. A texture that the renderer
    mirrors is read too (the image is flipped and the centre mapped back)."""
    if not aruco_available():
        return []
    gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY) if rgb.ndim == 3 else rgb
    d = aruco_dictionary(dictionary)
    width = gray.shape[1]
    for flipped in (False, True):
        corners, ids = _detect(cv2.flip(gray, 1) if flipped else gray, d)
        if ids is None or len(ids) == 0:
            continue
        out = []
        for c, mid in zip(corners, ids.flatten()):
            pts = np.asarray(c, dtype=float).reshape(-1, 2)
            u, v = pts[:, 0].mean(), pts[:, 1].mean()
            if flipped:
                u = (width - 1) - u
            out.append((int(mid), float(u), float(v), float(abs(cv2.contourArea(pts.astype(np.float32))))))
        return out
    return []


def locate_aruco(rgb, intrinsics, e0, n0, height, yaw, dictionary: str = DEFAULT_DICTIONARY):
    """ArUco plates geolocated on the ground: [(east, north, area_px, u, v, marker_id)]."""
    found = []
    for mid, u, v, area in read_aruco(rgb, dictionary):
        east, north = _ground(u, v, intrinsics, e0, n0, height, yaw)
        found.append((east, north, area, u, v, mid))
    return found


def aruco_plate_image(marker_id: int, dictionary: str = DEFAULT_DICTIONARY, px: int = 600,
                      marker_frac: float = 0.8):
    """RGB texture for a ground plate: a white square with the marker in the middle
    (marker_frac of the side; the white margin is the quiet zone the detector needs)."""
    d = aruco_dictionary(dictionary)
    side = int(round(px * marker_frac))
    if hasattr(cv2.aruco, "generateImageMarker"):
        marker = cv2.aruco.generateImageMarker(d, int(marker_id), side)
    else:                                                          # pragma: no cover (OpenCV < 4.7)
        marker = cv2.aruco.drawMarker(d, int(marker_id), side)
    plate = np.full((px, px), 255, dtype=np.uint8)
    o = (px - side) // 2
    plate[o:o + side, o:o + side] = marker
    return cv2.cvtColor(plate, cv2.COLOR_GRAY2RGB)

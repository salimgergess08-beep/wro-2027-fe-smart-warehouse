"""Green box (crate) detection and the red shelf lip.

The box's front face is 80 mm wide (official STL), so its pixel width gives the range and its
centroid gives the lateral offset of the fork axis. The fork tine sits on the robot centre line,
so "lateral = 0" means the tine is centred in the 55 mm pallet tunnel.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import cv2
import numpy as np

from .common import CameraModel, hsv_mask

BOX_FACE_MM = 80.0


@dataclass
class BoxObs:
    lateral_mm: float      # + = box centre is to the robot's left
    range_mm: float        # horizontal distance camera -> box face
    width_px: float
    bbox: tuple            # x, y, w, h
    face_tilt_deg: float   # approx. yaw of the face (0 = square on)


def detect_boxes(bgr: np.ndarray, vcfg: dict, cam: CameraModel, box_z_mm: float) -> list[BoxObs]:
    m = hsv_mask(bgr, vcfg["box_green"])
    cnts, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    out = []
    for c in cnts:
        if cv2.contourArea(c) < vcfg.get("min_box_area_px", 600):
            continue
        x, y, w, h = cv2.boundingRect(c)
        slant = cam.range_from_width(w, BOX_FACE_MM)
        dz = cam.cam_h - (box_z_mm + 25)
        horiz = math.sqrt(max(slant * slant - dz * dz, 1.0))
        lat = cam.lateral(x + w / 2, slant)
        # face tilt: the left and right edges have different heights when the face is yawed
        cols = c.reshape(-1, 2)
        left_h = np.ptp(cols[cols[:, 0] < x + 0.15 * w][:, 1]) if np.any(cols[:, 0] < x + 0.15 * w) else h
        right_h = np.ptp(cols[cols[:, 0] > x + 0.85 * w][:, 1]) if np.any(cols[:, 0] > x + 0.85 * w) else h
        tilt = math.degrees(math.atan2(float(left_h - right_h), float(w))) * 2.0
        out.append(BoxObs(lat, horiz, w, (x, y, w, h), tilt))
    out.sort(key=lambda b: abs(b.lateral_mm) + 0.2 * b.range_mm)
    return out


def shelf_lip_angle(bgr: np.ndarray, vcfg: dict) -> float | None:
    """Angle (deg) of the dominant red shelf-lip line; 0 when the robot is square to the rack."""
    m = hsv_mask(bgr, vcfg["shelf_red"])
    pts = cv2.findNonZero(m)
    if pts is None or len(pts) < 200:
        return None
    vx, vy, _, _ = cv2.fitLine(pts, cv2.DIST_HUBER, 0, 0.01, 0.01).ravel()
    return math.degrees(math.atan2(vy, vx))

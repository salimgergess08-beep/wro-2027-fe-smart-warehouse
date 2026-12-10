"""Orange maintenance cones: detect and locate on the floor (ground-plane projection of the base)."""
from __future__ import annotations

import cv2
import numpy as np

from .common import CameraModel, hsv_mask


def detect_cones(bgr: np.ndarray, vcfg: dict, cam: CameraModel) -> list[tuple[float, float]]:
    """Returns cone positions (forward, left) in mm relative to the camera foot point."""
    m = hsv_mask(bgr, vcfg["cone_orange"])
    cnts, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    out = []
    for c in cnts:
        if cv2.contourArea(c) < vcfg.get("min_cone_area_px", 300):
            continue
        x, y, w, h = cv2.boundingRect(c)
        if h < 0.8 * w:          # cones are taller than wide (base Ø85, height 120)
            continue
        p = cam.ground_point(x + w / 2, y + h)    # bottom centre touches the floor
        if p:
            out.append(p)
    return out

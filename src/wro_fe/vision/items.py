"""Classify the small field items (cube, cylinder, pyramid – 40 x 40 x 30 mm, official STL).

Seen from the mast camera (30 deg down) the silhouettes differ:
  pyramid  -> triangle-like (3-4 polygon vertices, low fill ratio vs its bounding box)
  cube     -> straight-edged hexagon/rectangle (4-6 vertices, high fill ratio)
  cylinder -> rounded top and bottom (ellipse arcs): many vertices, high fill ratio
"""
from __future__ import annotations

import cv2
import numpy as np

from .common import hsv_mask


def classify_contour(c: np.ndarray) -> str | None:
    """Vertex count of the convex hull's polygon approximation (epsilon = 1.5 % of perimeter):
    3-4 with low fill -> pyramid, 4-6 -> cube (straight edges), >= 7 -> cylinder (curved arcs
    need many segments). Thresholds tuned on synthetic silhouettes; re-tune on real photos."""
    a = cv2.contourArea(c)
    if a < 150:
        return None
    hull = cv2.convexHull(c)
    per = cv2.arcLength(hull, True)
    n = len(cv2.approxPolyDP(hull, 0.015 * per, True))
    x, y, w, h = cv2.boundingRect(c)
    fill = a / float(w * h)
    if n == 3 or fill < 0.62:
        return "pyramid"
    if n >= 7:
        return "cylinder"
    return "cube"


def detect_items(bgr: np.ndarray, vcfg: dict) -> list[tuple[str, tuple]]:
    m = hsv_mask(bgr, vcfg["item_white"])
    cnts, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    out = []
    for c in cnts:
        k = classify_contour(c)
        if k:
            out.append((k, cv2.boundingRect(c)))
    return out

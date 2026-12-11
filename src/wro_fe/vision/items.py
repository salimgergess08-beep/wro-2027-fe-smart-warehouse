"""Classify the products (rectangular block, cylinder, pyramid – 40 x 40 x 30 mm, official STL).

Seen from the mast camera (400 mm, 45 deg down, looking into the open box) the silhouettes differ:
  pyramid  -> triangle-like (3-4 polygon vertices, low fill ratio vs its bounding box)
  block    -> straight-edged hexagon/rectangle (4-6 vertices, high fill ratio)
  cylinder -> rounded top and bottom (ellipse arcs): many vertices, high fill ratio
"""
from __future__ import annotations

import cv2
import numpy as np

from .common import hsv_mask


def classify_contour(c: np.ndarray) -> str | None:
    """Vertex count of the convex hull's polygon approximation (epsilon = 1.5 % of perimeter):
    3-4 with low fill -> pyramid, 4-6 -> block (straight edges), >= 7 -> cylinder (curved arcs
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
    return "block"


def classify_in_roi(bgr: np.ndarray, vcfg: dict, roi: tuple[int, int, int, int]) -> str | None:
    """Classify the largest silver blob inside a region of interest (one product box)."""
    x, y, w, h = [int(round(v)) for v in roi]
    H, W = bgr.shape[:2]
    x0, y0, x1, y1 = max(0, x), max(0, y), min(W, x + w), min(H, y + h)
    if x1 - x0 < 10 or y1 - y0 < 10:
        return None
    found = detect_items(bgr[y0:y1, x0:x1], vcfg)
    return found[0][0] if found else None


def detect_items(bgr: np.ndarray, vcfg: dict) -> list[tuple[str, tuple]]:
    m = hsv_mask(bgr, vcfg["item_white"])
    cnts, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    out = []
    for c in sorted(cnts, key=cv2.contourArea, reverse=True):
        k = classify_contour(c)
        if k:
            out.append((k, cv2.boundingRect(c)))
    return out

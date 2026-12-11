"""Dot-card reader (WRO 2027: 9 die-face cards, number of dots = rack unit 1..9).

Pipeline: find card(s) (bright quadrilaterals) -> perspective warp -> detect dark dots -> snap to
the 3x3 grid -> bit string key. The UNIT is the dot count; the key is compared with the official
pattern for that count (config/dot_cards.yaml) as a confidence check.
"""
from __future__ import annotations

from collections import Counter
from dataclasses import dataclass

import cv2
import numpy as np

COLOR_HUES = {"red": (0, 10), "yellow": (20, 35), "green": (40, 85), "blue": (95, 130)}


@dataclass
class CardReading:
    key: str               # bit string row-major, e.g. "101010101"
    count: int
    colors: dict           # colour -> count
    corners: np.ndarray    # 4x2 card corners in the image


def _order_corners(pts: np.ndarray) -> np.ndarray:
    pts = pts.reshape(4, 2).astype(np.float32)
    s, d = pts.sum(1), np.diff(pts, axis=1).ravel()
    return np.array([pts[np.argmin(s)], pts[np.argmin(d)], pts[np.argmax(s)], pts[np.argmax(d)]],
                    np.float32)  # tl, tr, br, bl


def find_card(bgr: np.ndarray, min_area_frac: float = 0.02) -> np.ndarray | None:
    """Largest bright convex quadrilateral = the card. Returns ordered corners or None."""
    cards = find_cards(bgr, min_area_frac)
    return cards[0] if cards else None


def find_cards(bgr: np.ndarray, min_area_frac: float = 0.002) -> list[np.ndarray]:
    """All bright convex quadrilaterals with a card-like aspect, largest first."""
    gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
    gray = cv2.GaussianBlur(gray, (5, 5), 0)
    _, th = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
    cnts, _ = cv2.findContours(th, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    H, W = gray.shape
    found = []
    for c in cnts:
        a = cv2.contourArea(c)
        if a < min_area_frac * H * W or a > 0.9 * H * W:
            continue
        x, y, w, h = cv2.boundingRect(c)
        if x <= 1 or y <= 1 or x + w >= W - 1 or y + h >= H - 1:
            continue                      # touches the image border: not a whole card
        mask = np.zeros_like(gray)
        cv2.drawContours(mask, [c], -1, 255, -1)
        if cv2.mean(gray, mask)[0] < 140:
            continue                      # a card is light paper
        hull = cv2.convexHull(c)
        approx = cv2.approxPolyDP(hull, 0.03 * cv2.arcLength(hull, True), True)
        if len(approx) == 4:
            found.append((a, _order_corners(approx)))
    found.sort(key=lambda t: -t[0])
    return [c for _, c in found]


def warp_card(bgr: np.ndarray, corners: np.ndarray, aspect: float, width: int = 200) -> np.ndarray:
    h = int(round(width * aspect))
    tl, tr, br, bl = corners
    # make the warped card portrait if the detected quad is landscape
    if np.linalg.norm(tr - tl) > np.linalg.norm(bl - tl) and aspect > 1:
        corners = np.array([bl, tl, tr, br], np.float32)
    dst = np.array([[0, 0], [width - 1, 0], [width - 1, h - 1], [0, h - 1]], np.float32)
    m = cv2.getPerspectiveTransform(corners.astype(np.float32), dst)
    return cv2.warpPerspective(bgr, m, (width, h))


def detect_dots(card: np.ndarray, cfg: dict) -> list[tuple[float, float, str]]:
    """Dots inside a warped card: list of (x_frac, y_frac, colour)."""
    h, w = card.shape[:2]
    margin = int(0.04 * min(h, w))
    inner = card[margin:h - margin, margin:w - margin]
    hsv = cv2.cvtColor(inner, cv2.COLOR_BGR2HSV)
    gray = cv2.cvtColor(inner, cv2.COLOR_BGR2GRAY)
    # "ink" = dark OR saturated pixels on a light, unsaturated card
    ink = ((gray < 110) | (hsv[..., 1] > 120)).astype(np.uint8) * 255
    ink = cv2.morphologyEx(ink, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    cnts, _ = cv2.findContours(ink, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    area_tot = inner.shape[0] * inner.shape[1]
    out = []
    for c in cnts:
        a = cv2.contourArea(c)
        if not (cfg["min_dot_area_frac"] * area_tot <= a <= cfg["max_dot_area_frac"] * area_tot):
            continue
        per = cv2.arcLength(c, True)
        circ = 4 * np.pi * a / (per * per + 1e-9)
        if circ < 0.6:
            continue
        m = cv2.moments(c)
        cx, cy = m["m10"] / m["m00"], m["m01"] / m["m00"]
        mask = np.zeros(gray.shape, np.uint8)
        cv2.drawContours(mask, [c], -1, 255, -1)
        hh, ss, vv = [float(x) for x in cv2.mean(hsv, mask)[:3]]
        colour = "black"
        if ss > 100 and vv > 60:
            for name, (lo, hi) in COLOR_HUES.items():
                if lo <= hh <= hi or (name == "red" and hh >= 170):
                    colour = name
                    break
        out.append(((cx + margin) / w, (cy + margin) / h, colour))
    return out


def dots_to_key(dots, rows: int, cols: int) -> str:
    grid = [["0"] * cols for _ in range(rows)]
    for x, y, _ in dots:
        r = min(rows - 1, int(y * rows))
        c = min(cols - 1, int(x * cols))
        grid[r][c] = "1"
    return "".join("".join(r) for r in grid)


def rotate_key(key: str, rows: int, cols: int) -> str:
    """Rotate the bit grid by 180 deg (cards are portrait, so 90 deg is not a valid placement)."""
    return key[::-1]


def canonical_key(key: str, rows: int, cols: int) -> str:
    return min(key, rotate_key(key, rows, cols))


def read_card(bgr: np.ndarray, cfg: dict) -> CardReading | None:
    corners = find_card(bgr)
    if corners is None:
        return None
    return read_card_at(bgr, corners, cfg)


def read_cards(bgr: np.ndarray, cfg: dict) -> list[CardReading]:
    """Every card visible in the frame (the robot sees 2-3 order areas at once)."""
    return [r for r in (read_card_at(bgr, c, cfg) for c in find_cards(bgr)) if r is not None]


def read_card_at(bgr: np.ndarray, corners: np.ndarray, cfg: dict) -> CardReading | None:
    card = warp_card(bgr, corners, cfg.get("card_aspect", 1.4))
    dots = detect_dots(card, cfg)
    rows, cols = cfg["grid"]["rows"], cfg["grid"]["cols"]
    key = dots_to_key(dots, rows, cols)
    if cfg.get("rotation_invariant"):
        key = canonical_key(key, rows, cols)
    return CardReading(key, len(dots), dict(Counter(d[2] for d in dots)), corners)


def vote(readings: list[CardReading | None]) -> tuple[str | None, float]:
    """Majority vote over several frames. Returns (key, agreement 0..1)."""
    keys = [r.key for r in readings if r is not None]
    if not keys:
        return None, 0.0
    k, n = Counter(keys).most_common(1)[0]
    return k, n / len(readings)


def unit_of(reading: CardReading | None, cfg: dict) -> tuple[int | None, bool]:
    """(rack unit, pattern_ok). Unit = dot count (1..9); pattern_ok = the bit pattern matches the
    official die face for that count (either 180-degree orientation)."""
    if reading is None or not 1 <= reading.count <= 9:
        return None, False
    pat = (cfg.get("patterns") or {}).get(reading.count)
    if pat is None:
        return reading.count, False
    rows, cols = cfg["grid"]["rows"], cfg["grid"]["cols"]
    ok = reading.key in (pat, rotate_key(pat, rows, cols)) or \
        reading.key == canonical_key(pat, rows, cols)
    return reading.count, ok


def vote_units(units: list[int | None]) -> tuple[int | None, float]:
    """Majority vote over several frames; None readings count against agreement."""
    vals = [u for u in units if u is not None]
    if not vals:
        return None, 0.0
    u, n = Counter(vals).most_common(1)[0]
    return u, n / len(units)

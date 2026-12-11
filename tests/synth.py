"""Synthetic test images (dot cards, items) so vision code can be tested without the robot."""
import cv2
import numpy as np


def make_card(bits: str, rows=3, cols=3, w=200, aspect=1.5, colour=(20, 20, 20)):
    h = int(w * aspect)
    card = np.full((h, w, 3), 245, np.uint8)
    r = int(0.09 * w)
    for i, b in enumerate(bits):
        if b == "1":
            rr, cc = divmod(i, cols)
            cx = int((cc + 0.5) * w / cols)
            cy = int((rr + 0.5) * h / rows)
            cv2.circle(card, (cx, cy), r, colour, -1)
    return card


def place_in_scene(card, size=(640, 480), angle=12.0, persp=0.08, bg=(60, 70, 60), seed=0):
    """Paste the card into a darker scene with rotation and some perspective."""
    rng = np.random.default_rng(seed)
    W, H = size
    scene = np.full((H, W, 3), bg, np.uint8)
    scene = cv2.add(scene, rng.integers(0, 25, scene.shape, dtype=np.uint8))
    h, w = card.shape[:2]
    src = np.float32([[0, 0], [w, 0], [w, h], [0, h]])
    c, s = np.cos(np.radians(angle)), np.sin(np.radians(angle))
    cx, cy, scale = W / 2, H / 2, 1.1
    pts = []
    for x, y in src:
        x0, y0 = (x - w / 2) * scale, (y - h / 2) * scale
        pts.append([cx + c * x0 - s * y0, cy + s * x0 + c * y0])
    pts = np.float32(pts)
    pts[0][0] += persp * w
    pts[1][0] -= persp * w
    m = cv2.getPerspectiveTransform(src, pts)
    warped = cv2.warpPerspective(card, m, (W, H))
    mask = cv2.warpPerspective(np.full((h, w), 255, np.uint8), m, (W, H))
    scene[mask > 0] = warped[mask > 0]
    return scene


def multi_card_scene(keys, size=(1280, 720), bg=(70, 80, 70)):
    """Several upright cards side by side (like order areas 1-3 seen from the reading pose)."""
    W, H = size
    scene = np.full((H, W, 3), bg, np.uint8)
    n = len(keys)
    for i, k in enumerate(keys):
        if k is None:
            continue
        card = make_card(k, w=160)
        h, w = card.shape[:2]
        x0 = int((i + 0.5) * W / n - w / 2)
        y0 = (H - h) // 2
        scene[y0:y0 + h, x0:x0 + w] = card
    return scene


def item_image(kind: str, size=(320, 240)):
    W, H = size
    img = np.full((H, W, 3), (40, 40, 40), np.uint8)
    white = (235, 235, 235)
    cx, cy = W // 2, H // 2
    if kind == "block":      # perspective hexagon (top face visible)
        pts = np.int32([[cx - 40, cy - 25], [cx - 15, cy - 45], [cx + 45, cy - 45],
                        [cx + 45, cy + 35], [cx + 20, cy + 55], [cx - 40, cy + 55]])
        cv2.fillPoly(img, [pts], white)
    elif kind == "cylinder":  # rectangle + elliptical top/bottom
        cv2.rectangle(img, (cx - 40, cy - 35), (cx + 40, cy + 35), white, -1)
        cv2.ellipse(img, (cx, cy - 35), (40, 18), 0, 0, 360, white, -1)
        cv2.ellipse(img, (cx, cy + 35), (40, 18), 0, 0, 180, white, -1)
    elif kind == "pyramid":
        pts = np.int32([[cx - 50, cy + 45], [cx + 50, cy + 45], [cx + 10, cy - 50]])
        cv2.fillPoly(img, [pts], white)
    return img

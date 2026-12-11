"""Shared vision helpers: HSV masks and the camera ground-plane model."""
from __future__ import annotations

import math

import cv2
import numpy as np


def hsv_mask(bgr: np.ndarray, spec) -> np.ndarray:
    """spec = {"lo":[h,s,v], "hi":[h,s,v]} or a list of such dicts (OR-ed, e.g. red wraps at 180)."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    specs = spec if isinstance(spec, list) else [spec]
    m = np.zeros(hsv.shape[:2], np.uint8)
    for s in specs:
        m |= cv2.inRange(hsv, np.array(s["lo"], np.uint8), np.array(s["hi"], np.uint8))
    k = np.ones((3, 3), np.uint8)
    return cv2.morphologyEx(cv2.morphologyEx(m, cv2.MORPH_OPEN, k), cv2.MORPH_CLOSE, k)


class CameraModel:
    """Pinhole camera on the mast: height h (mm), pitched down by `pitch_deg`, horizontal FOV."""

    def __init__(self, width: int, height: int, hfov_deg: float, cam_height: float,
                 pitch_deg: float):
        self.w, self.h = width, height
        self.f = (width / 2) / math.tan(math.radians(hfov_deg) / 2)
        self.cx, self.cy = width / 2, height / 2
        self.cam_h = cam_height
        self.pitch = math.radians(pitch_deg)

    def ground_point(self, u: float, v: float) -> tuple[float, float] | None:
        """Pixel on the floor -> (forward, left) in mm relative to the camera's foot point."""
        return self.plane_point(u, v, 0.0)

    def plane_point(self, u: float, v: float, z: float) -> tuple[float, float] | None:
        """Pixel -> (forward, left) where its ray meets the horizontal plane at height z (mm)."""
        a = self.pitch + math.atan2(v - self.cy, self.f)     # angle below horizontal
        dz = self.cam_h - z
        if a <= math.radians(1) or dz <= 0:
            return None
        fwd = dz / math.tan(a)
        slant = math.hypot(fwd, dz)
        left = -(u - self.cx) * slant / math.hypot(self.f, v - self.cy) if self.f else 0.0
        return fwd, left

    def project(self, fwd: float, left: float, z: float) -> tuple[float, float] | None:
        """(forward, left, height) relative to the camera foot point -> pixel (u, v); inverse of
        plane_point(). None if the point is behind the camera."""
        dz = self.cam_h - z
        # rotate into the camera frame: optical axis pitched down by `pitch`
        zc = fwd * math.cos(self.pitch) + dz * math.sin(self.pitch)       # depth along the axis
        yc = -fwd * math.sin(self.pitch) + dz * math.cos(self.pitch)      # down in the image
        if zc <= 1:
            return None
        return self.cx - self.f * left / zc, self.cy + self.f * yc / zc

    def range_from_width(self, width_px: float, real_mm: float) -> float:
        return self.f * real_mm / max(width_px, 1e-6)

    def lateral(self, u: float, rng: float) -> float:
        """Left offset (mm) of pixel column u at slant range rng."""
        return -(u - self.cx) * rng / self.f

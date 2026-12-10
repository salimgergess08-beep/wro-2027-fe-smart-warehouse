"""Dead-reckoning pose estimate: encoder distance + IMU yaw (with a steering-model fallback).

The IMU (BNO085 game rotation vector) gives a drift-free-ish heading over a 3-minute run; the
encoder gives distance. Pose is RESET from vision/ToF at known features (see `correct`).
"""
from __future__ import annotations

import math

from ..geometry import Pose, wrap_deg


class Odometry:
    def __init__(self, start: Pose, wheelbase: float, mm_per_count: float = 0.2246,
                 imu_weight: float = 0.98):
        self.pose = Pose(start.x, start.y, start.th)
        self.th0 = start.th
        self.L = wheelbase
        self.k = mm_per_count
        self.w = imu_weight
        self._last_count: int | None = None
        self.yaw_offset = 0.0
        self.travelled = 0.0

    def update(self, enc_count: int, steer_deg: float, imu_yaw: float | None) -> Pose:
        if self._last_count is None:
            self._last_count = enc_count
            return self.pose
        d = (enc_count - self._last_count) * self.k
        self._last_count = enc_count
        self.travelled += abs(d)
        model_th = self.pose.th + math.degrees(d * math.tan(math.radians(steer_deg)) / self.L)
        if imu_yaw is not None:
            imu_th = wrap_deg(self.th0 + imu_yaw + self.yaw_offset)
            th_new = wrap_deg(model_th + self.w * wrap_deg(imu_th - model_th))
        else:
            th_new = wrap_deg(model_th)
        mid = math.radians(self.pose.th + wrap_deg(th_new - self.pose.th) / 2)
        self.pose = Pose(self.pose.x + d * math.cos(mid), self.pose.y + d * math.sin(mid), th_new)
        return self.pose

    def correct(self, x: float | None = None, y: float | None = None, th: float | None = None,
                imu_yaw: float | None = None) -> None:
        """Re-localise from an external measurement (any subset of x, y, heading)."""
        if x is not None:
            self.pose.x = x
        if y is not None:
            self.pose.y = y
        if th is not None:
            self.pose.th = wrap_deg(th)
            if imu_yaw is not None:
                self.yaw_offset = wrap_deg(th - self.th0 - imu_yaw)

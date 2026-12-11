"""Dead-reckoning pose for a differential drive: wheel encoders + IMU heading.

Distance = mean of the two wheel increments. Heading = complementary blend of the encoder
heading ((dR - dL) / track) and the BNO085 game-rotation-vector yaw (weight `imu_weight`).
The pose is RESET from external measurements (station walls, aisle racks, boxes, workbench)
with `correct()`.
"""
from __future__ import annotations

import math

from ..geometry import Pose, wrap_deg


class Odometry:
    def __init__(self, start: Pose, track: float = 210.0, mm_per_count: float = 0.09778,
                 imu_weight: float = 0.98):
        self.pose = Pose(start.x, start.y, start.th)
        self.th0 = start.th
        self.track = track
        self.k = mm_per_count
        self.w = imu_weight
        self._last: tuple[int, int] | None = None
        self.yaw_offset = 0.0
        self.travelled = 0.0

    def update(self, enc_l: int, enc_r: int, imu_yaw: float | None) -> Pose:
        if self._last is None:
            self._last = (enc_l, enc_r)
            return self.pose
        dl = (enc_l - self._last[0]) * self.k
        dr = (enc_r - self._last[1]) * self.k
        self._last = (enc_l, enc_r)
        d = (dl + dr) / 2
        self.travelled += abs(d)
        enc_th = self.pose.th + math.degrees((dr - dl) / self.track)
        if imu_yaw is not None:
            imu_th = wrap_deg(self.th0 + imu_yaw + self.yaw_offset)
            th_new = wrap_deg(enc_th + self.w * wrap_deg(imu_th - enc_th))
        else:
            th_new = wrap_deg(enc_th)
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

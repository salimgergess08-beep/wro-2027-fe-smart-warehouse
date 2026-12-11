"""Motion primitives for the differential-drive robot (turns on the spot).

All loops run at CONTROL_HZ and call `tick(v, w)`, which rate-limits the command, reads
telemetry, updates odometry and checks the global time limit / abort conditions.
"""
from __future__ import annotations

import logging
import math

from ..geometry import Pose, wrap_deg
from .odometry import Odometry

log = logging.getLogger(__name__)
CONTROL_HZ = 50.0


class Abort(Exception):
    """Raised to abandon the current primitive (timeout, fault, run time over, run ended)."""


class Motion:
    def __init__(self, io, cfg: dict, start: Pose, deadline_s: float | None = None):
        self.io, self.cfg = io, cfg
        g, d = cfg["geometry"], cfg["drive"]
        k = math.pi * g["wheel_d"] / g["counts_per_rev"]
        self.odom = Odometry(start, g["track"], k)
        self.deadline = deadline_s
        self.v_cmd = 0.0
        self.w_cmd = 0.0
        self.max_acc = d["max_accel"]
        self.max_wacc = d["max_ang_accel"]
        self.turn_rate = d["turn_rate"]
        self.tel = io.telemetry()

    @property
    def pose(self) -> Pose:
        return self.odom.pose

    # ------------------------------------------------------------------ basic loop
    def tick(self, v: float, w: float) -> Pose:
        dt = 1.0 / CONTROL_HZ
        self.v_cmd += max(-self.max_acc * dt, min(self.max_acc * dt, v - self.v_cmd))
        self.w_cmd += max(-self.max_wacc * dt, min(self.max_wacc * dt, w - self.w_cmd))
        self.io.drive(self.v_cmd, self.w_cmd)
        self.io.sleep(dt)
        self.tel = self.io.telemetry()
        if self.tel.motor_fault:
            raise Abort("motor driver fault")
        if self.tel.estop:
            raise Abort("emergency stop pressed")
        over = getattr(self.io, "run_over", None)
        if over:
            raise Abort("run ended: " + over)
        if self.deadline is not None and self.io.now() > self.deadline:
            raise Abort("run time limit")
        return self.odom.update(self.tel.enc_l, self.tel.enc_r, self.io.yaw_deg())

    def halt(self, settle_s: float = 0.12) -> None:
        t_end = self.io.now() + settle_s
        while self.io.now() < t_end or abs(self.v_cmd) > 1 or abs(self.w_cmd) > 1:
            self.tick(0.0, 0.0)

    # ------------------------------------------------------------------ turning on the spot
    def turn_to(self, heading: float, tol_deg: float = 1.0, timeout_s: float = 6.0) -> None:
        """Rotate in place to an absolute heading (shortest direction), trapezoidal rate profile."""
        t_end = self.io.now() + timeout_s
        while True:
            err = wrap_deg(heading - self.pose.th)
            if abs(err) <= tol_deg and abs(self.w_cmd) < 15:
                break
            if self.io.now() > t_end:
                raise Abort("turn timeout")
            # rate that can still stop in time: w = sqrt(2 * a * err), capped; gain near the end
            w = min(self.turn_rate, math.sqrt(2 * self.max_wacc * 0.8 * abs(err)), 4.0 * abs(err) + 4)
            self.tick(0.0, math.copysign(w, err))
        self.halt(0.08)

    # ------------------------------------------------------------------ straight lines
    def follow_segment(self, a: Pose, b: Pose, speed: float, stop_at_end: bool = True,
                       tol: float = 8.0, timeout_s: float = 20.0, check=None) -> None:
        """Drive along the line a->b (forward if speed > 0, reverse if < 0) until b is reached.
        Heading controller: w = k_th * heading error + k_e * cross-track error.
        `check(pose)` may return False to stop early (e.g. a cone ahead)."""
        seg_th = math.degrees(math.atan2(b.y - a.y, b.x - a.x))
        seg_len = math.hypot(b.x - a.x, b.y - a.y)
        rev = speed < 0
        face_th = seg_th + (180.0 if rev else 0.0)
        c, s = math.cos(math.radians(seg_th)), math.sin(math.radians(seg_th))
        t_end = self.io.now() + timeout_s
        while True:
            p = self.pose
            dx, dy = p.x - a.x, p.y - a.y
            along = dx * c + dy * s
            cross = -dx * s + dy * c                    # + = left of the line (in travel direction)
            remaining = seg_len - along
            if remaining <= tol:
                break
            if self.io.now() > t_end:
                raise Abort("segment timeout")
            if check is not None and check(p) is False:
                break
            v = abs(speed)
            if stop_at_end:      # v = sqrt(2 a d): brake so that we stop at b
                v = min(v, max(40.0, math.sqrt(2 * self.max_acc * 0.7 * max(remaining - tol, 0))))
            head_err = wrap_deg(face_th - p.th)
            cross_term = -0.25 * cross          # same sign forward and reverse (travel dir. rotates with w)
            w = max(-90.0, min(90.0, 3.0 * head_err + max(-25.0, min(25.0, cross_term))))
            self.tick(-v if rev else v, w)
        if stop_at_end:
            self.halt()

    def drive_distance(self, dist: float, speed: float, timeout_s: float = 10.0) -> float:
        """Drive straight for `dist` mm holding the current heading (speed < 0 = reverse)."""
        start = Pose(self.pose.x, self.pose.y, self.pose.th)
        end = start.forward(math.copysign(abs(dist), speed))
        self.follow_segment(start, end, speed, tol=2.0, timeout_s=timeout_s)
        return start.dist(self.pose)

    def go_to(self, target: Pose, speed: float, check=None, final_heading: float | None = None,
              stop_at_end: bool = True) -> None:
        """Turn on the spot toward the target (if more than 3 deg off), drive to it, optionally
        turn to a final heading. With stop_at_end=False the robot rolls on into the next leg."""
        if self.pose.dist(target) > 15:
            brg = self.pose.bearing_to(target)
            if speed < 0:
                brg += 180
            if abs(wrap_deg(brg - self.pose.th)) > (3 if abs(self.v_cmd) < 50 else 12):
                self.turn_to(brg, tol_deg=2.0)
            self.follow_segment(Pose(self.pose.x, self.pose.y), target, speed, check=check,
                                stop_at_end=stop_at_end, tol=8.0 if stop_at_end else 30.0)
        if final_heading is not None:
            self.turn_to(final_heading)

    def shift_sideways(self, lateral: float, speed: float = 80.0) -> None:
        """Move `lateral` mm to the left (negative = right) keeping the heading: turn 90 deg on the
        spot, drive, turn back. Exact for a differential drive (no multi-point manoeuvre)."""
        if abs(lateral) < 1.5:
            return
        h0 = self.pose.th
        self.turn_to(h0 + math.copysign(90, lateral), tol_deg=0.7)
        self.drive_distance(abs(lateral), speed)
        self.turn_to(h0, tol_deg=0.7)

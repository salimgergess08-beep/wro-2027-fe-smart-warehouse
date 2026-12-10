"""Motion primitives for a car-like (Ackermann) robot.

All loops run at CONTROL_HZ and call `tick()`, which reads telemetry, updates odometry and
checks the global time limit / abort conditions.
"""
from __future__ import annotations

import logging
import math

from ..geometry import Pose, wrap_deg
from .odometry import Odometry

log = logging.getLogger(__name__)
CONTROL_HZ = 50.0


class Abort(Exception):
    """Raised to abandon the current primitive (timeout, fault, run time over)."""


class Motion:
    def __init__(self, io, cfg: dict, start: Pose, deadline_s: float | None = None):
        self.io, self.cfg = io, cfg
        g = cfg["geometry"]
        self.L = g["wheelbase"]
        self.max_steer = g["steer_max_deg"]
        self.odom = Odometry(start, self.L, getattr(io, "mm_per_count", 0.2246))
        self.deadline = deadline_s
        self.v_cmd = 0.0
        self.max_acc = cfg["drive"]["max_accel"]
        self.tel = io.telemetry()

    # ------------------------------------------------------------------ basic loop
    @property
    def pose(self) -> Pose:
        return self.odom.pose

    def tick(self, v: float, steer: float) -> Pose:
        dt = 1.0 / CONTROL_HZ
        dv = max(-self.max_acc * dt, min(self.max_acc * dt, v - self.v_cmd))
        self.v_cmd += dv
        self.io.drive(self.v_cmd, max(-self.max_steer, min(self.max_steer, steer)))
        self.io.sleep(dt)
        self.tel = self.io.telemetry()
        if self.tel.motor_fault:
            raise Abort("motor driver fault")
        if self.deadline is not None and self.io.now() > self.deadline:
            raise Abort("run time limit")
        return self.odom.update(self.tel.enc_count, self.tel.steer_deg, self.io.yaw_deg())

    def halt(self, settle_s: float = 0.15, steer: float = 0.0) -> None:
        t_end = self.io.now() + settle_s
        while self.io.now() < t_end:
            self.tick(0.0, steer)
        self.v_cmd = 0.0

    # ------------------------------------------------------------------ line tracking (Stanley)
    def follow_segment(self, a: Pose, b: Pose, speed: float, stop_at_end: bool = True,
                       tol: float = 25.0, timeout_s: float = 20.0, check=None) -> None:
        """Track the straight line a->b (forward if speed>0, reverse if speed<0) until b is passed.
        `check(pose)` may raise Abort or return False to stop early (e.g. a cone ahead)."""
        seg_th = math.degrees(math.atan2(b.y - a.y, b.x - a.x))
        seg_len = math.hypot(b.x - a.x, b.y - a.y)
        rev = speed < 0
        t_end = self.io.now() + timeout_s
        k_cross = 1.2
        while True:
            p = self.pose
            # progress along the segment and signed cross-track error (+ = left of the line)
            dx, dy = p.x - a.x, p.y - a.y
            c, s = math.cos(math.radians(seg_th)), math.sin(math.radians(seg_th))
            along = dx * c + dy * s
            cross = -dx * s + dy * c
            if along >= seg_len - tol:
                break
            if self.io.now() > t_end:
                raise Abort("segment timeout")
            if check is not None and check(p) is False:
                break
            v = speed
            remaining = seg_len - along
            if stop_at_end and remaining < 250:
                v = math.copysign(max(80.0, abs(speed) * remaining / 250), speed)
            # Stanley: heading error + atan(k*e / v)
            if not rev:
                head_err = wrap_deg(seg_th - p.th)
                steer = head_err + math.degrees(math.atan2(-k_cross * cross, max(abs(v), 50) / 10))
            else:
                # reversing: control the rear axle along the line, robot faces opposite way
                head_err = wrap_deg(seg_th + 180 - p.th)
                steer = -head_err + math.degrees(math.atan2(k_cross * cross, max(abs(v), 50) / 10))
            self.tick(v, steer)
        if stop_at_end:
            self.halt()

    def drive_distance(self, dist: float, speed: float, steer: float = 0.0,
                       hold_heading: bool = True, timeout_s: float = 10.0) -> float:
        """Drive straight (holding the current heading) for `dist` mm. Returns distance done."""
        start = Pose(self.pose.x, self.pose.y, self.pose.th)
        th = self.pose.th
        t_end = self.io.now() + timeout_s
        sign = 1 if speed >= 0 else -1
        while start.dist(self.pose) < abs(dist):
            if self.io.now() > t_end:
                raise Abort("drive_distance timeout")
            s = steer
            if hold_heading:
                err = wrap_deg(th - self.pose.th)
                s = 1.5 * err * sign
            self.tick(speed, s)
        self.halt()
        return start.dist(self.pose)

    # ------------------------------------------------------------------ heading change in tight space
    def k_turn(self, heading: float, leg_mm: float = 55.0, tol_deg: float = 4.0,
               speed: float = 150.0, max_legs: int = 30, first: str = "forward") -> None:
        """Change heading inside a small footprint: alternate SHORT forward full-lock and reverse
        opposite-lock legs (a multi-point turn), like a real forklift in an aisle.
        Short legs (~55 mm, ~12 deg each) keep the swept area close to the robot's own
        footprint; long legs make the robot wander into the racks.  `first` = "reverse" when
        the space ahead is short (e.g. facing a rack)."""
        fwd = first == "forward"
        for _ in range(max_legs):
            err = wrap_deg(heading - self.pose.th)
            if abs(err) <= tol_deg:
                return
            # forward: steer toward the target; reverse: steer away (rotates the same way)
            steer = math.copysign(self.max_steer, err) * (1 if fwd else -1)
            # don't overshoot: shorten the last leg to the remaining angle
            leg = min(leg_mm, abs(math.radians(err)) * self.L / math.tan(math.radians(self.max_steer)) + 5)
            start = Pose(self.pose.x, self.pose.y, self.pose.th)
            t_end = self.io.now() + 5.0
            while start.dist(self.pose) < leg:
                e = wrap_deg(heading - self.pose.th)
                if abs(e) <= tol_deg / 2 or math.copysign(1, e) != math.copysign(1, err):
                    break
                if self.io.now() > t_end:
                    raise Abort("k_turn leg timeout")
                self.tick(speed if fwd else -speed, steer)
            self.halt(0.08)
            fwd = not fwd
        if abs(wrap_deg(heading - self.pose.th)) > tol_deg:
            raise Abort("k_turn did not converge")

    def predict_k_turn(self, start: Pose, heading: float, leg_mm: float = 55.0, tol_deg: float = 4.0,
                       first: str = "forward") -> Pose:
        """Where will k_turn() leave the robot?  Runs the *identical* k_turn code on a noise-free
        copy of the vehicle model (hal.sim_io: bicycle model + servo slew + speed lag), so the
        prediction includes braking overshoot and steering transitions.  Used to choose the turn's
        start point so the robot ENDS on the slot line.  ~20 ms on a Pi 5."""
        from ..hal.sim_io import SimIO

        sim = SimIO(self.cfg, Pose(start.x, start.y, start.th), noise=False)
        twin = Motion(sim, self.cfg, Pose(start.x, start.y, start.th))
        try:
            twin.k_turn(heading, leg_mm=leg_mm, tol_deg=tol_deg, first=first)
        except Abort:
            pass
        return Pose(sim.true.x, sim.true.y, sim.true.th)

    def go_to(self, target: Pose, speed: float, check=None) -> None:
        """Turn toward a point (k-turn if more than ~60 deg off) then track a line to it."""
        brg = self.pose.bearing_to(target)
        if abs(wrap_deg(brg - self.pose.th)) > 60:
            self.k_turn(brg, tol_deg=8)
        self.follow_segment(Pose(self.pose.x, self.pose.y), target, speed, check=check)

"""Kinematic simulator implementing RobotIO, used for unit tests and for rehearsing mission logic.

Model: rear-axle bicycle model (Ackermann), first-order lag on speed and steering, encoder counts
derived from travelled distance, IMU yaw = true yaw + bias drift, ToF from simple wall geometry.
The world holds boxes on slots so pick/place success can be checked.
"""
from __future__ import annotations

import math
import random
from dataclasses import dataclass, field

from ..geometry import Pose
from .base import RobotIO, Telemetry


@dataclass
class SimBox:
    slot: str            # name of the slot it stands on, or "FORK"
    x: float
    y: float
    z: float             # support height


@dataclass
class SimWorld:
    boxes: dict[str, SimBox] = field(default_factory=dict)   # box id -> box
    cones: list[tuple[float, float]] = field(default_factory=list)
    obstacles: list[tuple[float, float, float, float]] = field(default_factory=list)  # x0,y0,x1,y1
    card_key: str | None = None


class SimIO(RobotIO):
    def __init__(self, robot_cfg: dict, start: Pose, world: SimWorld | None = None,
                 noise: bool = True, seed: int = 1):
        self.cfg = robot_cfg
        self.g = robot_cfg["geometry"]
        self.lift_cfg = robot_cfg["lift"]
        self.true = Pose(start.x, start.y, start.th)
        self.start_th = start.th
        self.world = world or SimWorld()
        self.rng = random.Random(seed)
        self.noise = noise
        self.t = 0.0
        self.dist = 0.0
        self.v = 0.0
        self.steer = 0.0
        self.cmd_v = 0.0
        self.cmd_steer = 0.0
        self.lift = 0.0
        self.lift_target = 0.0
        self.homed = False
        self.carrying: str | None = None
        self.yaw_bias_rate = (self.rng.uniform(-0.01, 0.01) if noise else 0.0)  # deg/s (~0.5 deg/min, BNO085 game vector)
        self.slip = (1.0 + self.rng.uniform(-0.02, 0.02)) if noise else 1.0
        self.started = False
        self.events: list[str] = []
        self.collisions = 0
        self._in_collision = False

    # ---------------------------------------------------------------- time / physics
    def now(self) -> float:
        return self.t

    def sleep(self, dt: float) -> None:
        steps = max(1, int(round(dt / 0.005)))
        h = dt / steps
        for _ in range(steps):
            self._step(h)

    def _step(self, h: float) -> None:
        self.v += (self.cmd_v - self.v) * min(1.0, h / 0.08)
        self.steer += max(-300 * h, min(300 * h, self.cmd_steer - self.steer))  # servo 0.2 s/60 deg
        d = self.v * h
        th = math.radians(self.true.th)
        self.true.x += d * math.cos(th) * self.slip
        self.true.y += d * math.sin(th) * self.slip
        self.true.th += math.degrees(d * math.tan(math.radians(self.steer)) / self.g["wheelbase"])
        self.true.th = (self.true.th + 180) % 360 - 180
        self.dist += d
        # lift at configured speed
        sp = self.lift_cfg["speed"] * h
        self.lift += max(-sp, min(sp, self.lift_target - self.lift))
        self.t += h
        hit = self._collides()
        if hit and not self._in_collision:
            self.collisions += 1
            self.events.append(f"COLLISION at {self.true.x:.0f},{self.true.y:.0f},{self.true.th:.0f}")
        self._in_collision = hit
        if self.carrying:
            b = self.world.boxes[self.carrying]
            tip = self.true.forward(self.g["fork_tip_from_rear_axle"] - 50)
            b.x, b.y = tip.x, tip.y

    def _collides(self) -> bool:
        """Robot body footprint (rear bumper to front wheels, full width; the fork is excluded
        because it is meant to enter the racks) against rectangular obstacles and cones."""
        if not self.world.obstacles and not self.world.cones:
            return False
        pts = []
        for fx in (-35.0, 65.0, self.g.get("body_front_from_rear_axle", 166.0)):
            for fy in (-95.0, 0.0, 95.0):
                r = math.radians(self.true.th)
                pts.append((self.true.x + fx * math.cos(r) - fy * math.sin(r),
                            self.true.y + fx * math.sin(r) + fy * math.cos(r)))
        for x0, y0, x1, y1 in self.world.obstacles:
            if any(x0 <= px <= x1 and y0 <= py <= y1 for px, py in pts):
                return True
        for cx, cy in self.world.cones:
            if any(math.hypot(px - cx, py - cy) < 45 for px, py in pts):
                return True
        return False

    # ---------------------------------------------------------------- actuators
    def drive(self, speed_mm_s: float, steer_deg: float) -> None:
        self.cmd_v = speed_mm_s
        lim = self.g["steer_max_deg"]
        self.cmd_steer = max(-lim, min(lim, steer_deg))

    def lift_to(self, carriage_mm: float, speed: float | None = None) -> None:
        if self.homed:
            self.lift_target = max(0.0, min(self.lift_cfg["travel"], carriage_mm))
            self._check_pick_place()

    def lift_home(self) -> None:
        self.lift = self.lift_target = 0.0
        self.homed = True

    def stop(self) -> None:
        self.cmd_v = 0.0

    # ---------------------------------------------------------------- pick / place physics (simplified)
    def tine_height(self, carriage: float | None = None) -> float:
        return self.lift_cfg["tine_offset"] + (self.lift if carriage is None else carriage)

    def _fork_tip(self) -> Pose:
        return self.true.forward(self.g["fork_tip_from_rear_axle"])

    def _check_pick_place(self) -> None:
        """Called when a lift command is issued: decides if a box gets picked or placed."""
        tip = self._fork_tip()
        tgt = self.tine_height(self.lift_target)
        if self.carrying is None:
            for bid, b in self.world.boxes.items():
                lx, ly = self.true.to_local(b.x, b.y)
                tip_local = self.g["fork_tip_from_rear_axle"]
                inside = abs(ly) < (55 - 40) / 2 + 0.5 and tip_local - 100 < lx < tip_local + 10
                tunnel = b.z < self.tine_height() < b.z + 10 - 3
                if inside and tunnel and tgt > b.z + 10:
                    self.carrying = bid
                    b.slot = "FORK"
                    self.events.append(f"picked {bid}")
                    return
        else:
            b = self.world.boxes[self.carrying]
            b.z = tgt - 10
            if tgt < self.tine_height():          # lowering: box set down on whatever is below
                b.slot = f"placed@{tip.x:.0f},{tip.y:.0f}"
                self.events.append(f"placed {self.carrying}")
                self.carrying = None

    # ---------------------------------------------------------------- sensors
    def telemetry(self) -> Telemetry:
        n = self.rng.gauss(0, 1) if self.noise else 0.0
        return Telemetry(t_ms=int(self.t * 1000), enc_count=int(self.dist / 0.2246),
                         speed=self.v + n, steer_deg=self.steer, lift_mm=self.lift,
                         lift_homed=self.homed, lift_moving=abs(self.lift - self.lift_target) > 0.1,
                         box_seated=self.carrying is not None)

    def yaw_deg(self) -> float | None:
        n = self.rng.gauss(0, 0.2) if self.noise else 0.0
        return (self.true.th - self.start_th + self.yaw_bias_rate * self.t + n + 180) % 360 - 180

    def tof_mm(self, which: str) -> float | None:
        return None

    def battery_v(self) -> float | None:
        return 11.8

    def start_pressed(self) -> bool:
        if not self.started:
            self.started = True
            return True
        return False

    def led(self, on: bool) -> None:
        pass

    def beep(self, n: int = 1) -> None:
        self.events.append(f"beep x{n}")

    def close(self) -> None:
        pass

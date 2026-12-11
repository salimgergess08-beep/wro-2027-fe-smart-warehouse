"""Kinematic simulator implementing RobotIO (robot v3, differential drive).

Model
  * wheels: first-order speed lag (tau 60 ms), per-wheel slip factor, true track differs from the
    nominal one by up to 1 % (so odometry has realistic heading error); IMU = true heading + bias
    drift + noise
  * ToF: ray casting against walls, rack rows (side sensors at 135 mm) and the workbench (front)
  * fork: picking/placing decided geometrically from the tine pose and height (tunnel 55 x 10 mm);
    a misaligned tine PUSHES the box (and can push it off the shelf)
  * rules: collisions with racks/walls/workbench and cones are counted; entering a blocked aisle,
    or touching a cone, ends the run (GaR p.23 / p.28) -> SimIO.run_over is set
"""
from __future__ import annotations

import math
import random
from dataclasses import dataclass, field as dfield

from ..geometry import Pose, wrap_deg
from .base import RobotIO, Telemetry

TINE_W = 30.0
TUNNEL_W = 55.0
TUNNEL_H = 10.0


@dataclass
class SimBox:
    x: float
    y: float
    z: float                 # height of the surface the box stands on
    axis_deg: float          # direction of the box's 100 mm (tunnel) axis: 0 = along x, 90 = along y
    product: str | None = None
    home: str = ""           # where it started ("U5", "WB2", ...)
    on_fork: bool = False
    upright: bool = True
    moved: bool = False


@dataclass
class SimWorld:
    field: dict
    boxes: dict[str, SimBox] = dfield(default_factory=dict)
    cones: list[tuple[float, float]] = dfield(default_factory=list)
    blocked: tuple = ()                       # blocked aisle numbers
    cards: dict = dfield(default_factory=dict)  # order area -> unit number
    station: str = "A"
    mission: int = 1


class SimIO(RobotIO):
    def __init__(self, robot_cfg: dict, start: Pose, world: SimWorld | None = None,
                 noise: bool = True, seed: int = 1):
        self.cfg = robot_cfg
        self.g = robot_cfg["geometry"]
        self.lift_cfg = robot_cfg["lift"]
        self.track_mm = self.g["track"]
        self.mm_per_count = math.pi * self.g["wheel_d"] / self.g["counts_per_rev"]
        self.true = Pose(start.x, start.y, start.th)
        self.start_th = start.th
        self.world = world
        self.rng = random.Random(seed)
        self.noise = noise
        self.t = 0.0
        self.cmd = (0.0, 0.0)
        self.vl = self.vr = 0.0
        self.dl = self.dr = 0.0              # wheel distances
        self.lift = 0.0
        self.lift_target = 0.0
        self.homed = False
        self.carrying: str | None = None
        self.carry_off = (120.0, 0.0)         # carried box centre in the robot frame
        # noise level: 1 = nominal; WRO_SIM_STRESS=2 doubles every error source (robustness test)
        import os
        self.k_noise = float(os.environ.get("WRO_SIM_STRESS", "1")) if noise else 0.0
        k = self.k_noise
        r = self.rng.uniform if noise else (lambda a, b: 0.0)
        self.slip_l, self.slip_r = 1 + k * r(-0.01, 0.01), 1 + k * r(-0.01, 0.01)
        self.true_track = self.track_mm * (1 + k * r(-0.01, 0.01))
        self.yaw_bias_rate = k * r(-0.01, 0.01)
        self.started = False
        self.events: list[str] = []
        self.collisions = 0
        self._in_collision = False
        self.run_over: str | None = None
        self.start = Pose(start.x, start.y, start.th)
        self.left_start = False               # footprint completely off the start pad at some time

    # ---------------------------------------------------------------- time / physics
    def now(self) -> float:
        return self.t

    def sleep(self, dt: float) -> None:
        steps = max(1, int(round(dt / 0.005)))
        for _ in range(steps):
            self._step(dt / steps)

    def _step(self, h: float) -> None:
        v, w = self.cmd
        half = self.track_mm / 2
        tl, tr = v - math.radians(w) * half, v + math.radians(w) * half
        a = min(1.0, h / 0.06)
        self.vl += (tl - self.vl) * a
        self.vr += (tr - self.vr) * a
        dl, dr = self.vl * h * self.slip_l, self.vr * h * self.slip_r
        self.dl += self.vl * h
        self.dr += self.vr * h
        d = (dl + dr) / 2
        dth = math.degrees((dr - dl) / self.true_track)
        mid = math.radians(self.true.th + dth / 2)
        self.true.x += d * math.cos(mid)
        self.true.y += d * math.sin(mid)
        self.true.th = wrap_deg(self.true.th + dth)
        sp = self.lift_cfg["speed"] * h
        self.lift += max(-sp, min(sp, self.lift_target - self.lift))
        self.t += h
        if self.carrying:
            b = self.world.boxes[self.carrying]
            b.x, b.y = self.true.to_world(*self.carry_off)
            b.z = self.tine_height() + 3 - TUNNEL_H
            b.axis_deg = self.true.th
        if self.world is not None:
            self._check_world()
            if not self.left_start and self.true.dist(self.start) > 300:
                self.left_start = True

    # ---------------------------------------------------------------- footprint & rules
    def footprint(self, pose: Pose | None = None) -> list[tuple[float, float]]:
        """Points on the body outline (circle R172 clipped to |y|<=118, front at x=56)."""
        p = pose or self.true
        pts = []
        R, hw, xf = 172.0, 118.0, 50.0
        for ang in range(0, 360, 15):
            x, y = R * math.cos(math.radians(ang)), R * math.sin(math.radians(ang))
            x, y = min(x, xf), max(-hw, min(hw, y))
            pts.append((x, y))
        pts += [(0.0, 0.0), (xf, 0.0)]
        if self.carrying and pose is None:      # the carried box sweeps with the robot
            bx, by = self.carry_off
            pts += [(bx + dx, by + dy) for dx in (-50, 0, 50) for dy in (-40, 40)]
        c, s = math.cos(math.radians(p.th)), math.sin(math.radians(p.th))
        return [(p.x + c * x - s * y, p.y + s * x + c * y) for x, y in pts]

    def obstacles(self) -> list[tuple[float, float, float, float]]:
        f = self.world.field
        y0, y1 = f["rack_y"]
        d = f["objects"]["rack"]["depth"] / 2
        obs = [(r["x"] - d, y0, r["x"] + d, y1) for r in f["rows"].values()]
        wb = f["workbench"]
        obs.append((wb["x"] - wb["length"] / 2, wb["y_front"], wb["x"] + wb["length"] / 2, f["mat"]["y_size"]))
        return obs

    def _check_world(self) -> None:
        f = self.world.field
        body = self.footprint(self.true)
        box = []
        if self.carrying:
            bx, by = self.carry_off
            box = [self.true.to_world(bx + dx, by + dy) for dx in (-50, 0, 50) for dy in (-40, 40)]
        pts = body + box
        hit = any(not (0 <= x <= f["mat"]["x_size"] and 0 <= y <= f["mat"]["y_size"]) for x, y in pts)
        obs = self.obstacles()
        hit = hit or any(x0 <= x <= x1 and y0 <= y <= y1 for x0, y0, x1, y1 in obs for x, y in body)
        if box:
            # the carried box may enter a shelf opening (its bottom 0-20 mm above a level) and
            # pass over the workbench top; anywhere else inside a rack/workbench it collides
            zb = self.tine_height() + 3 - TUNNEL_H
            in_gap = any(-10 <= zb - h <= 20 for h in f["objects"]["rack"]["levels_mm"])
            racks, bench = obs[:-1], obs[-1]
            hit = hit or (not in_gap and any(x0 <= x <= x1 and y0 <= y <= y1
                                             for x0, y0, x1, y1 in racks for x, y in box))
            hit = hit or (zb < f["workbench"]["top_mm"] - 10 and any(
                bench[0] <= x <= bench[2] and bench[1] <= y <= bench[3] for x, y in box))
        if hit and not self._in_collision:
            self.collisions += 1
            self.events.append(f"COLLISION at {self.true.x:.0f},{self.true.y:.0f},{self.true.th:.0f}")
        self._in_collision = hit
        cone_r = f["objects"]["cone"]["base"] / 2
        for cx, cy in self.world.cones:
            if any(abs(x - cx) < cone_r and abs(y - cy) < cone_r for x, y in pts):
                self._end(f"cone touched at {cx:.0f},{cy:.0f}")
        y0, y1 = f["rack_y"]
        for a in self.world.blocked:
            ai = f["aisles"][a]
            if ai["x0"] <= self.true.x <= ai["x1"] and y0 <= self.true.y <= y1:
                self._end(f"entered blocked aisle {a}")

    def _end(self, why: str) -> None:
        if self.run_over is None:
            self.run_over = why
            self.events.append("RUN OVER: " + why)

    # ---------------------------------------------------------------- actuators
    def drive(self, v_mm_s: float, w_deg_s: float) -> None:
        if self.run_over:
            v_mm_s = w_deg_s = 0.0
        self.cmd = (v_mm_s, w_deg_s)

    def lift_to(self, carriage_mm: float, speed: float | None = None) -> None:
        if self.homed:
            tgt = max(0.0, min(self.lift_cfg["travel"], carriage_mm))
            going_up = tgt > self.lift_target
            self.lift_target = tgt
            if self.world is not None:
                self._fork_event(going_up)

    def lift_home(self) -> None:
        self.lift = self.lift_target = 0.0
        self.homed = True

    def stop(self) -> None:
        self.cmd = (0.0, 0.0)

    # ---------------------------------------------------------------- fork physics
    def tine_height(self, carriage: float | None = None) -> float:
        return self.lift_cfg["tine_offset"] + (self.lift if carriage is None else carriage)

    def _supports(self, x: float, y: float) -> list[tuple[float, str, bool]]:
        """Surfaces under (x, y): (height, name, fully_supported_test) - highest first."""
        f = self.world.field
        out = [(0.0, "floor")]
        y0, y1 = f["rack_y"]
        d = f["objects"]["rack"]["depth"] / 2
        for n, r in f["rows"].items():
            if abs(x - r["x"]) <= d and y0 <= y <= y1:
                out += [(h, f"row{n}L{i + 1}") for i, h in enumerate(f["objects"]["rack"]["levels_mm"])]
        wb = f["workbench"]
        if abs(x - wb["x"]) <= wb["length"] / 2 and wb["y_front"] <= y <= f["mat"]["y_size"]:
            out.append((wb["top_mm"], "WB"))
        return sorted(out, reverse=True)

    def _fork_event(self, going_up: bool) -> None:
        tip_x = self.g["tine_x1"]
        th_now = self.tine_height()
        if self.carrying is None and going_up:
            for bid, b in self.world.boxes.items():
                if b.on_fork or not b.upright:
                    continue
                lx, ly = self.true.to_local(b.x, b.y)
                near = lx - 50                                  # box face nearest to the robot
                depth = tip_x - near
                if depth <= 0 or depth > 160 or abs(ly) > 47.5 + TINE_W / 2:
                    continue
                if not (b.z - 1 < th_now < b.z + TUNNEL_H - 3):
                    continue                                     # tine not at tunnel height
                ang = abs(wrap_deg(b.axis_deg - self.true.th))
                ang = min(ang, 180 - ang)
                if abs(ly) <= (TUNNEL_W - TINE_W) / 2 and ang < 8 and depth >= 50:
                    self.carrying, b.on_fork, b.moved = bid, True, True
                    self.carry_off = (lx, ly)
                    self.events.append(f"picked {bid}")
                    return
                # tine hit a leg: the box is shoved along the robot heading
                push = min(depth, 100.0)
                r = math.radians(self.true.th)
                b.x += push * math.cos(r)
                b.y += push * math.sin(r)
                b.moved = True
                top = self._supports(b.x, b.y)[0][0]
                if top < b.z - 1:
                    b.z, b.upright = 0.0, False
                    self.events.append(f"pushed {bid} off its support")
                else:
                    self.events.append(f"pushed {bid} by {push:.0f} mm")
                return
        elif self.carrying is not None and not going_up:
            b = self.world.boxes[self.carrying]
            tgt = self.tine_height(self.lift_target)
            land = next(h for h, _ in self._supports(b.x, b.y) if h <= b.z + 2)
            if tgt + 3 - TUNNEL_H < land:          # the tine goes below the box support: released
                b.on_fork = False
                b.z = land
                b.axis_deg = self.true.th
                # box base 100 x 80 must be over the support with its centre, else it tips over
                b.upright = self._centre_supported(b, land)
                if not b.upright:
                    b.z = 0.0
                self.events.append(f"placed {self.carrying} at {b.x:.0f},{b.y:.0f} z={b.z:.0f}")
                self.carrying = None

    def _centre_supported(self, b: SimBox, h: float) -> bool:
        return any(abs(hh - h) < 1 for hh, _ in self._supports(b.x, b.y))

    # ---------------------------------------------------------------- sensors
    def telemetry(self) -> Telemetry:
        n = (lambda: self.rng.gauss(0, 1)) if self.noise else (lambda: 0.0)
        k = self.mm_per_count
        return Telemetry(t_ms=int(self.t * 1000), enc_l=int(self.dl / k), enc_r=int(self.dr / k),
                         v_l=self.vl + n(), v_r=self.vr + n(), lift_mm=self.lift,
                         lift_homed=self.homed, lift_moving=abs(self.lift - self.lift_target) > 0.1,
                         box_seated=self.carrying is not None)

    def yaw_deg(self) -> float | None:
        n = self.rng.gauss(0, 0.15 * self.k_noise) if self.noise else 0.0
        return wrap_deg(self.true.th - self.start_th + self.yaw_bias_rate * self.t + n)

    TOF = {"front": (52.0, 0.0, 0.0), "left": (-20.0, 118.0, 90.0), "right": (-20.0, -118.0, -90.0)}

    def tof_mm(self, which: str) -> float | None:
        if self.world is None:
            return None
        sx, sy, sa = self.TOF[which]
        p = self.true
        c, s = math.cos(math.radians(p.th)), math.sin(math.radians(p.th))
        ox, oy = p.x + c * sx - s * sy, p.y + s * sx + c * sy
        ang = math.radians(p.th + sa)
        dx, dy = math.cos(ang), math.sin(ang)
        f = self.world.field
        X, Y = f["mat"]["x_size"], f["mat"]["y_size"]
        rects = [(-100, -100, 0, Y + 100), (X, -100, X + 100, Y + 100),
                 (-100, -100, X + 100, 0), (-100, Y, X + 100, Y + 100)]
        obs = self.obstacles()
        rects += obs[:-1] if which != "front" else obs[-1:]    # side ToF at 135 mm: racks; front: bench
        best = None
        for x0, y0, x1, y1 in rects:
            t = _ray_rect(ox, oy, dx, dy, x0, y0, x1, y1)
            if t is not None and (best is None or t < best):
                best = t
        if best is None or best > 3000:
            return None
        return best + (self.rng.gauss(0, 4 * self.k_noise) if self.noise else 0.0)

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


def _ray_rect(ox, oy, dx, dy, x0, y0, x1, y1) -> float | None:
    """Distance along the ray (ox,oy)+t*(dx,dy) to an axis-aligned rectangle (slab method)."""
    tmin, tmax = 0.0, 1e9
    for o, d, lo, hi in ((ox, dx, x0, x1), (oy, dy, y0, y1)):
        if abs(d) < 1e-12:
            if not lo <= o <= hi:
                return None
        else:
            t1, t2 = (lo - o) / d, (hi - o) / d
            tmin, tmax = max(tmin, min(t1, t2)), min(tmax, max(t1, t2))
    return tmin if tmin <= tmax and tmin > 0 else None

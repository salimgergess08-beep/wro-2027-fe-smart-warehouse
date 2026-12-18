"""Python simulator for Robot 4 "Belt + Claw" (implements Robot4IO), built on the robot v3 SimIO
(same wheel, odometry, IMU and rule model) with Robot 4's body, belt, claw and front ToF.

Model (all simplifications are listed so nobody over-trusts it):
  * body: 310 x 247 chassis (corners at 198 mm radius) + 84 mm wide belt nose to x = 181.
    The nose may pass under the bottom shelf (135 mm) and over the bench edge by <= 20 mm
    (the 14 mm creep puts it 8 mm over).
  * belt: boxes sit at a local x; running the belt shifts them all. A box whose centre passes the
    front roller falls off the nose and lands 52 mm ahead (19 mm drop onto the bench = upright,
    64 mm onto the floor = tipped). The nose pushes boxes standing on the bench (the 14 mm creep).
  * claw: closing the jaws grips a box whose centre is within grip_max_offset along x,
    jaw_lateral_tol across and grip_z_tol in height of the claw. Opening releases it onto the
    highest surface under its centre (belt, shelf, bench, floor); a drop of more than 25 mm tips it.
  * not modelled: jaw / carriage collisions, belt slip, box sliding on the belt while braking.
"""
from __future__ import annotations

import math

from ..geometry import Pose, wrap_deg
from ..hal.sim_io import SimIO, _ray_rect
from ..perception import SimPerception
from ..vision import boxes as vboxes
from .hal import Robot4IO, Telemetry4

BOX_L, BOX_W, BOX_H = 100.0, 80.0, 50.0


class SimIO4(SimIO, Robot4IO):
    def __init__(self, robot_cfg: dict, start: Pose, world=None, noise: bool = True, seed: int = 1):
        c = robot_cfg["claw"]
        cfg = dict(robot_cfg)
        cfg["lift"] = {"speed": c["lift_speed"], "travel": c["lift_travel"], "tine_offset": c["lift_offset"]}
        super().__init__(cfg, start, world, noise=noise, seed=seed)
        self.c, self.b = c, robot_cfg["belt"]
        self.slide = 0.0
        self.slide_target = 0.0
        self.slide_homed = False
        self.belt_left = 0.0
        self.belt_speed = self.b["speed"]
        self.servo_deg = 90.0
        self.belt_boxes: dict[str, list[float]] = {}     # id -> [local x, local y]
        self.claw_box: str | None = None
        self.claw_off = (0.0, 0.0)                       # box centre relative to the claw centre

    # ---------------------------------------------------------------- helpers
    def claw_x(self) -> float:
        return self.c["claw_x0"] + self.slide

    def claw_bottom(self) -> float:
        return self.c["lift_offset"] + self.lift

    def on_robot(self) -> list[str]:
        return list(self.belt_boxes) + ([self.claw_box] if self.claw_box else [])

    # ---------------------------------------------------------------- physics
    def _step(self, h: float) -> None:
        sp = self.c["slide_speed"] * h
        self.slide += max(-sp, min(sp, self.slide_target - self.slide))
        if self.belt_left:
            d = math.copysign(min(abs(self.belt_left), self.belt_speed * h), self.belt_left)
            self.belt_left -= d
            if abs(self.belt_left) < 1e-6:
                self.belt_left = 0.0
            for bid in list(self.belt_boxes):
                self.belt_boxes[bid][0] += d
                self._belt_edge(bid)
        super()._step(h)
        if self.world is None:
            return
        th = self.true.th
        for bid, (lx, ly) in self.belt_boxes.items():
            bx = self.world.boxes[bid]
            bx.x, bx.y = self.true.to_world(lx, ly)
            bx.z, bx.axis_deg = self.b["top_mm"], th
        if self.claw_box:
            bx = self.world.boxes[self.claw_box]
            bx.x, bx.y = self.true.to_world(self.claw_x() + self.claw_off[0], self.claw_off[1])
            bx.z, bx.axis_deg = self.claw_bottom(), th
        self._nose_push()

    def _belt_edge(self, bid: str) -> None:
        lx, ly = self.belt_boxes[bid]
        bx = self.world.boxes[bid]
        if lx > self.b["roller_front_x"]:              # rolls off the nose
            del self.belt_boxes[bid]
            bx.on_fork = False
            bx.x, bx.y = self.true.to_world(self.cfg["geometry"]["nose_x"] + BOX_L / 2 + 2, ly)
            bx.axis_deg = self.true.th
            self._land(bid, self.b["top_mm"])
        elif lx < self.b["roller_rear_x"]:             # falls off the back
            del self.belt_boxes[bid]
            bx.on_fork = False
            bx.x, bx.y = self.true.to_world(self.b["roller_rear_x"] - BOX_L / 2, ly)
            bx.z, bx.upright = 0.0, False
            self.events.append(f"{bid} fell off the back of the belt")

    def _land(self, bid: str, z_from: float) -> None:
        bx = self.world.boxes[bid]
        # a claw lowered a few mm below a surface leaves the box standing ON it (release_drop)
        land = next(hh for hh, _ in self._supports(bx.x, bx.y) if hh <= z_from + 8)
        bx.z = land
        bx.upright = (z_from - land) <= 25
        if not bx.upright:
            bx.z = 0.0
        self.events.append(f"{bid} landed at {bx.x:.0f},{bx.y:.0f} z={bx.z:.0f} upright={bx.upright}")

    def _nose_push(self) -> None:
        """The belt nose pushes boxes standing on the bench (the 14 mm creep)."""
        f = self.world.field
        nose = self.cfg["geometry"]["nose_x"]
        hw = self.cfg["geometry"]["nose_half_width"]
        for bid, bx in self.world.boxes.items():
            if bx.on_fork or not bx.upright or abs(bx.z - f["workbench"]["top_mm"]) > 1:
                continue
            lx, ly = self.true.to_local(bx.x, bx.y)
            ang = abs(wrap_deg(bx.axis_deg - self.true.th))
            half = BOX_L / 2 if min(ang, 180 - ang) < 45 else BOX_W / 2
            rear = lx - half
            if abs(ly) < hw + BOX_W / 2 and nose - 30 < rear < nose:
                push = nose - rear
                bx.x, bx.y = self.true.to_world(lx + push, ly)
                bx.moved = True

    # ---------------------------------------------------------------- body and rules
    def _outline(self) -> tuple[list, list]:
        g = self.cfg["geometry"]
        xf, xr, hw = g["body_front"], -g["body_rear"], g["half_width"]
        body = [(x, y) for x in (xr, 0.0, xf) for y in (-hw, hw)]
        body += [(xr + (xf - xr) * k / 6, y) for k in range(7) for y in (-hw, hw)]
        body += [(x, y * hw / 3) for x in (xr, xf) for y in (-3, -2, -1, 0, 1, 2, 3)]
        nose = [(x, y) for x in (xf + 1, g["nose_x"]) for y in (-g["nose_half_width"], 0.0, g["nose_half_width"])]
        return body, nose

    def footprint(self, pose: Pose | None = None):
        p = pose or self.true
        body, nose = self._outline()
        return [p.to_world(x, y) for x, y in body + nose]

    def _check_world(self) -> None:
        f = self.world.field
        p = self.true
        body_l, nose_l = self._outline()
        body = [p.to_world(x, y) for x, y in body_l]
        nose = [p.to_world(x, y) for x, y in nose_l]
        X, Y = f["mat"]["x_size"], f["mat"]["y_size"]
        obs = self.obstacles()
        racks, bench = obs[:-1], obs[-1]
        inside = lambda pts, r: any(r[0] <= x <= r[2] and r[1] <= y <= r[3] for x, y in pts)  # noqa: E731
        hit = any(not (0 <= x <= X and 0 <= y <= Y) for x, y in body + nose)
        hit = hit or any(inside(body, r) for r in obs)
        bench_deep = (bench[0], bench[1] + 20, bench[2], bench[3])   # nose roller over the bench top
        hit = hit or inside(nose, bench_deep)
        if self.claw_box:
            zb = self.claw_bottom()
            cx = self.claw_x() + self.claw_off[0]
            pts = [p.to_world(cx + dx, self.claw_off[1] + dy) for dx in (-50, 0, 50) for dy in (-40, 40)]
            in_gap = any(-10 <= zb - lv <= 20 for lv in f["objects"]["rack"]["levels_mm"])
            under = zb + BOX_H < f["objects"]["rack"]["levels_mm"][0] - 5
            if not (in_gap or under):
                hit = hit or any(inside(pts, r) for r in racks)
            if zb < f["workbench"]["top_mm"] - 2:
                hit = hit or inside(pts, bench)
        if hit and not self._in_collision:
            self.collisions += 1
            self.events.append(f"COLLISION at {p.x:.0f},{p.y:.0f},{p.th:.0f}")
        self._in_collision = hit
        cone_r = f["objects"]["cone"]["base"] / 2
        for cx, cy in self.world.cones:
            if any(abs(x - cx) < cone_r and abs(y - cy) < cone_r for x, y in body + nose):
                self._end(f"cone touched at {cx:.0f},{cy:.0f}")
        y0, y1 = f["rack_y"]
        for a in self.world.blocked:
            ai = f["aisles"][a]
            if ai["x0"] <= p.x <= ai["x1"] and y0 <= p.y <= y1:
                self._end(f"entered blocked aisle {a}")
        if not self.left_start and self.true.dist(self.start) > 300:
            self.left_start = True

    # ---------------------------------------------------------------- actuators
    def lift_to(self, carriage_mm: float, speed: float | None = None) -> None:
        if self.homed:
            self.lift_target = max(0.0, min(self.c["lift_travel"], carriage_mm))

    def lift_home(self) -> None:
        self.lift = self.lift_target = 0.0
        self.homed = True
        self.slide = self.slide_target = 0.0
        self.slide_homed = True

    def slide_to(self, mm: float, speed: float | None = None) -> None:
        if self.slide_homed:
            self.slide_target = max(0.0, min(self.c["slide_max"], mm))

    def belt_run(self, mm: float, speed: float | None = None) -> None:
        self.belt_left = mm
        self.belt_speed = speed or self.b["speed"]

    def servo(self, deg: float) -> None:
        closing = deg > self.servo_deg + 5
        opening = deg < self.servo_deg - 5
        self.servo_deg = deg
        if self.world is None:
            return
        if closing and deg >= self.c["servo_close_deg"] - 5 and self.claw_box is None:
            self._grip()
        elif opening and self.claw_box is not None:
            self._release()

    def stop(self) -> None:
        super().stop()
        self.belt_left = 0.0
        self.slide_target = self.slide
        self.lift_target = self.lift

    def _grip(self) -> None:
        cx, cz = self.claw_x(), self.claw_bottom()
        best = None
        for bid, bx in self.world.boxes.items():
            if bid == self.claw_box or not bx.upright:
                continue
            if bid in self.belt_boxes:
                lx, ly = self.belt_boxes[bid]
            elif bx.on_fork:
                continue
            else:
                lx, ly = self.true.to_local(bx.x, bx.y)
            ang = abs(wrap_deg(bx.axis_deg - self.true.th))
            ang = min(ang, 180 - ang)
            dx = lx - cx
            if abs(dx) > 70 or abs(ly) > 60 or abs(bx.z - cz) > 30:
                continue
            ok = (abs(dx) <= self.c["grip_max_offset"] and abs(ly) <= self.c["jaw_lateral_tol"]
                  and abs(bx.z - cz) <= self.c["grip_z_tol"] and ang < 10)
            if ok and (best is None or abs(dx) < abs(best[1])):
                best = (bid, dx, ly)
            elif not ok:
                self.events.append(f"grip missed {bid}: dx={dx:.0f} dy={ly:.0f} dz={bx.z - cz:.0f} ang={ang:.0f}")
        if best is None:
            return
        bid, dx, ly = best
        self.belt_boxes.pop(bid, None)
        bx = self.world.boxes[bid]
        bx.on_fork, bx.moved = True, True
        self.claw_box, self.claw_off = bid, (dx, ly)
        self.events.append(f"gripped {bid} (dx={dx:.0f}, dy={ly:.0f})")

    def _release(self) -> None:
        bid = self.claw_box
        bx = self.world.boxes[bid]
        lx, ly = self.claw_x() + self.claw_off[0], self.claw_off[1]
        z = self.claw_bottom()
        self.claw_box = None
        b = self.b
        if b["roller_rear_x"] <= lx <= b["roller_front_x"] and abs(ly) < b["width"] / 2 \
                and z <= b["top_mm"] + 15:
            self.belt_boxes[bid] = [lx, ly]
            bx.z = b["top_mm"]
            self.events.append(f"{bid} put on the belt at x={lx:.0f}")
            return
        bx.on_fork = False
        bx.x, bx.y = self.true.to_world(lx, ly)
        bx.axis_deg = self.true.th
        self._land(bid, z)

    # ---------------------------------------------------------------- sensors
    def telemetry(self) -> Telemetry4:
        t = super().telemetry()
        return Telemetry4(t_ms=t.t_ms, enc_l=t.enc_l, enc_r=t.enc_r, v_l=t.v_l, v_r=t.v_r,
                          lift_mm=self.lift, lift_homed=self.homed,
                          lift_moving=abs(self.lift - self.lift_target) > 0.1,
                          slide_mm=self.slide, slide_homed=self.slide_homed,
                          slide_moving=abs(self.slide - self.slide_target) > 0.1,
                          belt_left=self.belt_left, belt_moving=self.belt_left != 0.0,
                          servo_deg=self.servo_deg)

    def tof_mm(self, which: str) -> float | None:
        """One VL53L0X at the belt nose, looking forward (~55 mm high: sees walls and the bench)."""
        if self.world is None or which != "front":
            return None
        p = self.true
        ox, oy = p.to_world(self.cfg["geometry"]["tof_front_x"], 0.0)
        ang = math.radians(p.th)
        dx, dy = math.cos(ang), math.sin(ang)
        f = self.world.field
        X, Y = f["mat"]["x_size"], f["mat"]["y_size"]
        rects = [(-100, -100, 0, Y + 100), (X, -100, X + 100, Y + 100),
                 (-100, -100, X + 100, 0), (-100, Y, X + 100, Y + 100), self.obstacles()[-1]]
        best = None
        for r in rects:
            t = _ray_rect(ox, oy, dx, dy, *r)
            if t is not None and (best is None or t < best):
                best = t
        if best is None or best > 1200:
            return None
        return best + (self.rng.gauss(0, 3 * self.k_noise) if self.noise else 0.0)


class SimPerception4(SimPerception):
    """Ground-truth perception with Robot 4's camera: 66 x 41 deg field of view, 430 mm high,
    pitched 35 deg down. An object is seen only if it is inside BOTH angles."""

    def __init__(self, sim, cfg, **kw):
        super().__init__(sim, cfg, **kw)
        g, c = cfg.robot["geometry"], cfg.robot["camera"]
        self.cam_h, self.pitch = g["camera_height"], g["camera_pitch_deg"]
        self.hh, self.vh = c["hfov_deg"] / 2 - 2, c["vfov_deg"] / 2 - 2     # 2 deg margin

    def seen(self, x: float, y: float, z: float, rmax: float = 1500) -> bool:
        cam = self.sim.true.forward(self.cam_x)
        fx, fy = cam.to_local(x, y)
        if fx < 30 or fx > rmax:
            return False
        down = math.degrees(math.atan2(self.cam_h - z, fx))
        return abs(math.degrees(math.atan2(fy, fx))) < self.hh and abs(down - self.pitch) < self.vh

    def box_obs(self, pose, support_mm, approach_heading=None):
        best = None
        rng = self.sim.rng
        cam = self.sim.true.forward(self.cam_x)
        for b in self.sim.world.boxes.values():
            if b.on_fork or not b.upright or abs(b.z - support_mm) > 20:
                continue
            fx, fy = cam.to_local(b.x, b.y)
            if not self.seen(b.x, b.y, b.z + BOX_H / 2, 800):
                continue
            n = rng.gauss(0, 1.5 * self.k) if self.sim.noise else 0.0
            tilt = 0.0 if approach_heading is None else wrap_deg(approach_heading - self.sim.true.th) \
                + (rng.gauss(0, 0.5 * self.k) if self.sim.noise else 0.0)
            obs = vboxes.BoxObs(fy + n, fx - BOX_L / 2 + n, 0, (0, 0, 0, 0), tilt)
            if best is None or abs(obs.lateral_mm) < abs(best.lateral_mm):
                best = obs
        return best

    def cones_world(self, pose):
        out = []
        for cx, cy in self.sim.world.cones:
            if self.seen(cx, cy, 60, 1500):
                lx, ly = self.sim.true.forward(self.cam_x).to_local(cx, cy)
                out.append(pose.forward(self.cam_x).to_world(lx, ly))
        return out

    def read_cards(self, pose, areas):
        out = {}
        for a in areas:
            x, y = self.cfg.field["order_areas"][a]
            if not all(self.seen(x, y + dy, 0, 1000) for dy in (-60, 60)):   # whole 120 mm card
                out[a] = None
                continue
            u = self.sim.world.cards.get(a)
            if u is not None and self.sim.noise and self.sim.rng.random() < self.card_error:
                u = self.sim.rng.choice([k for k in range(1, 10) if k != u])
            out[a] = u
        return out

    def products(self, pose, box_xy):
        out = []
        kinds = ["block", "cylinder", "pyramid"]
        top = self.cfg.field["workbench"]["top_mm"]
        for bx, by in box_xy:
            b = min(self.sim.world.boxes.values(), key=lambda b: math.hypot(b.x - bx, b.y - by))
            if math.hypot(b.x - bx, b.y - by) > 30 or not self.seen(b.x, b.y, top + 30, 900):
                out.append(None)
                continue
            k = b.product
            if k and self.sim.noise and self.sim.rng.random() < self.product_error:
                k = self.sim.rng.choice([q for q in kinds if q != k])
            out.append(k)
        return out

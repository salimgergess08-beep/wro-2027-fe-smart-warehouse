"""Perception layer: turns camera frames (real robot) or ground truth (simulator) into what the
missions need. Both implementations share one interface so mission code is identical."""
from __future__ import annotations

import logging
import math
import pathlib
import time

from .geometry import Pose, wrap_deg
from .vision import boxes, cones, dot_cards, items
from .vision.common import CameraModel

log = logging.getLogger(__name__)


class Perception:
    def box_obs(self, pose: Pose, support_mm: float, approach_heading: float | None = None) -> "boxes.BoxObs | None": ...
    def cones_world(self, pose: Pose) -> list[tuple[float, float]]: ...
    def read_cards(self, pose: Pose, areas: list[int]) -> dict[int, int | None]: ...
    def products(self, pose: Pose, box_xy: list[tuple[float, float]]) -> list[str | None]: ...


def _order_area_of(field: dict, x: float, y: float, max_d: float = 90.0) -> int | None:
    best = min(field["order_areas"].items(), key=lambda kv: math.hypot(kv[1][0] - x, kv[1][1] - y))
    return best[0] if math.hypot(best[1][0] - x, best[1][1] - y) <= max_d else None


class RealPerception(Perception):
    def __init__(self, io, cfg, log_dir: pathlib.Path | None = None):
        self.io, self.cfg = io, cfg
        g, c = cfg.robot["geometry"], cfg.robot["camera"]
        self.cam = CameraModel(c["size"][0], c["size"][1], c["hfov_deg"], g["camera_height"],
                               g["camera_pitch_deg"])
        self.cam_hi = CameraModel(2304, 1296, c["hfov_deg"], g["camera_height"], g["camera_pitch_deg"])
        self.cam_x = g["camera_x"]
        self.log_dir = log_dir
        self._n = 0

    def _frame(self, tag: str, hires: bool = False):
        f = self.io.frame(hires=hires)
        if f is not None and self.log_dir and self.cfg.robot["logging"]["save_images"]:
            self._n += 1
            if self._n % 10 == 0 or tag in ("card", "product", "cone"):
                import cv2
                cv2.imwrite(str(self.log_dir / f"{time.time():.3f}_{tag}.jpg"), f)
        return f

    def box_obs(self, pose, support_mm, approach_heading=None):
        f = self._frame("box")
        if f is None:
            return None
        found = boxes.detect_boxes(f, self.cfg.vision, self.cam, support_mm + 10)
        return found[0] if found else None

    def cones_world(self, pose: Pose):
        f = self._frame("cone")
        if f is None:
            return []
        cam = pose.forward(self.cam_x)
        return [cam.to_world(fwd, left) for fwd, left in cones.detect_cones(f, self.cfg.vision, self.cam)]

    def read_cards(self, pose: Pose, areas: list[int]):
        """Hi-res stills; each card's centre is projected onto the floor to find its order area;
        unit = dot count; 5-frame vote per area. Areas with no card -> None."""
        votes: dict[int, list] = {a: [] for a in areas}
        cam = pose.forward(self.cam_x)
        for _ in range(self.cfg.dot_cards.get("votes", 5)):
            f = self._frame("card", hires=True)
            seen = {a: None for a in areas}
            if f is not None:
                for r in dot_cards.read_cards(f, self.cfg.dot_cards):
                    u, v = r.corners.mean(axis=0)
                    gp = self.cam_hi.ground_point(float(u), float(v))
                    if gp is None:
                        continue
                    a = _order_area_of(self.cfg.field, *cam.to_world(*gp))
                    unit, ok = dot_cards.unit_of(r, self.cfg.dot_cards)
                    if a in seen and unit is not None:
                        seen[a] = unit if ok else unit   # pattern mismatch is logged, count still wins
                        if not ok:
                            log.warning("card in area %s: %d dots but pattern %s", a, unit, r.key)
            for a in areas:
                votes[a].append(seen[a])
        out = {}
        for a in areas:
            unit, agree = dot_cards.vote_units(votes[a])
            out[a] = unit if agree >= 0.5 else None
        return out

    def products(self, pose: Pose, box_xy):
        """Classify the product in each open box on the workbench (5 frames, majority vote)."""
        wb = self.cfg.field["workbench"]
        cam = pose.forward(self.cam_x)
        res: list[list[str]] = [[] for _ in box_xy]
        for _ in range(5):
            f = self._frame("product")
            if f is None:
                continue
            for i, (bx, by) in enumerate(box_xy):
                fwd, left = cam.to_local(bx, by)
                corners = [self.cam.project(fwd + dx, left + dy, wb["top_mm"] + dz)
                           for dx in (-50, 50) for dy in (-40, 40) for dz in (10, 50)]
                if any(c is None for c in corners):
                    continue
                us, vs = [c[0] for c in corners], [c[1] for c in corners]
                k = items.classify_in_roi(f, self.cfg.vision, (min(us), min(vs), max(us) - min(us), max(vs) - min(vs)))
                if k:
                    res[i].append(k)
        return [max(set(r), key=r.count) if r else None for r in res]


class SimPerception(Perception):
    """Ground-truth perception for the simulator, with field-of-view limits and error rates."""

    def __init__(self, sim, cfg, card_error: float = 0.02, product_error: float = 0.12):
        self.sim, self.cfg = sim, cfg
        self.cam_x = cfg.robot["geometry"]["camera_x"]
        k = getattr(sim, "k_noise", 1.0) or 1.0
        self.k = k
        self.card_error, self.product_error = card_error * k, product_error * k

    def _visible(self, pose_true: Pose, x: float, y: float, rmax: float, half_fov: float = 50) -> bool:
        cam = pose_true.forward(self.cam_x)
        fx, fy = cam.to_local(x, y)
        return 60 < fx < rmax and abs(math.degrees(math.atan2(fy, fx))) < half_fov

    def box_obs(self, pose, support_mm, approach_heading=None):
        best = None
        rng = self.sim.rng
        cam = self.sim.true.forward(self.cam_x)
        for b in self.sim.world.boxes.values():
            if b.on_fork or not b.upright or abs(b.z - support_mm) > 20:
                continue
            fx, fy = cam.to_local(b.x, b.y)
            if fx < 60 or fx > 700 or abs(fy) > fx * 0.9:
                continue
            n = rng.gauss(0, 1.5 * self.k) if self.sim.noise else 0.0
            tilt = 0.0 if approach_heading is None else wrap_deg(approach_heading - self.sim.true.th) \
                + (rng.gauss(0, 0.5 * self.k) if self.sim.noise else 0.0)
            obs = boxes.BoxObs(fy + n, fx - 50 + n, 0, (0, 0, 0, 0), tilt)
            if best is None or abs(obs.lateral_mm) < abs(best.lateral_mm):
                best = obs
        return best

    def cones_world(self, pose: Pose):
        out = []
        for cx, cy in self.sim.world.cones:
            if self._visible(self.sim.true, cx, cy, 1500):
                # report in the ROBOT's believed frame (as a real camera would)
                lx, ly = self.sim.true.forward(self.cam_x).to_local(cx, cy)
                out.append(pose.forward(self.cam_x).to_world(lx, ly))
        return out

    def read_cards(self, pose: Pose, areas: list[int]):
        out = {}
        for a in areas:
            x, y = self.cfg.field["order_areas"][a]
            if not self._visible(self.sim.true, x, y, 900):
                out[a] = None
                continue
            u = self.sim.world.cards.get(a)
            if u is not None and self.sim.noise and self.sim.rng.random() < self.card_error:
                u = self.sim.rng.choice([k for k in range(1, 10) if k != u])
            out[a] = u
        return out

    def products(self, pose: Pose, box_xy):
        out = []
        kinds = ["block", "cylinder", "pyramid"]
        for bx, by in box_xy:
            b = min(self.sim.world.boxes.values(), key=lambda b: math.hypot(b.x - bx, b.y - by))
            if math.hypot(b.x - bx, b.y - by) > 30 or not self._visible(self.sim.true, b.x, b.y, 800):
                out.append(None)
                continue
            k = b.product
            if k and self.sim.noise and self.sim.rng.random() < self.product_error:
                k = self.sim.rng.choice([q for q in kinds if q != k])
            out.append(k)
        return out

"""Perception layer: turns camera frames (real) or ground truth (sim) into what missions need."""
from __future__ import annotations

import logging
import math
import pathlib
import time

from .geometry import Pose
from .vision import boxes, cones, dot_cards, items
from .vision.common import CameraModel

log = logging.getLogger(__name__)


class Perception:
    def box_obs(self, support_mm: float, approach_heading: float | None = None) -> "boxes.BoxObs | None": ...
    def cones_world(self, pose: Pose) -> list[tuple[float, float]]: ...
    def read_card_key(self) -> tuple[str | None, float]: ...
    def item_shape(self) -> str | None: ...


class RealPerception(Perception):
    def __init__(self, io, cfg, log_dir: pathlib.Path | None = None):
        self.io, self.cfg = io, cfg
        g, c = cfg.robot["geometry"], cfg.robot["camera"]
        self.cam = CameraModel(c["size"][0], c["size"][1], c["hfov_deg"], g["camera_height"],
                               g["camera_pitch_deg"])
        self.cam_x = g["camera_x_from_rear_axle"]
        self.log_dir = log_dir
        self._n = 0

    def _frame(self, tag: str):
        f = self.io.frame()
        if f is not None and self.log_dir and self.cfg.robot["logging"]["save_images"]:
            self._n += 1
            if self._n % 10 == 0 or tag == "card":
                import cv2
                cv2.imwrite(str(self.log_dir / f"{time.time():.3f}_{tag}.jpg"), f)
        return f

    def box_obs(self, support_mm: float, approach_heading: float | None = None):
        f = self._frame("box")
        if f is None:
            return None
        found = boxes.detect_boxes(f, self.cfg.vision, self.cam, support_mm + 10)
        return found[0] if found else None

    def shelf_angle(self) -> float | None:
        f = self._frame("shelf")
        return None if f is None else boxes.shelf_lip_angle(f, self.cfg.vision)

    def cones_world(self, pose: Pose):
        f = self._frame("cone")
        if f is None:
            return []
        out = []
        cam_pose = pose.forward(self.cam_x)
        r = math.radians(pose.th)
        for fwd, left in cones.detect_cones(f, self.cfg.vision, self.cam):
            out.append((cam_pose.x + fwd * math.cos(r) - left * math.sin(r),
                        cam_pose.y + fwd * math.sin(r) + left * math.cos(r)))
        return out

    def read_card_key(self):
        reads = []
        for _ in range(self.cfg.dot_cards.get("votes", 5)):
            f = self._frame("card")
            reads.append(None if f is None else dot_cards.read_card(f, self.cfg.dot_cards))
        return dot_cards.vote(reads)

    def item_shape(self):
        f = self._frame("item")
        if f is None:
            return None
        found = items.detect_items(f, self.cfg.vision)
        return found[0][0] if found else None


class SimPerception(Perception):
    """Ground-truth perception for the simulator (with small noise)."""

    def __init__(self, sim, cfg):
        self.sim, self.cfg = sim, cfg
        self.cam_x = cfg.robot["geometry"]["camera_x_from_rear_axle"]

    def box_obs(self, support_mm: float, approach_heading: float | None = None):
        from .geometry import wrap_deg
        best = None
        cam = self.sim.true.forward(self.cam_x)
        for bid, b in self.sim.world.boxes.items():
            if b.slot == "FORK" or abs(b.z - support_mm) > 20:
                continue
            fx, fy = cam.to_local(b.x, b.y)
            if fx < 40 or fx > 900 or abs(fy) > fx * 0.9:     # outside the field of view
                continue
            face_fwd = fx - 50                                  # box centre -> front face
            n = self.sim.rng.gauss(0, 2) if self.sim.noise else 0.0
            tilt = 0.0 if approach_heading is None else wrap_deg(approach_heading - self.sim.true.th) \
                + (self.sim.rng.gauss(0, 0.7) if self.sim.noise else 0.0)
            obs = boxes.BoxObs(fy + n, face_fwd + n, 0, (0, 0, 0, 0), tilt)
            if best is None or abs(obs.lateral_mm) < abs(best.lateral_mm):
                best = obs
        return best

    def shelf_angle(self):
        return None

    def cones_world(self, pose: Pose):
        out = []
        for cx, cy in self.sim.world.cones:
            lx, ly = self.sim.true.to_local(cx, cy)
            if 0 < lx < 1200 and abs(ly) < lx:
                out.append((cx, cy))
        return out

    def read_card_key(self):
        return self.sim.world.card_key, 1.0 if self.sim.world.card_key else 0.0

    def item_shape(self):
        return None

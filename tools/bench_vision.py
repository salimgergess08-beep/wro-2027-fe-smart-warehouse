#!/usr/bin/env python3
"""Measure vision frame rate on the Pi 5 (target: >= 25 fps for box detection at 640x480).
Usage on the Pi: PYTHONPATH=src python3 tools/bench_vision.py"""
import time

from wro_fe.config import Config
from wro_fe.hal.pi_io import PiIO
from wro_fe.perception import RealPerception

cfg = Config.load()
io = PiIO(cfg.robot, cfg.pins or None, i2c=False, wait_pico=False)
p = RealPerception(io, cfg)
n, t0 = 0, time.time()
while time.time() - t0 < 10:
    p.box_obs(135)
    p.cones_world(__import__("wro_fe.geometry", fromlist=["Pose"]).Pose())
    n += 1
print(f"{n / 10:.1f} fps (box + cone pipeline)")
io.close()

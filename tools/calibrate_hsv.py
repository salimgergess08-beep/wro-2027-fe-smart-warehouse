#!/usr/bin/env python3
"""Interactive HSV threshold tuner (run on the Pi with a monitor/VNC, or on a PC with saved images).

  python3 tools/calibrate_hsv.py box_green            # live camera
  python3 tools/calibrate_hsv.py cone_orange img.jpg  # still image

Move the sliders until only the target is white in the mask window, press 's' to write the values
into config/vision.yaml, 'q' to quit. Do this at the competition venue during practice time,
with the camera's fixed exposure settings (config/robot.yaml).
"""
import pathlib
import sys

import cv2
import numpy as np
import yaml

ROOT = pathlib.Path(__file__).resolve().parents[1]
key = sys.argv[1] if len(sys.argv) > 1 else "box_green"
img_path = sys.argv[2] if len(sys.argv) > 2 else None
vpath = ROOT / "config" / "vision.yaml"
vcfg = yaml.safe_load(vpath.read_text())
spec = vcfg[key][0] if isinstance(vcfg[key], list) else vcfg[key]

cam = None
if img_path is None:
    from picamera2 import Picamera2
    rcfg = yaml.safe_load((ROOT / "config" / "robot.yaml").read_text())["camera"]
    cam = Picamera2()
    cam.configure(cam.create_preview_configuration(main={"size": tuple(rcfg["size"]), "format": "RGB888"}))
    cam.start()
    cam.set_controls({"AeEnable": False, "AwbEnable": False, "ExposureTime": rcfg["exposure_us"],
                      "AnalogueGain": rcfg["analogue_gain"], "ColourGains": tuple(rcfg["awb_gains"])})

cv2.namedWindow("mask")
for i, n in enumerate(["H", "S", "V"]):
    cv2.createTrackbar(n + " lo", "mask", spec["lo"][i], 179 if n == "H" else 255, lambda v: None)
    cv2.createTrackbar(n + " hi", "mask", spec["hi"][i], 179 if n == "H" else 255, lambda v: None)
while True:
    frame = cv2.imread(img_path) if img_path else cam.capture_array("main")
    lo = [cv2.getTrackbarPos(n + " lo", "mask") for n in "HSV"]
    hi = [cv2.getTrackbarPos(n + " hi", "mask") for n in "HSV"]
    m = cv2.inRange(cv2.cvtColor(frame, cv2.COLOR_BGR2HSV), np.array(lo), np.array(hi))
    cv2.imshow("image", frame)
    cv2.imshow("mask", m)
    k = cv2.waitKey(30) & 0xFF
    if k == ord("s"):
        new = {"lo": lo, "hi": hi}
        if isinstance(vcfg[key], list):
            vcfg[key][0] = new
        else:
            vcfg[key] = new
        vpath.write_text(yaml.safe_dump(vcfg, sort_keys=False))
        print("saved", key, new)
    elif k == ord("q"):
        break

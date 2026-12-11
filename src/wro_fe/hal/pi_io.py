"""Real-robot implementation of RobotIO (Raspberry Pi 5 + Pico 2 + sensors).

Every sensor is optional: if a driver fails to start, it is logged and the method returns None,
so the robot can still run (with reduced capability) instead of crashing at the start line.
"""
from __future__ import annotations

import logging
import threading
import time

from .base import RobotIO, Telemetry
from .pico_link import PicoLink

log = logging.getLogger(__name__)

# BCM pin numbers (see docs/04_robot_design.md §3.1)
PIN_START, PIN_START_LED, PIN_BUZZER, PIN_PICO_RUN = 5, 6, 13, 26
TOF_XSHUT = {"front": 17, "left": 27, "right": 22}
TOF_ADDR = {"front": 0x30, "left": 0x31, "right": 0x32}


class PiIO(RobotIO):
    def __init__(self, cfg: dict):
        self.cfg = cfg
        self.link = PicoLink(cfg["serial"]["port"], cfg["serial"]["baud"])
        self._last_drive = (0.0, 0.0)
        self._t0 = time.monotonic()
        self._init_gpio()
        self._init_i2c()
        self._init_camera()
        # heartbeat thread: re-sends the last drive command at 25 Hz (Pico watchdog = 250 ms)
        self._hb_run = True
        threading.Thread(target=self._heartbeat, daemon=True).start()

    # ------------------------------------------------------------------ init
    def _init_gpio(self) -> None:
        from gpiozero import Button, LED, Buzzer, DigitalOutputDevice

        self.btn = Button(PIN_START, pull_up=True, bounce_time=0.05)
        self.btn_led = LED(PIN_START_LED)
        self.buzzer = Buzzer(PIN_BUZZER)
        self.pico_run = DigitalOutputDevice(PIN_PICO_RUN, active_high=False, initial_value=False)

    def _init_i2c(self) -> None:
        self.imu = self.ina = None
        self.tof = {}
        self._yaw0 = None
        try:
            import board
            import busio

            i2c = busio.I2C(board.SCL, board.SDA, frequency=400_000)
        except Exception as e:
            log.error("I2C unavailable: %s", e)
            return
        try:
            from adafruit_bno08x import BNO_REPORT_GAME_ROTATION_VECTOR
            from adafruit_bno08x.i2c import BNO08X_I2C

            self.imu = BNO08X_I2C(i2c, address=0x4A)
            self.imu.enable_feature(BNO_REPORT_GAME_ROTATION_VECTOR)
        except Exception as e:
            log.error("BNO085 init failed: %s", e)
        try:
            from adafruit_ina219 import INA219

            self.ina = INA219(i2c)
        except Exception as e:
            log.error("INA219 init failed: %s", e)
        # VL53L1X: all share address 0x29 at power-up -> hold all in reset, wake one at a time
        try:
            import adafruit_vl53l1x
            from gpiozero import DigitalOutputDevice

            xs = {k: DigitalOutputDevice(p, initial_value=False) for k, p in TOF_XSHUT.items()}
            time.sleep(0.01)
            for name, pin in xs.items():
                pin.on()
                time.sleep(0.01)
                s = adafruit_vl53l1x.VL53L1X(i2c)
                s.set_address(TOF_ADDR[name])
                s.distance_mode = 2          # long mode: up to ~3 m (station detection sees ~1.8 m)
                s.timing_budget = 33
                s.start_ranging()
                self.tof[name] = s
            self._xshut = xs
        except Exception as e:
            log.error("VL53L1X init failed: %s", e)

    def _init_camera(self) -> None:
        self.cam = None
        try:
            from picamera2 import Picamera2

            c = self.cfg["camera"]
            cam = Picamera2()
            conf = cam.create_video_configuration(
                main={"size": tuple(c["size"]), "format": "RGB888"},
                controls={"FrameRate": c["fps"]})
            cam.configure(conf)
            self._still_cfg = cam.create_still_configuration(main={"size": (2304, 1296), "format": "RGB888"})
            cam.start()
            time.sleep(0.5)
            # Lock exposure and white balance: colour thresholds must not drift during the run
            cam.set_controls({"AeEnable": False, "AwbEnable": False,
                              "ExposureTime": c["exposure_us"], "AnalogueGain": c["analogue_gain"],
                              "ColourGains": tuple(c["awb_gains"])})
            self.cam = cam
        except Exception as e:
            log.error("camera init failed: %s", e)

    # ------------------------------------------------------------------ RobotIO
    def now(self) -> float:
        return time.monotonic() - self._t0

    def sleep(self, dt: float) -> None:
        time.sleep(max(0.0, dt))

    def _heartbeat(self) -> None:
        while self._hb_run:
            v, w = self._last_drive
            self.link.send(f"V {v:.1f} {w:.2f}")
            time.sleep(0.04)

    def drive(self, v_mm_s: float, w_deg_s: float) -> None:
        self._last_drive = (v_mm_s, w_deg_s)
        self.link.send(f"V {v_mm_s:.1f} {w_deg_s:.2f}")

    def lift_to(self, carriage_mm: float, speed: float | None = None) -> None:
        sp = speed or self.cfg["lift"]["speed"]
        self.link.send(f"L {carriage_mm:.2f} {sp:.1f}")

    def lift_home(self) -> None:
        self.link.send("H")

    def stop(self) -> None:
        self._last_drive = (0.0, 0.0)
        self.link.send("X")

    def telemetry(self) -> Telemetry:
        return self.link.telemetry()

    def yaw_deg(self) -> float | None:
        if self.imu is None:
            return None
        try:
            import math

            i, j, k, r = self.imu.game_quaternion
            yaw = math.degrees(math.atan2(2 * (r * k + i * j), 1 - 2 * (j * j + k * k)))
            if self._yaw0 is None:
                self._yaw0 = yaw
            return (yaw - self._yaw0 + 180) % 360 - 180
        except Exception:
            return None

    def tof_mm(self, which: str) -> float | None:
        s = self.tof.get(which)
        if s is None:
            return None
        try:
            if s.data_ready:
                d = s.distance            # cm or None
                s.clear_interrupt()
                return None if d is None else d * 10.0
        except Exception:
            pass
        return None

    def battery_v(self) -> float | None:
        try:
            return self.ina.bus_voltage + self.ina.shunt_voltage if self.ina else None
        except Exception:
            return None

    def frame(self, hires: bool = False):
        """Video frame (640x480) or, with hires=True, a 2304x1296 still for the dot cards.
        picamera2 "RGB888" is stored as B,G,R in memory = exactly OpenCV's BGR order."""
        if self.cam is None:
            return None
        if hires:
            return self.cam.switch_mode_and_capture_array(self._still_cfg, "main")
        return self.cam.capture_array("main")

    def start_pressed(self) -> bool:
        return self.btn.is_pressed

    def led(self, on: bool) -> None:
        self.btn_led.value = on

    def beep(self, n: int = 1) -> None:
        self.buzzer.beep(on_time=0.08, off_time=0.08, n=n, background=True)

    def reset_pico(self) -> None:
        self.pico_run.on()
        time.sleep(0.05)
        self.pico_run.off()
        time.sleep(1.0)

    def close(self) -> None:
        self._hb_run = False
        self.link.close()
        if self.cam:
            self.cam.stop()

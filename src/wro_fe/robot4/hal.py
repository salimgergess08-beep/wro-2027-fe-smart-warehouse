"""Robot 4 "Belt + Claw" hardware layer on the Raspberry Pi 5.

Robot4IO adds the belt / claw actuators to the common RobotIO interface:
    lift_to(carriage_mm)   claw carriage height above its home switch
    slide_to(mm)           claw slide 0 (back, above the front belt place) .. 110 (forward)
    belt_run(mm)           move the belt; + = boxes move toward the nose
    servo(deg)             claw jaw servo angle
    lift_home()            homes lift AND slide

Two implementations:
    PiIO4   (this file)       the real robot: Pico over UART, BNO055 + VL53L0X + INA219 on I2C, camera
    SimIO4  (robot4/sim.py)   the Python simulator
"""
from __future__ import annotations

import logging
import pathlib
import time
from dataclasses import dataclass

import yaml

from ..hal.base import RobotIO, Telemetry
from ..hal.pi_io import PiIO
from ..hal.pico_link import PicoLink

log = logging.getLogger(__name__)
PINS_FILE = pathlib.Path(__file__).resolve().parents[3] / "config" / "pins_robot4.yaml"


@dataclass
class Telemetry4(Telemetry):
    slide_mm: float = 0.0
    slide_homed: bool = False
    slide_moving: bool = False
    belt_left: float = 0.0          # mm the belt still has to run
    belt_moving: bool = False
    servo_deg: float = 90.0
    lift_stalled: bool = False
    slide_stalled: bool = False


def parse_telemetry4(line: str) -> Telemetry4 | None:
    """'T <ms> <enc_l> <enc_r> <v_l> <v_r> <lift_mm> <slide_mm> <belt_left> <servo> <flags>'."""
    p = line.split()
    if len(p) < 11 or p[0] != "T":
        return None
    try:
        f = int(p[10])
        return Telemetry4(t_ms=int(p[1]), enc_l=int(p[2]), enc_r=int(p[3]), v_l=float(p[4]),
                          v_r=float(p[5]), lift_mm=float(p[6]), slide_mm=float(p[7]),
                          belt_left=float(p[8]), servo_deg=float(p[9]),
                          lift_homed=bool(f & 1), lift_moving=bool(f & 2), slide_homed=bool(f & 4),
                          slide_moving=bool(f & 8), belt_moving=bool(f & 16), watchdog=bool(f & 32),
                          estop=bool(f & 64), lift_stalled=bool(f & 128), slide_stalled=bool(f & 256))
    except ValueError:
        return None


class Robot4IO(RobotIO):
    def slide_to(self, mm: float, speed: float | None = None) -> None: ...
    def belt_run(self, mm: float, speed: float | None = None) -> None: ...
    def servo(self, deg: float) -> None: ...


def load_pins4(path=None) -> dict:
    return yaml.safe_load(pathlib.Path(path or PINS_FILE).read_text())


class PiIO4(PiIO, Robot4IO):
    """Real Robot 4. Same design rules as PiIO (every part optional, one I2C thread, heartbeat)."""

    def __init__(self, cfg: dict, pins: dict | None = None, camera: bool = True, i2c: bool = True,
                 wait_pico: bool = True):
        self.claw = cfg["claw"]
        super().__init__(cfg, pins or load_pins4(), camera=camera, i2c=i2c, wait_pico=wait_pico)

    # ------------------------------------------------------------------ init
    def _init_gpio(self) -> None:
        p = self.pins["pi"]
        self.btn = self.btn_led = self.buzzer = self.pico_run = None
        try:
            from gpiozero import LED, Button, DigitalOutputDevice, PWMOutputDevice

            self.btn = Button(p["start_button"], pull_up=True, bounce_time=0.05)
            if p.get("start_led") is not None:
                self.btn_led = LED(p["start_led"])
            if p.get("buzzer") is not None:
                self.buzzer = PWMOutputDevice(p["buzzer"], frequency=p.get("buzzer_hz", 2700), initial_value=0)
            if p.get("pico_run") is not None:
                self.pico_run = DigitalOutputDevice(p["pico_run"], active_high=False, initial_value=False)
            self._ok("gpio")
        except Exception as e:
            self._fail("gpio", e)

    def _init_link(self) -> None:
        u = self.pins.get("uart") or self.cfg["serial"]
        try:
            self.link = PicoLink(u["port"], u["baud"], parse=parse_telemetry4, tel=Telemetry4())
            self._ok("pico_uart", f"open {u['port']}")
        except Exception as e:
            self._fail("pico_uart", e)

    def _init_i2c(self) -> None:
        a = self.pins["i2c"]
        try:
            import board
            import busio

            self._i2c = busio.I2C(board.SCL, board.SDA, frequency=a.get("frequency", 100000))
            self._ok("i2c")
        except Exception as e:
            self._fail("i2c", e)
            return
        try:   # BNO055 in IMU mode: gyro + accelerometer, no magnetometer (steel in venues)
            import adafruit_bno055

            self.imu = adafruit_bno055.BNO055_I2C(self._i2c, address=a["imu_bno055"])
            self.imu.mode = adafruit_bno055.IMUPLUS_MODE
            self._ok("imu")
        except Exception as e:
            self._fail("imu", e)
        try:
            from adafruit_ina219 import INA219

            self.ina = INA219(self._i2c, addr=a["power_ina219"])
            self._ok("ina219")
        except Exception as e:
            self._fail("ina219", e)
        try:
            import adafruit_vl53l0x

            s = adafruit_vl53l0x.VL53L0X(self._i2c, address=a["tof_vl53l0x"])
            s.measurement_timing_budget = 33000      # us
            s.start_continuous()
            self.tof["front"] = s
            self._ok("tof_front")
        except Exception as e:
            self._fail("tof_front", e)

    def _sensor_loop(self) -> None:
        n = 0
        while self._run:
            now = time.monotonic()
            s = self.tof.get("front")
            if s is not None:
                try:
                    d = s.range                     # mm; 8190 / 8191 = no target
                    self._cache["tof_front"] = (None if d <= 0 or d >= 2000 else float(d), now)
                except Exception as e:
                    self._cache["tof_front_err"] = (str(e), now)
            if self.imu is not None:
                try:
                    e = self.imu.euler               # (heading, roll, pitch), heading clockwise
                    if e and e[0] is not None:
                        self._cache["heading"] = (e[0], now)
                except Exception as e:
                    self._cache["imu_err"] = (str(e), now)
            if self.ina is not None and n % 10 == 0:
                try:
                    self._cache["bat"] = (self.ina.bus_voltage + self.ina.shunt_voltage, now)
                    self._cache["cur"] = (self.ina.current, now)
                except Exception as e:
                    self._cache["ina_err"] = (str(e), now)
            n += 1
            time.sleep(0.02)

    # ------------------------------------------------------------------ sensors
    def yaw_deg(self) -> float | None:
        h = self._cache.get("heading")
        if not h or time.monotonic() - h[1] > 0.2:
            return None
        yaw = -h[0]                                   # BNO055 heading is clockwise: + = CCW here
        if self._yaw0 is None:
            self._yaw0 = yaw
        return (yaw - self._yaw0 + 180) % 360 - 180

    # ------------------------------------------------------------------ actuators
    def lift_to(self, carriage_mm: float, speed: float | None = None) -> None:
        self.send(f"L {carriage_mm:.2f} {speed or self.claw['lift_speed']:.1f}")

    def slide_to(self, mm: float, speed: float | None = None) -> None:
        self.send(f"S {mm:.2f} {speed or self.claw['slide_speed']:.1f}")

    def belt_run(self, mm: float, speed: float | None = None) -> None:
        self.send(f"B {mm:.1f} {speed or self.cfg['belt']['speed']:.1f}")

    def servo(self, deg: float) -> None:
        self.send(f"G {deg:.0f}")

    def health(self) -> dict:
        t = self.telemetry()
        return {"status": dict(self.status), "pico_alive": bool(self.link and self.link.alive()),
                "battery_v": self.battery_v(), "yaw": self.yaw_deg(), "tof_front": self.tof_mm("front"),
                "estop": t.estop, "lift_homed": t.lift_homed,
                "slide_homed": getattr(t, "slide_homed", None)}

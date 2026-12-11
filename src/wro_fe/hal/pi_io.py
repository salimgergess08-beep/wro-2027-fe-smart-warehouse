"""Real-robot implementation of RobotIO: Raspberry Pi 5 + Pico 2 + I2C sensors + camera.

Pins and addresses come from config/pins.yaml (one source of truth; see docs/07_bringup_guide.md).

Design rules
  * Every component is optional at start-up: if one fails, it is logged in `self.status`, its
    methods return None, and the robot still runs with reduced capability. `tools/hw_check.py`
    shows the status so problems are found on the bench, not at the start line.
  * ONE background thread owns the I2C bus (ToF x3, IMU, INA219) and caches the latest values
    with a time stamp. Readers never block and never touch the bus, so there is no I2C contention.
  * Safety heartbeat: the Pico stops the motors if it hears nothing for 250 ms. A thread repeats
    the last drive command at 25 Hz, but ONLY while that command is fresh (< 0.3 s old). If the
    mission code hangs, the heartbeat sends "V 0 0" and the robot stops.
"""
from __future__ import annotations

import logging
import math
import pathlib
import threading
import time

import yaml

from .base import RobotIO, Telemetry
from .pico_link import PicoLink

log = logging.getLogger(__name__)
PINS_FILE = pathlib.Path(__file__).resolve().parents[3] / "config" / "pins.yaml"
FRESH_S = 0.30          # a drive command older than this is not repeated by the heartbeat
TOF_MAX_AGE_S = 0.25    # a cached ToF value older than this is treated as missing


def load_pins(path: str | pathlib.Path | None = None) -> dict:
    return yaml.safe_load(pathlib.Path(path or PINS_FILE).read_text())


class PiIO(RobotIO):
    def __init__(self, cfg: dict, pins: dict | None = None, camera: bool = True, i2c: bool = True,
                 wait_pico: bool = True):
        self.cfg = cfg
        self.pins = pins or load_pins()
        g = cfg["geometry"]
        self.mm_per_count = math.pi * g["wheel_d"] / g["counts_per_rev"]
        self.track_mm = g["track"]
        self.status: dict[str, str] = {}
        self._t0 = time.monotonic()
        self._lock = threading.Lock()
        self._last_drive = (0.0, 0.0)
        self._last_drive_t = 0.0
        self._run = True
        self.heartbeat_enabled = True     # bring-up tools that send raw "D" commands switch it off
        self.link = None
        self.cam = None
        self.imu = self.ina = None
        self.tof: dict = {}
        self._cache: dict = {}            # name -> (value, monotonic time)
        self._yaw0 = None

        self._init_gpio()
        self._init_link()
        if i2c:
            self._init_i2c()
        if camera:
            self._init_camera()
        threading.Thread(target=self._heartbeat, name="heartbeat", daemon=True).start()
        if i2c:
            threading.Thread(target=self._sensor_loop, name="i2c", daemon=True).start()
        if wait_pico and self.link is not None:
            self.wait_pico()

    # ================================================================== init
    def _ok(self, name: str, text: str = "ok") -> None:
        self.status[name] = text

    def _fail(self, name: str, e: Exception | str) -> None:
        self.status[name] = f"FAILED: {e}"
        log.error("%s: %s", name, e)

    def _init_gpio(self) -> None:
        p = self.pins["pi"]
        try:
            from gpiozero import LED, Button, DigitalOutputDevice, PWMOutputDevice

            self.btn = Button(p["start_button"], pull_up=True, bounce_time=0.05)
            self.btn_led = LED(p["start_led"])
            # passive piezo: needs a tone (PWM at its resonance), not just "on"
            self.buzzer = PWMOutputDevice(p["buzzer"], frequency=p.get("buzzer_hz", 2700), initial_value=0)
            # Pico RUN: driving the line low resets the Pico. active_high=False -> .on() pulls it low
            self.pico_run = DigitalOutputDevice(p["pico_run"], active_high=False, initial_value=False)
            self._ok("gpio")
        except Exception as e:
            self.btn = self.btn_led = self.buzzer = self.pico_run = None
            self._fail("gpio", e)

    def _init_link(self) -> None:
        u = self.pins.get("uart") or self.cfg["serial"]
        try:
            self.link = PicoLink(u["port"], u["baud"])
            self._ok("pico_uart", f"open {u['port']}")
        except Exception as e:
            self._fail("pico_uart", e)

    def _init_i2c(self) -> None:
        a, p = self.pins["i2c"], self.pins["pi"]
        try:
            import board
            import busio

            self._i2c = busio.I2C(board.SCL, board.SDA, frequency=a.get("frequency", 400000))
            self._ok("i2c")
        except Exception as e:
            self._fail("i2c", e)
            return
        # ---- BNO085: hardware reset first (recovers an IMU left in a bad state by a crash)
        try:
            from gpiozero import DigitalOutputDevice

            self._imu_rst = DigitalOutputDevice(p["imu_rst"], initial_value=True)
            self._imu_rst.off()
            time.sleep(0.01)
            self._imu_rst.on()
            time.sleep(0.3)
        except Exception as e:
            log.warning("BNO085 reset pin: %s", e)
        try:
            from adafruit_bno08x import BNO_REPORT_GAME_ROTATION_VECTOR
            from adafruit_bno08x.i2c import BNO08X_I2C

            self.imu = BNO08X_I2C(self._i2c, address=a["imu_bno085"])
            # game rotation vector = gyro + accelerometer, no magnetometer (steel in venues)
            self.imu.enable_feature(BNO_REPORT_GAME_ROTATION_VECTOR)
            self._ok("imu")
        except Exception as e:
            self._fail("imu", e)
        # ---- INA219 battery monitor
        try:
            from adafruit_ina219 import INA219

            self.ina = INA219(self._i2c, addr=a["power_ina219"])
            self._ok("ina219")
        except Exception as e:
            self._fail("ina219", e)
        # ---- VL53L1X x3: all start at 0x29. Hold all in shutdown, then wake one at a time and
        #      move it to its own address. XSHUT low also resets addresses left from a previous run.
        try:
            import adafruit_vl53l1x
            from gpiozero import DigitalOutputDevice

            self._xshut = {k: DigitalOutputDevice(pin, initial_value=False) for k, pin in p["tof_xshut"].items()}
            time.sleep(0.02)
        except Exception as e:
            self._fail("tof", e)
            return
        for name, pin in self._xshut.items():
            try:
                pin.on()
                time.sleep(0.02)
                s = adafruit_vl53l1x.VL53L1X(self._i2c, address=a["tof_default"])
                s.set_address(a["tof"][name])
                s.distance_mode = 2          # long: up to ~3.6 m (station detection sees ~1.8 m)
                s.timing_budget = 33         # ms per reading
                s.start_ranging()
                self.tof[name] = s
                self._ok(f"tof_{name}", f"ok at 0x{a['tof'][name]:02X}")
            except Exception as e:
                self._fail(f"tof_{name}", e)

    def _init_camera(self) -> None:
        try:
            from picamera2 import Picamera2

            c = self.cfg["camera"]
            cam = Picamera2()
            conf = cam.create_video_configuration(main={"size": tuple(c["size"]), "format": "RGB888"},
                                                  controls={"FrameRate": c["fps"]})
            cam.configure(conf)
            self._still_cfg = cam.create_still_configuration(main={"size": (2304, 1296), "format": "RGB888"})
            cam.start()
            time.sleep(0.5)
            # lock exposure and white balance: colour thresholds must not drift during a run
            cam.set_controls({"AeEnable": False, "AwbEnable": False, "ExposureTime": c["exposure_us"],
                              "AnalogueGain": c["analogue_gain"], "ColourGains": tuple(c["awb_gains"])})
            self.cam = cam
            self._ok("camera")
        except Exception as e:
            self._fail("camera", e)

    def wait_pico(self, timeout_s: float = 2.0) -> bool:
        """Wait for Pico telemetry; if silent, reset the Pico once through its RUN pin and retry."""
        for attempt in range(2):
            t_end = time.monotonic() + timeout_s
            while time.monotonic() < t_end:
                if self.link.alive():
                    self._ok("pico", "telemetry ok")
                    return True
                time.sleep(0.05)
            if attempt == 0:
                log.warning("no telemetry from the Pico: resetting it")
                self.reset_pico()
        self._fail("pico", "no telemetry (firmware flashed? TX/RX crossed? Pico powered?)")
        return False

    # ================================================================== background threads
    def _heartbeat(self) -> None:
        while self._run:
            if self.link is not None and self.heartbeat_enabled:
                with self._lock:
                    v, w = self._last_drive
                    fresh = time.monotonic() - self._last_drive_t < FRESH_S
                try:
                    self.link.send(f"V {v:.1f} {w:.2f}" if fresh else "V 0 0")
                except Exception as e:  # pragma: no cover - hardware only
                    log.error("heartbeat: %s", e)
            time.sleep(0.04)

    def _sensor_loop(self) -> None:
        """Owns the I2C bus: ToF as soon as data is ready, IMU every cycle, INA219 at 5 Hz."""
        n = 0
        while self._run:
            now = time.monotonic()
            for name, s in self.tof.items():
                try:
                    if s.data_ready:
                        d = s.distance               # cm, or None when there is no valid target
                        s.clear_interrupt()
                        self._cache[f"tof_{name}"] = (None if d is None else d * 10.0, now)
                except Exception as e:
                    self._cache[f"tof_{name}_err"] = (str(e), now)
            if self.imu is not None:
                try:
                    self._cache["quat"] = (self.imu.game_quaternion, now)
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

    # ================================================================== RobotIO
    def now(self) -> float:
        return time.monotonic() - self._t0

    def sleep(self, dt: float) -> None:
        time.sleep(max(0.0, dt))

    def send(self, line: str) -> None:
        """Raw command to the Pico (bring-up tools)."""
        if self.link is not None:
            self.link.send(line)

    def drive(self, v_mm_s: float, w_deg_s: float) -> None:
        with self._lock:
            self._last_drive = (v_mm_s, w_deg_s)
            self._last_drive_t = time.monotonic()
        self.send(f"V {v_mm_s:.1f} {w_deg_s:.2f}")

    def lift_to(self, carriage_mm: float, speed: float | None = None) -> None:
        self.send(f"L {carriage_mm:.2f} {speed or self.cfg['lift']['speed']:.1f}")

    def lift_home(self) -> None:
        self.send("H")

    def stop(self) -> None:
        with self._lock:
            self._last_drive = (0.0, 0.0)
            self._last_drive_t = time.monotonic()
        self.send("X")

    def telemetry(self) -> Telemetry:
        return self.link.telemetry() if self.link is not None else Telemetry()

    def yaw_deg(self) -> float | None:
        q = self._cache.get("quat")
        if not q or q[0] is None or time.monotonic() - q[1] > 0.2:
            return None
        i, j, k, r = q[0]
        yaw = math.degrees(math.atan2(2 * (r * k + i * j), 1 - 2 * (j * j + k * k)))
        if self._yaw0 is None:
            self._yaw0 = yaw
        return (yaw - self._yaw0 + 180) % 360 - 180

    def tof_mm(self, which: str) -> float | None:
        c = self._cache.get(f"tof_{which}")
        if not c or time.monotonic() - c[1] > TOF_MAX_AGE_S:
            return None
        return c[0]

    def battery_v(self) -> float | None:
        c = self._cache.get("bat")
        if c:
            return c[0]
        try:   # before the sensor thread has run
            return self.ina.bus_voltage + self.ina.shunt_voltage if self.ina else None
        except Exception:
            return None

    def battery_a(self) -> float | None:
        c = self._cache.get("cur")
        return None if not c else c[0] / 1000.0

    def frame(self, hires: bool = False):
        """640x480 video frame, or with hires=True a 2304x1296 still (dot cards).
        picamera2 "RGB888" is stored B,G,R in memory = exactly OpenCV's BGR order."""
        if self.cam is None:
            return None
        if hires:
            return self.cam.switch_mode_and_capture_array(self._still_cfg, "main")
        return self.cam.capture_array("main")

    def start_pressed(self) -> bool:
        return bool(self.btn and self.btn.is_pressed)

    def led(self, on: bool) -> None:
        if self.btn_led:
            self.btn_led.value = on

    def beep(self, n: int = 1) -> None:
        if not self.buzzer:
            return

        def run():
            for _ in range(n):
                self.buzzer.value = 0.5
                time.sleep(0.08)
                self.buzzer.value = 0
                time.sleep(0.08)

        threading.Thread(target=run, daemon=True).start()

    def reset_pico(self) -> None:
        if self.pico_run is None:
            return
        self.pico_run.on()           # RUN low
        time.sleep(0.05)
        self.pico_run.off()          # released
        time.sleep(1.5)              # MicroPython boot

    def health(self) -> dict:
        """Component status + live values (for tools/hw_check.py and the start-up log)."""
        t = self.telemetry()
        return {"status": dict(self.status), "pico_alive": bool(self.link and self.link.alive()),
                "battery_v": self.battery_v(), "yaw": self.yaw_deg(),
                "tof": {k: self.tof_mm(k) for k in ("front", "left", "right")},
                "estop": t.estop, "lift_homed": t.lift_homed, "motor_fault": t.motor_fault}

    def close(self) -> None:
        try:
            self.stop()
        except Exception:
            pass
        self._run = False
        time.sleep(0.05)
        if self.link is not None:
            self.link.close()
        if self.cam:
            self.cam.stop()

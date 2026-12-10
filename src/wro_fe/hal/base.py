"""Hardware interface used by all control and mission code.

Two implementations:
  * hal.pi_io.PiIO   – the real robot (Pico over UART, I2C sensors, GPIO, camera)
  * hal.sim_io.SimIO – a kinematic simulator, so mission logic can be tested on any PC
"""
from __future__ import annotations

from dataclasses import dataclass


@dataclass
class Telemetry:
    t_ms: int = 0
    enc_count: int = 0
    speed: float = 0.0          # mm/s, measured
    steer_deg: float = 0.0
    lift_mm: float = 0.0        # carriage height above home
    lift_homed: bool = False
    lift_moving: bool = False
    box_seated: bool = False
    motor_fault: bool = False
    watchdog: bool = False
    lift_limit: bool = False


class RobotIO:
    """Abstract robot I/O. All distances in mm, angles in degrees, time in seconds."""

    mm_per_count: float = 0.2246

    # --- time
    def now(self) -> float: ...
    def sleep(self, dt: float) -> None: ...

    # --- actuators
    def drive(self, speed_mm_s: float, steer_deg: float) -> None: ...
    def lift_to(self, carriage_mm: float, speed: float | None = None) -> None: ...
    def lift_home(self) -> None: ...
    def stop(self) -> None: ...

    # --- sensors
    def telemetry(self) -> Telemetry: ...
    def yaw_deg(self) -> float | None: ...          # IMU heading (relative to start)
    def tof_mm(self, which: str) -> float | None: ...  # "front" | "left" | "right"
    def battery_v(self) -> float | None: ...
    def frame(self):                                # BGR numpy image or None
        return None

    # --- user interface
    def start_pressed(self) -> bool: ...
    def led(self, on: bool) -> None: ...
    def beep(self, n: int = 1) -> None: ...

    def close(self) -> None: ...

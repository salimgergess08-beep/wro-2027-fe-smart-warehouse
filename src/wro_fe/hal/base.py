"""Hardware interface used by all control and mission code (robot v3, differential drive).

Two implementations:
  * hal.pi_io.PiIO   – the real robot (Pico 2 over UART, I2C sensors, GPIO, camera)
  * hal.sim_io.SimIO – a kinematic simulator, so mission logic can be tested on any PC
"""
from __future__ import annotations

from dataclasses import dataclass


@dataclass
class Telemetry:
    t_ms: int = 0
    enc_l: int = 0              # encoder counts, + = that wheel rolled forward
    enc_r: int = 0
    v_l: float = 0.0            # mm/s, measured wheel speeds
    v_r: float = 0.0
    lift_mm: float = 0.0        # carriage height above home
    lift_homed: bool = False
    lift_moving: bool = False
    box_seated: bool = False
    motor_fault: bool = False
    watchdog: bool = False
    lift_limit: bool = False
    estop: bool = False         # motor power is off (e-stop pressed)


class RobotIO:
    """Abstract robot I/O. All distances in mm, angles in degrees, time in seconds."""

    mm_per_count: float = 0.09778
    track_mm: float = 210.0

    # --- time
    def now(self) -> float: ...
    def sleep(self, dt: float) -> None: ...

    # --- actuators
    def drive(self, v_mm_s: float, w_deg_s: float) -> None: ...   # body speed + turn rate (+ = left/CCW)
    def lift_to(self, carriage_mm: float, speed: float | None = None) -> None: ...
    def lift_home(self) -> None: ...
    def stop(self) -> None: ...

    # --- sensors
    def telemetry(self) -> Telemetry: ...
    def yaw_deg(self) -> float | None: ...             # IMU heading change since power-up (+ = CCW)
    def tof_mm(self, which: str) -> float | None: ...  # "front" | "left" | "right"; None = no target
    def battery_v(self) -> float | None: ...
    def frame(self, hires: bool = False):              # BGR numpy image or None
        return None

    # --- user interface
    def start_pressed(self) -> bool: ...
    def led(self, on: bool) -> None: ...
    def beep(self, n: int = 1) -> None: ...

    def close(self) -> None: ...

"""Serial link to the Pico 2 firmware (firmware/pico/main.py).

A background thread reads telemetry lines; commands are written immediately.
The drive command is re-sent at >= 20 Hz by PiIO, which is also the firmware heartbeat:
if the Pi stops talking for 250 ms, the Pico stops the robot by itself.
"""
from __future__ import annotations

import logging
import threading
import time

from .base import Telemetry

log = logging.getLogger(__name__)


def parse_telemetry(line: str) -> Telemetry | None:
    """'T <ms> <enc_l> <enc_r> <v_l> <v_r> <lift_mm> <flags> <mA_l> <mA_r>' -> Telemetry."""
    p = line.split()
    if len(p) < 8 or p[0] != "T":
        return None
    try:
        flags = int(p[7])
        return Telemetry(t_ms=int(p[1]), enc_l=int(p[2]), enc_r=int(p[3]), v_l=float(p[4]),
                         v_r=float(p[5]), lift_mm=float(p[6]),
                         lift_homed=bool(flags & 1), lift_moving=bool(flags & 2),
                         box_seated=bool(flags & 4), motor_fault=bool(flags & 8),
                         watchdog=bool(flags & 16), lift_limit=bool(flags & 32),
                         estop=bool(flags & 64))
    except ValueError:
        return None


class PicoLink:
    def __init__(self, port: str = "/dev/ttyAMA0", baud: int = 921600, parse=None, tel=None):
        import serial  # pyserial; imported here so the simulator does not need it

        self.ser = serial.Serial(port, baud, timeout=0.05)
        self.parse = parse or parse_telemetry       # Robot 4 passes its own telemetry parser
        self.tel = tel if tel is not None else Telemetry()
        self.last_rx = 0.0
        self.acks: list[str] = []
        self._lock = threading.Lock()
        self._run = True
        self._th = threading.Thread(target=self._reader, daemon=True)
        self._th.start()

    def _reader(self) -> None:
        buf = b""
        while self._run:
            try:
                buf += self.ser.read(256)
            except Exception as e:  # pragma: no cover - hardware only
                log.error("serial read failed: %s", e)
                time.sleep(0.1)
                continue
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                line = raw.decode(errors="replace").strip()
                t = self.parse(line)
                with self._lock:
                    if t:
                        self.tel = t
                        self.last_rx = time.monotonic()
                    elif line.startswith("A") or line.startswith("E"):
                        self.acks.append(line)
                        if line.startswith("E"):
                            log.warning("pico: %s", line)

    def send(self, line: str) -> None:
        self.ser.write((line + "\n").encode())

    def telemetry(self) -> Telemetry:
        with self._lock:
            return self.tel

    def alive(self, max_age: float = 0.2) -> bool:
        return time.monotonic() - self.last_rx < max_age

    def close(self) -> None:
        self._run = False
        try:
            self.send("X")
        finally:
            self.ser.close()

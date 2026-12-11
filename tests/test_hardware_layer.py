"""Hardware layer without hardware: pin map consistency, PiIO against fake drivers, bring-up tools in the sim."""
from __future__ import annotations

import pathlib
import re
import sys
import time
import types

import pytest
import yaml

ROOT = pathlib.Path(__file__).resolve().parents[1]
PINS = yaml.safe_load((ROOT / "config/pins.yaml").read_text())


# ------------------------------------------------------------------------------ pin map
def _firmware_pins() -> dict[str, int]:
    src = (ROOT / "firmware/pico/main.py").read_text()
    out = {}
    for line in src.splitlines():
        m = re.match(r"^(PIN_\w+(?:\s*,\s*PIN_\w+)*)\s*=\s*([\d\s,]+?)\s*(#.*)?$", line)
        if m:
            names = [n.strip() for n in m.group(1).split(",")]
            vals = [int(v) for v in m.group(2).split(",")]
            out.update(zip(names, vals))
    return out


FW_NAME = {  # pins.yaml pico key -> firmware constant
    "uart_tx": "PIN_UART_TX", "uart_rx": "PIN_UART_RX", "motor_left_en": "PIN_ML_EN",
    "motor_left_ph": "PIN_ML_PH", "motor_sleep": "PIN_M_SLEEP", "motor_fault": "PIN_M_FAULT",
    "enc_left_a": "PIN_ENCL_A", "enc_left_b": "PIN_ENCL_B", "enc_right_a": "PIN_ENCR_A",
    "enc_right_b": "PIN_ENCR_B", "lift_step": "PIN_STEP", "lift_dir": "PIN_DIR", "lift_en": "PIN_STEP_EN",
    "motor_right_en": "PIN_MR_EN", "lift_home": "PIN_LIFT_HOME", "box_seated": "PIN_BOX_SEATED",
    "motor_right_ph": "PIN_MR_PH", "led": "PIN_LED", "ipropi_left": "PIN_IPROPI_L",
    "ipropi_right": "PIN_IPROPI_R", "vmot_sense": "PIN_VMOT_SENSE",
}


def test_firmware_pins_match_pins_yaml():
    fw = _firmware_pins()
    assert len(fw) >= len(FW_NAME)
    for key, const in FW_NAME.items():
        assert fw[const] == PINS["pico"][key], f"{key}: pins.yaml {PINS['pico'][key]} vs firmware {fw[const]}"


def test_no_pin_used_twice_and_special_pins_respected():
    pico = list(PINS["pico"].values())
    assert len(pico) == len(set(pico))
    for k in ("ipropi_left", "ipropi_right", "vmot_sense"):          # ADC-capable pins only
        assert PINS["pico"][k] in (26, 27, 28)
    pi = [v for k, v in PINS["pi"].items() if k not in ("tof_xshut", "buzzer_hz")]
    pi += list(PINS["pi"]["tof_xshut"].values())
    assert len(pi) == len(set(pi))
    assert not set(pi) & {2, 3, 14, 15}                              # I2C-1 and UART0 pins stay free
    addrs = [PINS["i2c"]["imu_bno085"], PINS["i2c"]["power_ina219"]] + list(PINS["i2c"]["tof"].values())
    assert len(addrs) == len(set(addrs)) and PINS["i2c"]["tof_default"] not in addrs


# ------------------------------------------------------------------------------ PiIO with fake drivers
class _FakeSerial:
    written: list = []

    def __init__(self, *a, **k):
        self.n = 0

    def read(self, n):
        time.sleep(0.01)
        self.n += 1
        return f"T {self.n * 20} 100 120 0.0 0.0 12.5 1 0 0\n".encode()

    def write(self, b):
        _FakeSerial.written.append(b.decode().strip())

    def close(self):
        pass


class _Dev:
    def __init__(self, *a, **k):
        self.value = 0
        self.is_pressed = False

    def on(self):
        self.value = 1

    def off(self):
        self.value = 0


class _I2C:
    def __init__(self, *a, **k):
        pass

    def try_lock(self):
        return True

    def unlock(self):
        pass

    def scan(self):
        return [0x30, 0x31, 0x32, 0x40, 0x4A]


class _ToF:
    def __init__(self, i2c, address=0x29):
        self.data_ready = True
        self.distance = 33.0          # cm
        self.distance_mode = 1
        self.timing_budget = 50

    def set_address(self, a):
        self.addr = a

    def start_ranging(self):
        pass

    def clear_interrupt(self):
        pass


class _IMU:
    game_quaternion = (0.0, 0.0, 0.0, 1.0)

    def __init__(self, *a, **k):
        pass

    def enable_feature(self, f):
        pass


class _INA:
    bus_voltage, shunt_voltage, current = 11.6, 0.1, 800.0

    def __init__(self, *a, **k):
        pass


@pytest.fixture
def fake_hw(monkeypatch):
    mods = {
        "serial": types.SimpleNamespace(Serial=_FakeSerial),
        "gpiozero": types.SimpleNamespace(Button=_Dev, LED=_Dev, PWMOutputDevice=_Dev, DigitalOutputDevice=_Dev),
        "board": types.SimpleNamespace(SCL=3, SDA=2),
        "busio": types.SimpleNamespace(I2C=_I2C),
        "adafruit_bno08x": types.SimpleNamespace(BNO_REPORT_GAME_ROTATION_VECTOR=5),
        "adafruit_bno08x.i2c": types.SimpleNamespace(BNO08X_I2C=_IMU),
        "adafruit_ina219": types.SimpleNamespace(INA219=_INA),
        "adafruit_vl53l1x": types.SimpleNamespace(VL53L1X=_ToF),
    }
    for k, v in mods.items():
        monkeypatch.setitem(sys.modules, k, v)
    _FakeSerial.written = []
    yield


def test_piio_with_fake_drivers(fake_hw):
    from wro_fe.config import Config
    from wro_fe.hal.pi_io import PiIO

    cfg = Config.load()
    io = PiIO(cfg.robot, cfg.pins, camera=False)
    try:
        assert not [k for k, v in io.status.items() if v.startswith("FAILED")], io.status
        assert io.status["pico"] == "telemetry ok"
        time.sleep(0.15)
        assert io.tof_mm("left") == pytest.approx(330.0)
        assert io.battery_v() == pytest.approx(11.7)
        assert io.yaw_deg() == pytest.approx(0.0)
        assert io.telemetry().lift_mm == pytest.approx(12.5) and io.telemetry().lift_homed
        # safety: a fresh drive command is repeated by the heartbeat ...
        io.drive(100, 0)
        time.sleep(0.12)
        assert "V 100.0 0.00" in _FakeSerial.written[-2:]
        # ... but once the mission code stops calling drive(), the heartbeat sends a stop
        time.sleep(0.45)
        assert _FakeSerial.written[-1] == "V 0 0"
    finally:
        io.close()


# ------------------------------------------------------------------------------ bring-up tools in the simulator
sys.path.insert(0, str(ROOT / "tools"))


def test_hw_check_sim():
    import hw_check

    assert hw_check.main(["--sim", "--yes", "--only", "components,power,pico,tof,imu,motors,lift"]) == 0


def test_teleop_script_sim(capsys):
    import teleop

    assert teleop.main(["--sim", "--keys", "h2www q"]) == 0
    assert "lift homed" in capsys.readouterr().out


def test_motion_and_field_tools_sim(capsys):
    import field_test
    import motion_test

    assert motion_test.main(["turns", "--sim"]) == 0
    assert field_test.main(["station", "--sim", "--station", "C"]) == 0
    out = capsys.readouterr().out
    assert "turn to  +90" in out and '"station": "C"' in out


@pytest.mark.parametrize("n", [1, 2])
def test_code_mission_programs(n):
    import subprocess

    r = subprocess.run([sys.executable, str(ROOT / f"code_mission_{n}.py"), "--sim", "--no-wait", "--seed", "3"],
                       capture_output=True, text=True, timeout=300, cwd=ROOT)
    assert r.returncode == 0, r.stderr[-2000:]
    assert f"'mission': {n}" in r.stdout and "'collisions': 0" in r.stdout

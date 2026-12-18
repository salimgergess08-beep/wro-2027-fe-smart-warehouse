"""
Raspberry Pi Pico real-time firmware for Robot 4 "Belt + Claw" (MicroPython, RP2040 or RP2350).

The Pi 5 does vision, planning and the missions. This firmware does everything that must be
on time, every 5 ms:
  * 2 drive wheels: JGA25-370 encoder motors on 2 x DRV8871, closed-loop wheel speed PI + feed-forward
  * lift: JGA25-370 + T8 lead screw on DRV8871 #3, encoder position loop, home switch at the bottom
  * claw slide (0-110 mm): N20 encoder motor + GT2 belt on TB6612FNG channel B, home switch at the rear
  * conveyor belt: N20 on TB6612FNG channel A, timed moves (mm = calibrated speed x time)
  * claw jaws: MG90S servo (50 Hz PWM)
  * SAFETY: no 'V' from the Pi for 250 ms -> wheels, lift, slide and belt stop. A hardware WDT
    resets the Pico if this loop ever hangs (all outputs default to off). The 22 mm e-stop cuts
    motor power in hardware; GP28 only senses it so the controllers do not wind up.

Serial protocol on UART0 (GP0 TX, GP1 RX), 921600 baud, ASCII lines ending in '\n':
  Pi -> Pico
    V <v_mm_s> <w_deg_s>        body speed + turn rate (also the heartbeat, >= 20 Hz)
    L <carriage_mm> <mm_s>      lift carriage to an absolute height above its home switch
    S <slide_mm> <mm_s>         claw slide to an absolute position (0 = fully back)
    B <mm> <mm_s>               run the belt by <mm> (+ = boxes move forward, - = backward); B 0 stops
    G <deg>                     claw servo angle (0-180)
    H                           home lift and slide (down / back until the switches)
    X                           stop everything
    C <name> <value>            set a tunable (see P below)
    D <duty_l> <duty_r>         BRING-UP: open-loop wheel duty -1..1 (repeat like V)
    M <lift|slide|belt> <duty>  BRING-UP: open-loop duty for one actuator (repeat like V; X ends it)
    P                           ping -> "A P"
    I                           info -> "A I fw=<version> ..."
  Pico -> Pi (50 Hz)
    T <ms> <enc_l> <enc_r> <v_l> <v_r> <lift_mm> <slide_mm> <belt_left_mm> <servo_deg> <flags>
       flags bit0 lift homed, bit1 lift moving, bit2 slide homed, bit3 slide moving,
             bit4 belt moving, bit5 watchdog tripped, bit6 e-stop pressed (no motor power),
             bit7 lift stalled, bit8 slide stalled
    A <cmd>  acknowledge          E <text>  error

Copy this file to the Pico as main.py:   mpremote cp firmware/pico_robot4/main.py :main.py
"""
FW_VERSION = "R4-1.0"

import time
import machine
from machine import Pin, PWM, UART, ADC

# ------------------------------------------------------------------ pins (config/pins_robot4.yaml)
PIN_UART_TX, PIN_UART_RX = 0, 1
PIN_L_IN1, PIN_L_IN2 = 2, 3          # DRV8871 #1 left wheel
PIN_R_IN1, PIN_R_IN2 = 4, 5          # DRV8871 #2 right wheel
PIN_ENCL_A, PIN_ENCL_B = 6, 7
PIN_ENCR_A, PIN_ENCR_B = 8, 9
PIN_LIFT_IN1, PIN_LIFT_IN2 = 10, 11  # DRV8871 #3 lift
PIN_ENC_LIFT_A, PIN_ENC_LIFT_B = 12, 13
PIN_LIFT_HOME, PIN_SLIDE_HOME = 14, 15
PIN_BELT_PWM, PIN_SLIDE_PWM = 16, 17  # TB6612 PWMA / PWMB
PIN_BELT_IN1, PIN_BELT_IN2 = 18, 19   # TB6612 AIN1 / AIN2
PIN_SLIDE_IN1, PIN_SLIDE_IN2 = 20, 21  # TB6612 BIN1 / BIN2
PIN_SERVO = 22
PIN_LED = 25
PIN_ENC_SLIDE_A, PIN_ENC_SLIDE_B = 26, 27
PIN_VMOT_SENSE = 28

# ------------------------------------------------------------------ tunables (change live with 'C')
P = {
    # wheels
    "kp": 0.0016, "ki": 0.0040, "kff": 0.0010,
    "mm_per_count": 0.14700,   # pi*70 / 1496 counts (11 PPR x4 x 34:1) - CHECK the gear ratio
    "track_mm": 234.0,
    "v_max": 900.0,
    # lift (position loop on the carriage, mm above the home switch)
    "lift_mm_per_count": 0.005348,  # T8 lead 8 mm / 1496 counts - CHECK
    "lift_kp": 0.08,           # duty per mm of error
    "lift_ki": 0.10,
    "lift_hold": 0.0,          # constant duty against gravity (if the screw is not self-locking)
    "lift_max_mm": 300.0,
    "lift_home_duty": 0.45,
    "lift_speed": 60.0,
    # slide
    "slide_mm_per_count": 0.0952,   # GT2 20T 40 mm/rev / 420 counts (7 PPR x4 x 15:1) - CHECK
    "slide_kp": 0.05,
    "slide_max_mm": 110.0,
    "slide_home_duty": 0.40,
    "slide_speed": 150.0,
    # belt
    "belt_speed_at_duty": 120.0,   # mm/s of the belt surface at belt_duty (measure!)
    "belt_duty": 0.8,
    # servo
    "servo_min_us": 500, "servo_max_us": 2500,
    # common
    "watchdog_ms": 250,
    "stall_ms": 600,           # actuator pushes > 50 % duty without moving for this long -> stop
    "vmot_min_counts": 20000,  # below this the e-stop is pressed / battery disconnected
}

uart = UART(0, baudrate=921600, tx=Pin(PIN_UART_TX), rx=Pin(PIN_UART_RX), rxbuf=1024)
led = Pin(PIN_LED, Pin.OUT)
vmot = ADC(PIN_VMOT_SENSE)


def clamp(x, lo, hi):
    return lo if x < lo else hi if x > hi else x


# ------------------------------------------------------------------ motor drivers
class DRV8871:
    """IN1/IN2 driver. Slow-decay (brake) PWM: forward = IN1 high, IN2 PWM'd low."""
    def __init__(self, in1, in2, invert=False):
        self.a = PWM(Pin(in1)); self.a.freq(20000)
        self.b = PWM(Pin(in2)); self.b.freq(20000)
        self.inv = invert
        self.duty(0)

    def duty(self, d):
        d = clamp(d, -1.0, 1.0)
        if self.inv:
            d = -d
        off = int((1.0 - abs(d)) * 65535)
        if d >= 0:
            self.a.duty_u16(65535); self.b.duty_u16(off)
        else:
            self.a.duty_u16(off); self.b.duty_u16(65535)

    def coast(self):
        self.a.duty_u16(0); self.b.duty_u16(0)


class TB6612Ch:
    def __init__(self, pwm, in1, in2, invert=False):
        self.p = PWM(Pin(pwm)); self.p.freq(20000); self.p.duty_u16(0)
        self.i1 = Pin(in1, Pin.OUT, value=0)
        self.i2 = Pin(in2, Pin.OUT, value=0)
        self.inv = invert

    def duty(self, d):
        d = clamp(d, -1.0, 1.0)
        if self.inv:
            d = -d
        if d == 0:
            self.i1.value(1); self.i2.value(1); self.p.duty_u16(0)   # short brake
            return
        self.i1.value(1 if d > 0 else 0)
        self.i2.value(0 if d > 0 else 1)
        self.p.duty_u16(int(abs(d) * 65535))


mot_l = DRV8871(PIN_L_IN1, PIN_L_IN2, invert=False)
mot_r = DRV8871(PIN_R_IN1, PIN_R_IN2, invert=True)     # mirrored motor: invert so + = forward
mot_lift = DRV8871(PIN_LIFT_IN1, PIN_LIFT_IN2)         # + = up
mot_belt = TB6612Ch(PIN_BELT_PWM, PIN_BELT_IN1, PIN_BELT_IN2)    # + = boxes move forward
mot_slide = TB6612Ch(PIN_SLIDE_PWM, PIN_SLIDE_IN1, PIN_SLIDE_IN2)  # + = claw forward

# ------------------------------------------------------------------ encoders (x4 decoding, hard IRQs)
_QTAB = (0, 1, -1, 0, -1, 0, 0, 1, 1, 0, 0, -1, 0, -1, 1, 0)


class Encoder:
    def __init__(self, pa, pb, sign):
        self.a = Pin(pa, Pin.IN, Pin.PULL_UP)
        self.b = Pin(pb, Pin.IN, Pin.PULL_UP)
        self.count = 0
        self.sign = sign
        self.last = (self.a.value() << 1) | self.b.value()
        self.a.irq(self._irq, Pin.IRQ_RISING | Pin.IRQ_FALLING, hard=True)
        self.b.irq(self._irq, Pin.IRQ_RISING | Pin.IRQ_FALLING, hard=True)

    def _irq(self, _pin):
        ab = (self.a.value() << 1) | self.b.value()
        self.count += _QTAB[(self.last << 2) | ab]
        self.last = ab

    def value(self):
        return self.sign * self.count

    def zero(self):
        self.count = 0


enc_l = Encoder(PIN_ENCL_A, PIN_ENCL_B, 1)
enc_r = Encoder(PIN_ENCR_A, PIN_ENCR_B, -1)
enc_lift = Encoder(PIN_ENC_LIFT_A, PIN_ENC_LIFT_B, 1)
enc_slide = Encoder(PIN_ENC_SLIDE_A, PIN_ENC_SLIDE_B, 1)
lift_home_sw = Pin(PIN_LIFT_HOME, Pin.IN, Pin.PULL_UP)
slide_home_sw = Pin(PIN_SLIDE_HOME, Pin.IN, Pin.PULL_UP)


# ------------------------------------------------------------------ wheels
class WheelPI:
    def __init__(self):
        self.target = 0.0
        self.integ = 0.0
        self.last = 0
        self.v = 0.0

    def update(self, count, dt, powered):
        v = (count - self.last) * P["mm_per_count"] / dt
        self.last = count
        self.v += 0.3 * (v - self.v)
        if not powered or (self.target == 0.0 and abs(self.v) < 5):
            self.integ = 0.0
            return 0.0
        err = self.target - self.v
        self.integ = clamp(self.integ + P["ki"] * err * dt, -0.5, 0.5)
        return P["kff"] * self.target + P["kp"] * err + self.integ


pi_l, pi_r = WheelPI(), WheelPI()


def set_body(v, w_deg):
    w = w_deg * 3.14159265 / 180.0
    half = P["track_mm"] / 2
    vl, vr = v - w * half, v + w * half
    m = max(abs(vl), abs(vr), 1e-6)
    if m > P["v_max"]:
        vl, vr = vl * P["v_max"] / m, vr * P["v_max"] / m
    pi_l.target, pi_r.target = vl, vr


# ------------------------------------------------------------------ lift and slide: position axes
class Axis:
    """Encoder position axis with a home switch. The set point moves toward the target at the
    commanded speed (trapezoid without the corners); a P(I) loop follows it."""
    def __init__(self, name, motor, enc, home_sw, k_mmpc, k_kp, k_max, k_home, k_ki=None, k_hold=None):
        self.name, self.mot, self.enc, self.sw = name, motor, enc, home_sw
        self.k_mmpc, self.k_kp, self.k_max, self.k_home = k_mmpc, k_kp, k_max, k_home
        self.k_ki, self.k_hold = k_ki, k_hold
        self.homed = False
        self.homing = False
        self.active = False
        self.target = 0.0
        self.sp = 0.0
        self.speed = 50.0
        self.integ = 0.0
        self.stalled = False
        self._stall_t = 0
        self._last_mm = 0.0
        self.open_loop = None

    def mm(self):
        return self.enc.value() * P[self.k_mmpc]

    def at_home(self):
        return self.sw.value() == 0

    def home(self):
        self.homed = False
        self.homing = True
        self.active = True
        self.stalled = False
        self._stall_t = time.ticks_ms()

    def goto(self, mm, speed):
        if not self.homed:
            return False
        self.target = clamp(mm, 0.0, P[self.k_max])
        self.sp = self.mm()
        self.speed = max(5.0, speed)
        self.integ = 0.0
        self.active = True
        self.stalled = False
        self._stall_t = time.ticks_ms()
        return True

    def stop(self):
        self.active = False
        self.homing = False
        self.open_loop = None
        self.mot.duty(0)

    def moving(self):
        return self.homing or (self.active and (abs(self.sp - self.target) > 0.01 or abs(self.mm() - self.target) > 1.0))

    def update(self, dt, powered, now):
        if self.open_loop is not None:
            self.mot.duty(self.open_loop if powered else 0)
            return
        if not powered:
            self.mot.duty(0)
            self.integ = 0.0
            return
        if self.homing:
            if self.at_home():
                self.mot.duty(0)
                self.enc.zero()
                self.homing = False
                self.homed = True
                self.target = self.sp = 0.0
                self.active = True          # hold 0
                return
            self.mot.duty(-P[self.k_home])
            self._check_stall(now, -1)
            return
        if not self.active:
            self.mot.duty(0)
            return
        step = self.speed * dt
        self.sp += clamp(self.target - self.sp, -step, step)
        pos = self.mm()
        err = self.sp - pos
        d = P[self.k_kp] * err
        if self.k_ki:
            self.integ = clamp(self.integ + P[self.k_ki] * err * dt, -0.3, 0.3)
            d += self.integ
        if self.k_hold:
            d += P[self.k_hold]
        # never drive further into the home switch
        if self.at_home() and d < 0:
            d = 0.0
            self.enc.zero()
        self.mot.duty(clamp(d, -1.0, 1.0))
        if abs(d) > 0.5:
            self._check_stall(now, 1 if d > 0 else -1)
        else:
            self._stall_t = now
            self._last_mm = pos

    def _check_stall(self, now, direction):
        pos = self.mm()
        if abs(pos - self._last_mm) > 1.0:
            self._last_mm = pos
            self._stall_t = now
        elif time.ticks_diff(now, self._stall_t) > P["stall_ms"]:
            self.stalled = True
            self.homing = False
            self.active = False
            self.mot.duty(0)
            send("E %s_stalled" % self.name)


lift = Axis("lift", mot_lift, enc_lift, lift_home_sw, "lift_mm_per_count", "lift_kp", "lift_max_mm",
            "lift_home_duty", "lift_ki", "lift_hold")
slide = Axis("slide", mot_slide, enc_slide, slide_home_sw, "slide_mm_per_count", "slide_kp",
             "slide_max_mm", "slide_home_duty")


# ------------------------------------------------------------------ belt (timed moves)
class Belt:
    def __init__(self):
        self.left = 0.0         # mm still to run (signed)
        self.duty = 0.0
        self.open_loop = None

    def run(self, mm, speed):
        self.left = mm
        # duty scaled from the calibrated speed at belt_duty (N20 speed ~ duty above ~30 %)
        self.duty = clamp(P["belt_duty"] * abs(speed) / P["belt_speed_at_duty"], 0.3, 1.0) if mm else 0.0
        self._v = P["belt_speed_at_duty"] * self.duty / P["belt_duty"]

    def stop(self):
        self.left = 0.0
        self.open_loop = None
        mot_belt.duty(0)

    def update(self, dt, powered):
        if self.open_loop is not None:
            mot_belt.duty(self.open_loop if powered else 0)
            return
        if self.left == 0.0 or not powered:
            mot_belt.duty(0)
            return
        step = self._v * dt
        if abs(self.left) <= step:
            self.left = 0.0
            mot_belt.duty(0)
            return
        self.left -= step if self.left > 0 else -step
        mot_belt.duty(self.duty if self.left > 0 else -self.duty)


belt = Belt()

# ------------------------------------------------------------------ servo
servo = PWM(Pin(PIN_SERVO)); servo.freq(50)
servo_deg = 90.0


def set_servo(deg):
    global servo_deg
    servo_deg = clamp(deg, 0.0, 180.0)
    us = P["servo_min_us"] + (P["servo_max_us"] - P["servo_min_us"]) * servo_deg / 180.0
    servo.duty_u16(int(us * 65535 / 20000))


# ------------------------------------------------------------------ command handling
last_cmd_ms = time.ticks_ms()
wd_tripped = False
open_loop = None


def send(line):
    uart.write(line + "\n")


def stop_all():
    global open_loop
    open_loop = None
    set_body(0.0, 0.0)
    pi_l.integ = pi_r.integ = 0.0
    mot_l.duty(0); mot_r.duty(0)
    lift.stop(); slide.stop(); belt.stop()


def handle(line):
    global last_cmd_ms, wd_tripped, open_loop
    parts = line.split()
    if not parts:
        return
    c = parts[0]
    try:
        if c == "V":
            open_loop = None
            set_body(float(parts[1]), float(parts[2]))
            last_cmd_ms = time.ticks_ms()
            wd_tripped = False
        elif c == "L":
            ok = lift.goto(float(parts[1]), float(parts[2]) if len(parts) > 2 else P["lift_speed"])
            send("A L" if ok else "E lift_not_homed")
        elif c == "S":
            ok = slide.goto(float(parts[1]), float(parts[2]) if len(parts) > 2 else P["slide_speed"])
            send("A S" if ok else "E slide_not_homed")
        elif c == "B":
            belt.run(float(parts[1]), float(parts[2]) if len(parts) > 2 else P["belt_speed_at_duty"])
            send("A B")
        elif c == "G":
            set_servo(float(parts[1])); send("A G")
        elif c == "H":
            lift.home(); slide.home(); send("A H")
        elif c == "D":
            open_loop = (clamp(float(parts[1]), -1.0, 1.0), clamp(float(parts[2]), -1.0, 1.0))
            set_body(0.0, 0.0); pi_l.integ = pi_r.integ = 0.0
            last_cmd_ms = time.ticks_ms()
            wd_tripped = False
        elif c == "M":
            d = clamp(float(parts[2]), -1.0, 1.0)
            {"lift": lift, "slide": slide, "belt": belt}[parts[1]].open_loop = d
            last_cmd_ms = time.ticks_ms()
            wd_tripped = False
        elif c == "X":
            stop_all(); send("A X")
        elif c == "C":
            P[parts[1]] = float(parts[2]); send("A C " + parts[1])
        elif c == "P":
            send("A P")
        elif c == "I":
            send("A I fw=%s track=%.1f mmpc=%.5f lift_mmpc=%.6f slide_mmpc=%.5f" % (
                FW_VERSION, P["track_mm"], P["mm_per_count"], P["lift_mm_per_count"], P["slide_mm_per_count"]))
        else:
            send("E unknown " + c)
    except Exception as e:   # malformed line: report it, never crash the control loop
        send("E " + repr(e))


# ------------------------------------------------------------------ main loop (200 Hz control, 50 Hz telemetry)
set_servo(90)
wdt = machine.WDT(timeout=1000)
buf = b""
DT_MS = 5
tick = 0
next_t = time.ticks_ms()
while True:
    wdt.feed()
    n = uart.any()
    if n:
        buf += uart.read(n)
        while b"\n" in buf:
            ln, buf = buf.split(b"\n", 1)
            handle(ln.decode().strip())
        if len(buf) > 512:
            buf = b""
    now = time.ticks_ms()
    if time.ticks_diff(now, next_t) < 0:
        continue
    next_t = time.ticks_add(next_t, DT_MS)
    tick += 1

    # safety watchdog: Pi silent -> stop everything (the servo keeps its angle: it holds the box)
    if time.ticks_diff(now, last_cmd_ms) > P["watchdog_ms"]:
        if not wd_tripped:
            wd_tripped = True
            lift.stop(); slide.stop(); belt.stop()
        set_body(0.0, 0.0)
        open_loop = None

    powered = vmot.read_u16() > P["vmot_min_counts"]
    dt = DT_MS / 1000.0
    dl = pi_l.update(enc_l.value(), dt, powered)
    dr = pi_r.update(enc_r.value(), dt, powered)
    if open_loop is not None:
        dl, dr = open_loop
    mot_l.duty(dl)
    mot_r.duty(dr)
    lift.update(dt, powered, now)
    slide.update(dt, powered, now)
    belt.update(dt, powered)

    if tick % 4 == 0:
        flags = (lift.homed << 0) | (lift.moving() << 1) | (slide.homed << 2) | (slide.moving() << 3) \
            | ((belt.left != 0.0) << 4) | (wd_tripped << 5) | ((not powered) << 6) \
            | (lift.stalled << 7) | (slide.stalled << 8)
        send("T %d %d %d %.1f %.1f %.1f %.1f %.1f %.0f %d" % (
            now, enc_l.value(), enc_r.value(), pi_l.v, pi_r.v, lift.mm(), slide.mm(), belt.left,
            servo_deg, flags))
    if tick % 100 == 0:
        led.toggle()

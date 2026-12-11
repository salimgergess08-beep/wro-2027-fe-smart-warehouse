# Step 4 – Robot design v3: differential-drive forklift on a Raspberry Pi 5

> **Revision note.** Versions v1 and v2 used car-like (Ackermann) steering, a requirement of past
> Future Engineers seasons, and a 300 × 200 × 300 mm envelope. Both assumptions were made before the
> official 2027 PDFs could be read. The 2027 rules allow **any drive** and a
> **500 × 500 × 500 mm / 6 kg** robot (GR p. 7–8 §5.3, 5.6, 5.8), and the field has **400 mm inner
> aisles** in which the robot must turn 90° to face a rack. A car-like robot of any useful size
> cannot turn there, so **v3 is a differential-drive robot that turns on the spot.** The
> architecture is otherwise unchanged: Pi 5, Pico 2, stepper lift and a single fork tine.

![assembly](../cad/assembly_preview.png)

## 1. Concept

| Decision | Choice | Reason |
|---|---|---|
| Drive | **2 × Pololu 25D 47:1 HP gearmotors with encoders + 2 ball casters** (tricycle with an anti-tip caster) | turns on the spot about the wheel axis; easy, exact lateral corrections (turn, drive, turn) |
| Swept radius | **every point ≤ 180 mm from the turning centre**, including the 100 mm tine and a carried box (tip at 170, carried-box corner at 179.5 mm) | turns inside a 400 mm aisle with 20 mm clearance on each side (checked by `test_turn_radius_rule` and by the simulator collision model) |
| Lift | NEMA17 pancake stepper + GT2 belt + MGN9 rail, 200 mm travel, tine underside 45…245 mm | only 2 heights are needed: workbench 45 mm and middle rack level 225 mm (GaR p. 10, 17, 25) |
| Fork | single **30 × 3 mm** aluminium tine, 100 mm exposed | fits the 55 × 10 mm tunnel under the box (official STL) with **±12.5 mm** lateral tolerance (a 40 mm tine gave only ±7.5 mm and failed about 1 pick in 8 in simulation); 95 mm insert puts the tine well past the box's centre of mass |
| Camera | Camera Module 3 Wide on a **400 mm mast**, pitched 45° down | reads cards on the floor, sees cones in aisles 2 and 3 from one pose, looks *into* the open boxes for products |
| Compute | Raspberry Pi 5 8 GB (vision, planning) + Pico 2 (real-time I/O, watchdog) | see "Why a Pico" |
| Safety | **22 mm latching e-stop in series with motor and stepper power** | GR p. 10 §6.18: stops the moving mechanisms without software |

### Dimensions (from `cad/assembly.stl`, origin = turning centre)
| | Value | Limit |
|---|---|---|
| Length × width × height | 342 × 236 × ≈415 mm | 500 × 500 × 500 (GR 5.6) |
| Max radius from the turning centre (fork, box) | 180 mm | aisle half-width 200 mm |
| Estimated mass | ≈ 1.4 kg | 6.0 kg (GR 5.8) |
| Centre of mass | ≈ 18 mm behind the wheel axis | must stay between the wheels and the rear caster; the front anti-tip caster sits 3 mm above the ground and catches hard braking |
| Ground clearance | 50 mm under the plate; motors 22 mm | flat mat |
| Footprint vs. charging pad (≈127 × 155) | covers the whole pad | GaR p. 12: must cover as much as possible |

### Fork geometry versus the rack (GaR p. 9, 11)
* The robot stands on the aisle travel line. The box face is 210 mm from that line (rack front at
  200 mm plus 10 mm), so the tine tip at 170 mm leaves **40 mm standoff**.
* Insert **95 mm** (`INSERT` in `missions/primitives.py`; tip 55 mm under the box). The plate front
  (x = 50 mm, front caster at x = 35 mm) then stays 55 mm from the rack front, and the carried box
  centre ends up 125 mm ahead of the turning centre (box corner at 179.5 mm radius).
* Pick: tine underside at 228.5 mm (3.5 mm above the shelf, inside the 10 mm tunnel), insert, lift
  12 mm, back out 95 mm, then turn. Place is the same in reverse; the box-seated microswitch confirms.

## 2. Parts list (total **$630**, budget $700)

`docs/bom.csv` is the source of truth; `python3 tools/bom_total.py` prints the totals by category.
Prices are list prices as known in Dec 2026, gathered without access to the vendor sites.
**Re-check every price before ordering.**

| Category | Item | Qty | Unit $ | Link | Notes |
|---|---|---|---|---|---|
| Compute | Raspberry Pi 5 8GB | 1 | 95.00 | [link](https://www.raspberrypi.com/products/raspberry-pi-5/) | Main computer (vision + planning). List price after the 2025 memory price rise; check |
| Compute | Raspberry Pi Active Cooler (Pi 5) | 1 | 5.00 | [link](https://www.raspberrypi.com/products/active-cooler/) | Required: sustained OpenCV load throttles without it |
| Compute | Raspberry Pi microSD 64GB A2 (or SanDisk Extreme 64GB A2) | 1 | 12.00 | [link](https://www.raspberrypi.com/products/sd-cards/) | Raspberry Pi OS 64-bit |
| Vision | Raspberry Pi Camera Module 3 Wide (120 deg) | 1 | 35.00 | [link](https://www.raspberrypi.com/products/camera-module-3/) | IMX708, 102 deg H FOV; on the mast top at 400 mm, 45 deg down: reads cards, sees cones down the aisles, looks into boxes from above |
| Vision | Pi 5 camera cable 22-15 pin 500 mm | 1 | 4.00 | [link](https://www.raspberrypi.com/products/camera-cable/) | Camera at 400 mm on the mast top |
| Real-time I/O | Raspberry Pi Pico 2 H (with headers) | 1 | 7.00 | [link](https://www.raspberrypi.com/products/raspberry-pi-pico-2/) | Encoder counting, PWM, stepper pulses, safety watchdog (see why in 04_robot_design.md) |
| Drive | Pololu 47:1 25D Metal Gearmotor HP 12V with 48 CPR encoder (#4865) | 2 | 47.00 | [link](https://www.pololu.com/product/4865) | ~210 rpm -> 0.77 m/s free with 70 mm wheels; 2249 counts/wheel rev (0.098 mm/count). Left + right drive (differential) |
| Drive | Pololu 25D metal gearmotor bracket pair | 1 | 8.00 | [link](https://www.pololu.com/product/2676) | Motors hang under the base plate, axis = turning axis |
| Drive | Pololu DRV8874 single brushed DC motor driver carrier | 2 | 11.00 | [link](https://www.pololu.com/product/4035) | One per drive motor; PH/EN control, current sense to Pico ADC |
| Drive | Pololu Wheel 70x8mm pair (black) | 1 | 9.00 | [link](https://www.pololu.com/category/267/pololu-wheels) | Left + right drive wheels |
| Drive | Pololu ball caster with 3/4" metal ball (#955) | 2 | 5.00 | [link](https://www.pololu.com/product/955) | Rear support caster + front anti-tip caster (3 mm above ground), on printed spacers |
| Drive | Pololu universal aluminium mounting hub 4 mm shaft pair (#1081) | 1 | 8.00 | [link](https://www.pololu.com/product/1081) | 25D gearmotors have a 4 mm D-shaft |
| Lift | NEMA17 pancake stepper 17HS08-1004S (1.0 A) | 1 | 11.00 | [link](https://www.omc-stepperonline.com/nema-17-bipolar-1-8deg-13ncm-18-4oz-in-1a-3-5v-42x42x20mm-4-wires-17hs08-1004s) | Belt drive for fork carriage |
| Lift | BIGTREETECH TMC2209 V1.3 stepper driver | 1 | 8.00 | [link](https://biqu.equipment/products/bigtreetech-tmc2209-stepper-motor-driver-for-3d-printer-board-vs-tmc2208) | Silent; 1/16 microstep; StallGuard optional |
| Lift | MGN9 linear rail 250 mm with MGN9C carriage | 1 | 16.00 | [link](https://www.amazon.com/s?k=MGN9C+250mm+linear+rail) | Cut/print to 230 mm usable |
| Lift | GT2 belt 6 mm (1 m) + 20T pulley 5 mm bore + idler | 1 | 9.00 | [link](https://www.amazon.com/s?k=GT2+20T+pulley+idler+belt+kit) | 0.025 mm per microstep (1/8) |
| Lift | Aluminium flat bar 30 x 3 mm (1 m) | 1 | 9.00 | [link](https://www.amazon.com/s?k=aluminum+flat+bar+30mm+x+3mm) | Fork tine (130 mm piece); rest = spares |
| Lift | Aluminium square tube 10 x 10 x 1 mm (1 m) | 1 | 7.00 | [link](https://www.amazon.com/s?k=10mm+aluminum+square+tube) | Camera post from the mast top (320 mm) to 400 mm |
| Lift | Micro limit switches (pack) | 1 | 6.00 | [link](https://www.amazon.com/s?k=micro+limit+switch+lever) | Lift home + box-seated switch |
| Sensors | Adafruit BNO085 9-DOF IMU (STEMMA QT) | 1 | 25.00 | [link](https://www.adafruit.com/product/4754) | On-chip sensor fusion -> stable yaw |
| Sensors | Pololu VL53L1X ToF distance sensor carrier | 3 | 13.00 | [link](https://www.pololu.com/product/3415) | Front (workbench / wall distance), left + right at 135 mm height (station detection, wall and rack-front distance) |
| Sensors | Adafruit INA219 current/voltage sensor | 1 | 10.00 | [link](https://www.adafruit.com/product/904) | Battery voltage/current logging and low-battery stop |
| Power | 3S 11.1 V 2200 mAh LiPo (XT60) | 1 | 25.00 | [link](https://www.amazon.com/s?k=3S+2200mAh+lipo+xt60) | ~25 min run time at ~4 W avg Pi + motors |
| Power | LiPo balance charger (e.g. ISDT/HTRC B6-class) + LiPo safety bag | 1 | 40.00 | [link](https://www.amazon.com/s?k=lipo+balance+charger+b6) | Skip if the team already owns one |
| Power | Pololu 5 V 5.5 A step-down regulator D36V50F5 | 1 | 25.00 | [link](https://www.pololu.com/product/4091) | Pi 5 needs 5 V/5 A under load (camera + USB + CPU) |
| Power | Rocker switch 10 A + 5 A inline blade fuse + XT60 pigtails | 1 | 10.00 | [link](https://www.amazon.com/s?k=xt60+pigtail+inline+fuse) | The ONE main power switch (GR 6.10) |
| Power | 22 mm latching emergency-stop mushroom switch, NC, 10 A | 1 | 9.00 | [link](https://www.amazon.com/s?k=22mm+emergency+stop+switch+latching+NC) | GR 6.18: cuts motor + stepper power in hardware (no software involved); Pi keeps logging |
| UI | 16 mm momentary push button with LED (start) | 1 | 4.00 | [link](https://www.adafruit.com/product/1439) | Start button |
| UI | Piezo buzzer 3.3 V (passive PS1240) | 1 | 2.00 | [link](https://www.adafruit.com/product/1536) | Audible status; passive, so the Pi drives it with a 2.7 kHz PWM tone |
| Build | Resistor kit 1/4 W (10k, 20k, 47k, 220R) + 1N5819 Schottky diodes | 1 | 8.00 | [link](https://www.amazon.com/s?k=resistor+kit+1N5819) | Encoder 5 V→3.3 V dividers (10k/20k ×4), VMOT sense 47k/10k, LED 220R, Pico VSYS diode |
| Build | PETG filament 1 kg | 1 | 20.00 | [link](https://www.amazon.com/s?k=petg+filament+1kg) | All printed parts ~ 0.45 kg incl. failed prints |
| Build | M2/M2.5/M3 screw, nut, brass standoff kit | 1 | 16.00 | [link](https://www.amazon.com/s?k=m2+m2.5+m3+standoff+kit) |  |
| Build | Silicone wire 18/24 AWG, JST-XH/Dupont kit, heat shrink | 1 | 18.00 | [link](https://www.amazon.com/s?k=jst+xh+connector+kit) |  |
| Build | Velcro battery strap 20 mm | 1 | 4.00 | [link](https://www.amazon.com/s?k=lipo+battery+strap) |  |

**Removed versus v2:** the steering servo, tie rods, 6 V regulator and rear axle with bearings.
**Added:** a second gearmotor and driver, 2 ball casters, the e-stop and the camera post.

### Why a microcontroller (Pico 2) next to the Pi 5?
1. **Two encoders, 2249 counts per wheel revolution each.** At 0.75 m/s that is about 7.7 kHz per
   wheel, or 15 kHz of edges. A Python process on Linux loses edges whenever the scheduler or the
   garbage collector pauses it. The Pico handles them in hard IRQs with nothing else competing.
2. **Wheel-speed PI at 200 Hz for both wheels**, independent of the vision frame time (25–40 ms).
   A differential drive steers by the *difference* of the two wheel speeds, so jitter in that loop
   becomes heading error directly.
3. **Step pulses for the lift** from a PIO state machine: exact counts, evenly spaced.
4. **Safety watchdog.** If the Pi sends no command for **250 ms** (Python crash, SD stall), the Pico
   stops both wheels and the lift. A hardware WDT resets the Pico itself if its loop hangs.
5. **Electrical separation.** Motor noise stays on the driver side, and the Pi never switches a
   power transistor.

A motor HAT covers only the PWM; it does not count encoders or provide a watchdog, and it costs
more. The Pico 2 costs $7.

### Power
The Pi 5 needs **5 V at up to 5 A** for its USB current budget, the camera and a loaded CPU. The
Pololu D36V50F5 delivers 5.5 A continuously from the 3S pack. Because the Pi is fed through the
**GPIO 5 V pins**, it must be told that a 5 A supply is present (`05_pi_setup.md`).
The **e-stop opens the motor supply (VMOT)** for both DRV8874s and the TMC2209 while the Pi keeps
running, so the run log survives. The Pico senses VMOT on GP28 and resets its integrators.

## 3. Wiring diagram (text)

```
                 3S LiPo 11.1 V (XT60)
                        |
                 [7.5 A blade fuse]
                        |
                 [MAIN SWITCH]  (the one power switch, GR 6.10)
                        |  VBAT 9.6–12.6 V
          +-------------+-------------------------------+
          |                                             |
   [INA219 shunt, high side]                       [E-STOP, NC, 10 A, latching]
          |                                             |  VMOT (dead when pressed)
   [D36V50F5 5 V / 5.5 A]                 +-------------+-------------+-----------------+
          |                               |             |             |                 |
   5V rail: Pi 5 pins 2+4,          [DRV8874 L VM]  [DRV8874 R VM]  [TMC2209 VM]   47k/10k divider
   Pico VSYS (via Schottky),         left motor     right motor     lift stepper    -> Pico GP28 (ADC2)
   encoders (5 V, outputs via 10k/20k dividers), ToF/IMU/INA219 via Pi 3V3
   GND: one star point on the base plate (battery -, regulators, drivers, Pi, Pico)
```

### 3.1 Raspberry Pi 5 GPIO (40-pin header)

**`config/pins.yaml` is the single source of truth for every pin and I²C address.** The Pi code
(`src/wro_fe/hal/pi_io.py`) reads it at start-up, and `tests/test_hardware_layer.py` checks that the
Pico firmware constants match it. If you rewire, change `pins.yaml` (and the `PIN_*` lines in
`firmware/pico/main.py`) and run `pytest`. The step-by-step wiring and bring-up is in
[`07_bringup_guide.md`](07_bringup_guide.md).

| Pi pin | BCM GPIO | Function | Connected to |
|---|---|---|---|
| 2, 4 | 5 V | Power **in** | 5 V/5.5 A regulator output (short, 18 AWG) |
| 6, 9 | GND | Ground | Star ground |
| 1 | 3V3 | Logic supply | INA219, BNO085, VL53L1X ×3 |
| 3 | GPIO2 (SDA1) | I²C-1 SDA | BNO085 (0x4A), INA219 (0x40), VL53L1X ×3 (0x29 → re-addressed 0x30/0x31/0x32) |
| 5 | GPIO3 (SCL1) | I²C-1 SCL | same bus (400 kHz) |
| 8 | GPIO14 (TXD0) | UART0 TX → | Pico **GP1 (UART0 RX)** |
| 10 | GPIO15 (RXD0) | UART0 RX ← | Pico **GP0 (UART0 TX)** |
| 11 | GPIO17 | VL53L1X **front** XSHUT | |
| 13 | GPIO27 | VL53L1X **left** XSHUT | |
| 15 | GPIO22 | VL53L1X **right** XSHUT | |
| 18 | GPIO24 | BNO085 INT | |
| 22 | GPIO25 | BNO085 RST | |
| 29 | GPIO5 | **Start button** (to GND, internal pull-up) | 16 mm button |
| 31 | GPIO6 | Start-button LED (via 220 Ω) | "ready" blink |
| 33 | GPIO13 | Buzzer (passive piezo, PWM tone 2.7 kHz) | other leg to GND |
| 37 | GPIO26 | Pico **RUN** (reset), open drain | the Pi can reset the Pico |
| 36 | GPIO16 | Spare | |
| CAM/DISP 0 | – | Camera Module 3 Wide (22-pin, 500 mm cable) | |

`/boot/firmware/config.txt`: `dtparam=i2c_arm=on,i2c_arm_baudrate=400000`, `dtparam=uart0=on`
(`/dev/ttyAMA0`), `usb_max_current_enable=1`.

### 3.2 Raspberry Pi Pico 2 pins

| Pico pin | Function | Connected to |
|---|---|---|
| GP0 / GP1 | UART0 TX / RX, 921 600 baud | Pi GPIO15 / GPIO14 |
| GP2 / GP3 | **left** DRV8874 EN (PWM 20 kHz) / PH | |
| GP13 / GP16 | **right** DRV8874 EN (PWM 20 kHz) / PH | |
| GP4 | nSLEEP of both drivers (high = enabled) | |
| GP5 | nFAULT of both drivers (open drain, wired-OR, pull-up) | |
| GP6 / GP7 | **left** encoder A / B | encoder Vcc = **5 V** (the Pololu 25D encoder needs 3.5–20 V, so 3.3 V is not enough); each output goes through a **10k (series) / 20k (to GND) divider** → 3.3 V max at the Pico |
| GP8 / GP9 | **right** encoder A / B | as above |
| GP10 / GP11 / GP12 | TMC2209 STEP (PIO) / DIR / EN (low = on) | MS1/MS2 → 1/8 step |
| GP14 | lift **home** switch (to GND) | bottom of the mast |
| GP15 | **box-seated** switch on the carriage (to GND) | |
| GP26 / GP27 | left / right IPROPI (motor current) | |
| GP28 | VMOT sense (47 k / 10 k divider) | e-stop state |
| GP25 | on-board LED (heartbeat) | |
| VSYS | 5 V via a Schottky diode | |

### 3.3 Power budget

| Load | Typ. | Peak |
|---|---|---|
| Pi 5 + camera + cooler (vision loop) | 6 W | 12 W |
| 2 × drive motors (25D HP 12 V) | 4 W | 2 × 13 W (stall, limited by DRV8874) |
| Lift stepper (1 A/phase chopper) | 4 W | 8 W |
| **Total** | **≈ 14 W** | ≈ 46 W |

2200 mAh × 11.1 V ≈ 24 Wh, which is **about 1.5 h** of typical operation. The software warns below
10.2 V (INA219).

## 4. Printed parts (`cad/stl/`, from `cad/forklift.scad`)

| File | Qty | Material / settings | Notes |
|---|---|---|---|
| base_plate.stl | 1 | PETG, 4 walls, 30 % gyroid | 228 × 236 mm. **Needs a 235 mm bed**, or split it at x = −40 with the dovetail option (next steps) |
| upper_deck.stl | 1 | PETG, 3 walls | Pi 5, start button, main switch, **e-stop at the top centre**, BNO085 near the turning centre |
| mast_column.stl | 1 | PETG, 4 walls, 40 %; print lying flat | MGN9 rail (M3, 20 mm pitch), pancake stepper at the foot, socket for the camera post |
| fork_carriage.stl | 1 | PETG, 100 % | MGN9C block, tine clamp, box-seated microswitch pocket |
| camera_mount.stl | 1 | PETG | 45° down-tilt, sits on the 10 × 10 mm aluminium post |
| caster_spacer_rear / _front.stl | 1 + 1 | PETG, 100 % | the front spacer is 3 mm shorter (anti-tip) |
| side_tof_tower.stl | 2 | PETG | puts the side ToF at 135 mm, the height of the level-1 board fronts |
| tof_bracket.stl | 3 | PETG | VL53L1X carriers |

## 5. Sensors and what each is for
| Sensor | Used for |
|---|---|
| Camera (400 mm, 45° down) | dot cards (high-res still), cones, box face alignment (lateral and range), product shape from above, occupancy of rack units |
| BNO085 game rotation vector | heading (gyro + accelerometer fusion, no magnetometer, so steel in the venue does not disturb it) |
| 2 × wheel encoders | distance and heading rate (odometry) |
| VL53L1X left / right (135 mm high) | **start station detection** (wall at ≈331 mm on one side only); aisle centring against rack board fronts; wall distance |
| VL53L1X front (fork level) | distance to the workbench and walls |
| INA219 | battery voltage and current (logged) |
| Box-seated microswitch | confirms the box is on the tine after a pick or released after a place |

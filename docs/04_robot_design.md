# Step 4 – Robot design

![assembly](../cad/assembly_preview.png)

*OpenSCAD render of `cad/forklift.scad` (assembly view; reference parts such as wheels, motor,
battery and Pi are simplified blocks). Side view: `cad/assembly_side.png`.*

## 1. Concept: a small Ackermann forklift ("reach truck")

| Choice | Reason |
|---|---|
| **Car-like 4-wheel vehicle**: one rear driving axle, servo-steered front axle (Ackermann) | Required by Future Engineers [PRIOR-SEASON GR] |
| **Fork at the front**, one 40 × 3 mm aluminium tine, **95 mm exposed** ahead of the clamp | The official boxes stand on legs that leave a **55 × 10 mm tunnel** facing the aisle (see Step 1 §4.1). A single 40 mm tine gives ±7.5 mm lateral tolerance. At 3 mm thick it gives +7 mm of vertical clearance. |
| **Stepper + belt lift on an MGN9 linear rail**, ~200 mm travel, tine underside **45 → 246 mm** | Covers the workbench (45 mm), rack level 1 (135 mm) and level 2 (225 mm), plus 10 mm to lift the box. A stepper gives **repeatable heights without an encoder** (0.025 mm/microstep at 1/8 step) and homes on a limit switch. |
| Camera at the **top of the mast**, tilted 30° down | Sees over the fork and over a carried box. Sees the shelf lip, the box face, the cones and the dot cards. |
| Battery low and slightly rear (x = 50–84 mm) | Counterweights a box carried on the fork |
| Wheelbase **130 mm**, max steer 32° → min. turning radius **≈ 208 mm** | Short wheelbase so the robot can turn in the aisles |

**Fork reach (design iteration found in simulation).** The first layout (mast at x = 175 mm, 60 mm tine)
left only ~40 mm between the fork tip and the front wheels/mast. The tine could not get under the
box's centre (50 mm deep) without the body hitting the rack or the workbench. The mast was moved
back between the front wheels (x = 150 mm) and the tine lengthened to 95 mm exposed. The robot now
inserts **75 mm** (past the box's centre of mass) while its body stays ~20 mm off the face.

### Envelope (measured on `cad/assembly.stl`)
**296 mm (L) × 190 mm (W) × 291 mm (H)**, inside the prior-season 300 × 200 × 300 mm limit
(4 / 10 / 9 mm margin; the length is tight on purpose: see the fork note below). Estimated mass: printed parts ≈ 0.38 kg (PETG, 3 walls, 25 % infill) + electronics
≈ 0.55 kg + motor/stepper/rail ≈ 0.33 kg + battery 0.18 kg ≈ **1.44 kg**. That is **close to the
1.5 kg prior-season limit**. Weigh the parts as they are printed; if the robot is overweight, print
the deck and mast at 15 % infill first.

**Top shelf (~315 mm):** out of reach in the 300 mm envelope. Option if GR allows the robot to grow
after the start: a printed telescopic 2nd stage (a second MGN7 rail riding on the first carriage,
1:2 belt). Not part of the base design.

## 2. Parts list (total **$591**, budget $700)

The full list with links is in **[`bom.csv`](bom.csv)**. `python3 tools/bom_total.py` prints:

| Category | Cost |
|---|---|
| Compute (Pi 5 8 GB, Active Cooler, 64 GB microSD) | $112 |
| Vision (Camera Module 3 Wide, Pi 5 camera cable) | $38 |
| Real-time I/O (Raspberry Pi Pico 2) | $7 |
| Drive (Pololu 25D 20.4:1 encoder gearmotor, DRV8874, wheels, hubs, axle, bearings) | $104 |
| Steering (metal-gear servo, ball links) | $20 |
| Lift (NEMA17 pancake, TMC2209, MGN9 rail, GT2 belt, Al flat bar, limit switches) | $59 |
| Sensors (BNO085 IMU, 3 × VL53L1X, INA219) | $74 |
| Power (3S 2200 mAh LiPo, charger + bag, 5 V/5.5 A and 6 V regulators, switch, fuse) | $113 |
| UI (start button, buzzer) | $6 |
| Build (PETG, screws/standoffs, wire/connectors, strap) | $58 |
| **Total** | **$591** (margin **$109** for shipping, tax, a spare servo and a spare camera) |

Prices are typical US list prices from 2025–26, taken from memory: the build session could not
reach the vendor sites. **Re-check each price before ordering.**

### Why a microcontroller (Pico 2) next to the Pi 5?
1. **Encoder counting.** The 25D encoder gives 48 × 20.4 ≈ **979 counts per wheel revolution**:
   ~8 kHz at full speed. A Python process on Linux misses edges whenever the scheduler or the GC
   pauses it. The Pico's **PIO** counts quadrature in hardware with zero CPU.
2. **Step pulses for the lift**: up to 16 kHz with even spacing, again from PIO.
3. **Deterministic 1 kHz control loop** for the wheel-speed PID, independent of vision frame time
   (20–40 ms).
4. **Safety watchdog.** If the Pi doesn't send a command for **250 ms** (Python crash, kernel hang,
   SD-card stall), the Pico stops the drive motor and centres the steering by itself.
5. **Electrical isolation.** Motor noise and back-EMF stay on the Pico/driver side.
   The Pi 5 never touches a power transistor.

A motor HAT would solve only the PWM part (not counting, not the watchdog) and costs more. The Pico 2
costs $7.

### Why these regulators?
The Pi 5 needs **5 V at up to 5 A** to power full USB current, the camera and a loaded CPU. The Pololu
D36V50F5 gives 5.5 A continuous from the 3S pack. Because the Pi is fed through the **GPIO 5 V
pins** (not USB-C PD), you must tell the firmware a 5 A supply is present (see
`05_pi_setup.md`). The servo gets its own 6 V regulator, so a servo stall can never brown out
the Pi.

## 3. Wiring diagram (text)

```
                 3S LiPo 11.1 V (XT60)
                        |
                 [5 A blade fuse]
                        |
                 [MAIN SWITCH] ------------------------------------------+
                        |  VBAT (9.6–12.6 V)                              |
        +---------------+-----------------+----------------+              |
        |               |                 |                |              |
  [D36V50F5 5V]   [D36V28F6 6V]     [DRV8874 VM]     [TMC2209 VM]   [INA219 Vin+ / Vin- in series
        |               |                 |                |          with the battery + line]
   5V_PI rail       6V_SERVO rail     drive motor      lift stepper
        |               |
   Pi 5 pins 2+4    servo red wire
   (+ Pico VSYS     (servo GND to common GND)
    via Schottky)
   GND: Pi pins 6,9,14,20,25,30,34,39 – all grounds joined at one star point on the base plate
```

### 3.1 Raspberry Pi 5 GPIO (40-pin header)

| Pi pin | BCM GPIO | Function | Connected to |
|---|---|---|---|
| 2, 4 | 5 V | Power **in** | 5 V/5.5 A regulator output (short, 18 AWG) |
| 6, 9 | GND | Ground | Star ground |
| 1 | 3V3 | Logic supply | INA219 VCC, BNO085 VIN, VL53L1X VIN ×3 |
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
| 31 | GPIO6 | Start-button LED (via 220 Ω) | "ready" indicator |
| 33 | GPIO13 | Buzzer (via NPN or direct for 3.3 V piezo) | |
| 37 | GPIO26 | Pico **RUN** (reset), open-drain | lets the Pi reset the Pico |
| 36 | GPIO16 | Spare: "stop/abort" button (optional) | |
| CAM/DISP 0 | – | Camera Module 3 Wide (22-pin, 300 mm cable) | |

`/boot/firmware/config.txt` additions: `dtparam=i2c_arm=on,i2c_arm_baudrate=400000`,
`dtparam=uart0=on` (UART0 on GPIO14/15 = `/dev/ttyAMA0`), `usb_max_current_enable=1`.

### 3.2 Raspberry Pi Pico 2 pins

| Pico pin | Function | Connected to |
|---|---|---|
| GP0 / GP1 | UART0 TX / RX, 921 600 baud | Pi GPIO15 / GPIO14 |
| GP2 | PWM 20 kHz → DRV8874 **EN** | |
| GP3 | DRV8874 **PH** (direction) | |
| GP4 | DRV8874 **nSLEEP** (high = enabled) | |
| GP5 | DRV8874 **nFAULT** (input, pull-up) | |
| GP26 / ADC0 | DRV8874 **IPROPI** (current sense, 2.49 kΩ to GND on the carrier) | |
| GP6 / GP7 | Encoder A / B (PIO quadrature) | through 10 k / 20 k dividers (encoder powered at 5 V) |
| GP8 | Steering servo signal, 50 Hz, 1000–2000 µs | servo powered from the 6 V rail |
| GP10 | TMC2209 **STEP** (PIO) | |
| GP11 | TMC2209 **DIR** | |
| GP12 | TMC2209 **EN** (low = enabled) | MS1/MS2 to GND → 1/8 step (TMC2209 default stand-alone) |
| GP14 | Lift **home** limit switch (to GND, pull-up) | bottom of mast |
| GP15 | **Box-seated** switch on the fork carriage (to GND, pull-up) | |
| GP25 | On-board LED (heartbeat) | |
| VSYS | 5 V from the 5 V rail via a Schottky diode (so USB debugging is safe) | |
| GND | Common ground | |

### 3.3 Power budget

| Load | Typ. | Peak |
|---|---|---|
| Pi 5 + camera + cooler (vision loop) | 6 W | 12 W |
| Drive motor (LP 12 V) | 3 W | 13 W (stall) |
| Servo (6 V) | 1 W | 15 W (stall) |
| Lift stepper (1 A/phase, 12 V chopper) | 4 W | 8 W |
| **Total** | **~14 W** | ~45 W |

2200 mAh × 11.1 V ≈ 24 Wh → **≈ 1.5 h** of typical operation, far more than practice needs.
The software stops at 10.2 V, read from the INA219.

## 4. Printed parts (`cad/stl/`)

| File | Qty | Material / settings | Notes |
|---|---|---|---|
| base_plate.stl | 1 | PETG, 4 walls, 30 % gyroid | 205 × 120 × 4 mm. Fits a 220 mm bed. |
| upper_deck.stl | 1 | PETG, 3 walls, 20 % | x = 40–144 mm; Pi 5 (58 × 49 M2.5), start button, switch, BNO085 |
| mast_column.stl | 1 | PETG, 4 walls, 40 %; print lying flat | Rail screws M3 every 20 mm; NEMA17 pancake at the foot |
| fork_carriage.stl | 1 | PETG, 100 % | Bolts to the MGN9C carriage; clamps the tine with 2 × M3 |
| camera_mount.stl | 1 | PETG | 30° down-tilt; Camera Module 3 M2 holes 21 × 12.5 |
| rear_bearing_block.stl | 2 | PETG, 100 % | 626ZZ bearing for the 6 mm rear axle |
| front_axle_beam.stl | 1 | PETG, 100 % | King-pin M3 bolts at ±66 mm |
| knuckle_left/right.stl | 1 + 1 | PETG, 100 % | Ackermann arm angle calculated from wheelbase/track |
| wheel_front.stl | 2 | PETG | 2 × 625ZZ per wheel, O-ring/silicone band tyre |
| servo_horn_link.stl | 1 | PETG | Centre link to the tie rods |
| tof_bracket.stl | 3 | PETG | VL53L1X carriers |

The rear spur gears (m = 1, 20 T : 20 T, 6 mm wide) are not modelled. Print them from any
parametric gear library (e.g., the `gears` library for OpenSCAD), or buy a 20 T m1 brass pair.
That is listed as a next step.

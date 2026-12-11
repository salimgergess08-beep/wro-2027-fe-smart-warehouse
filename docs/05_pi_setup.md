# Step 5b – Raspberry Pi 5 setup (OS, libraries, autostart)

## 1. Flash the OS
1. Raspberry Pi Imager → **Raspberry Pi 5** → **Raspberry Pi OS (64-bit)** (Bookworm or newer,
   *with* desktop is fine for development).
2. In the Imager's settings (⚙): hostname `wro-fe`, user `pi` + password, Wi-Fi (for
   development only), **enable SSH**.
3. Boot, `ssh pi@wro-fe.local`, then `sudo apt update && sudo apt full-upgrade -y && sudo reboot`.

## 2. Get the code and run the setup script
```bash
cd ~ && git clone <your repo URL> wro-2027-fe-smart-warehouse
cd wro-2027-fe-smart-warehouse
sudo bash deploy/setup_pi.sh       # apt + venv + I2C/UART/5 A config + systemd service
sudo reboot
```
`deploy/setup_pi.sh` does the following (read it before running):
* apt: `python3-picamera2 python3-opencv python3-gpiozero python3-lgpio python3-serial …`.
  picamera2/libcamera **must** come from apt, not pip.
* a venv with `--system-site-packages` (sees the apt packages), plus `requirements.txt` (Adafruit
  BNO085/VL53L1X/INA219 drivers).
* `/boot/firmware/config.txt`: `dtparam=i2c_arm=on,i2c_arm_baudrate=400000`, `dtparam=uart0=on`,
  `usb_max_current_enable=1`. It disables the serial login console.
* EEPROM `PSU_MAX_CURRENT=5000`. The Pi is powered through the GPIO 5 V pins, so it can't
  negotiate 5 A over USB-PD; without this it limits USB current and warns about the supply.
* adds `pi` to `dialout,i2c,gpio,video`.
* installs and enables **`wro-robot.service`** (autostart).

## 3. Check the hardware
```bash
libcamera-hello --list-cameras         # Camera Module 3 Wide must be listed (imx708_wide)
i2cdetect -y 1                         # expect 0x40 (INA219), 0x4a (BNO085), 0x29 (ToF, before re-addressing)
ls -l /dev/ttyAMA0                     # UART0 to the Pico
vcgencmd get_throttled                 # must be 0x0 under load (power + cooling OK)
```

## 4. Flash the Pico 2
1. Hold BOOTSEL, plug the Pico into a PC, and copy the **MicroPython for RP2350** UF2 onto it.
2. Plug the Pico into a USB port of the Pi (or a laptop) and run `bash tools/flash_pico.sh`
   (uses `mpremote`, installed by `requirements.txt`).
3. The on-board LED blinks at 1 Hz = control loop running. Then `python3 tools/hw_check.py`.

The complete order of bring-up and tests after the build is in [`07_bringup_guide.md`](07_bringup_guide.md).

## 5. Autostart behaviour
* `wro-robot.service` starts at boot and runs `python -m wro_fe.main`. It beeps twice and **blinks
  the start-button LED** = READY. The robot does **nothing** until the start button is pressed
  (GR p. 10 §6.9–6.13: one power switch → waiting state → one start button, no menus).
* The **mission program** (1 = Route Replanning, 2 = Product Classification) comes from
  `config/mission_sequence.yaml`; set it before quarantine with `competition_mode.sh on 1|2`.
* After the run (or a crash) systemd restarts it after 2 s, ready again.
* Logs: `journalctl -u wro-robot -f`. Each run also writes `~/runs/<timestamp>/run.log`,
  `events.jsonl` and sample camera images.
* Stop it for development: `sudo systemctl stop wro-robot`. Run by hand:
  `PYTHONPATH=src .venv/bin/python -m wro_fe.main --no-wait`.

## 6. Competition day
```bash
sudo bash deploy/competition_mode.sh on 1   # Wi-Fi + Bluetooth off, mission 1 program
```
GR p. 9 §6.4–6.6: no communication with anything outside the robot during runs, and
on-board links must be wired. Practice time allows wireless (§9.11); use `… off` there.
Then power-cycle with the main switch and wait for the blinking LED.
Use `… off` afterwards to get Wi-Fi back.

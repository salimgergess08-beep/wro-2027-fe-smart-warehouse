#!/usr/bin/env bash
# One-time setup of a fresh Raspberry Pi OS (64-bit, Bookworm or newer) on the Pi 5.
# Run on the Pi:  sudo bash deploy/setup_pi.sh   (from the repo root, as user "pi" via sudo)
set -euo pipefail
REPO_DIR="$(cd "$(dirname "$0")/.." && pwd)"
RUN_USER="${SUDO_USER:-pi}"
CFG=/boot/firmware/config.txt

echo "== apt packages"
apt-get update
apt-get install -y python3-picamera2 python3-opencv python3-numpy python3-yaml python3-serial \
    python3-gpiozero python3-lgpio python3-venv python3-pip i2c-tools git

echo "== Python venv with access to the apt packages (picamera2/libcamera are apt-only)"
sudo -u "$RUN_USER" python3 -m venv --system-site-packages "$REPO_DIR/.venv"
sudo -u "$RUN_USER" "$REPO_DIR/.venv/bin/pip" install -r "$REPO_DIR/requirements.txt"

echo "== interfaces: I2C 400 kHz, UART0 on GPIO14/15, no serial console, 5 A supply on GPIO 5V"
add_line() { grep -qxF "$1" "$CFG" || echo "$1" >> "$CFG"; }
add_line "dtparam=i2c_arm=on,i2c_arm_baudrate=400000"
add_line "dtparam=uart0=on"
add_line "usb_max_current_enable=1"
add_line "camera_auto_detect=1"
raspi-config nonint do_serial_cons 1      # disable login shell on serial
raspi-config nonint do_serial_hw 0        # enable the UART hardware
raspi-config nonint do_i2c 0
# The bootloader must also be told that the supply can deliver 5 A (Pi is fed via GPIO, no USB-PD)
if command -v rpi-eeprom-config >/dev/null; then
  tmp=$(mktemp); rpi-eeprom-config > "$tmp"
  grep -q '^PSU_MAX_CURRENT=' "$tmp" && sed -i 's/^PSU_MAX_CURRENT=.*/PSU_MAX_CURRENT=5000/' "$tmp" || echo "PSU_MAX_CURRENT=5000" >> "$tmp"
  rpi-eeprom-config --apply "$tmp" || true
fi
usermod -aG dialout,i2c,gpio,video "$RUN_USER"

echo "== competition mode: no Wi-Fi / Bluetooth during runs (prior-season rule – verify 2027)"
echo "   Wi-Fi + BT stay ON for development. Before the competition run:  sudo bash deploy/competition_mode.sh on"

echo "== autostart service"
sed "s#@REPO@#$REPO_DIR#g; s#@USER@#$RUN_USER#g" "$REPO_DIR/deploy/wro-robot.service" > /etc/systemd/system/wro-robot.service
systemctl daemon-reload
systemctl enable wro-robot.service
mkdir -p "/home/$RUN_USER/runs" && chown "$RUN_USER" "/home/$RUN_USER/runs"
echo "Done. Reboot now:  sudo reboot"

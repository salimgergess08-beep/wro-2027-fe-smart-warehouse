#!/usr/bin/env bash
# Copy the firmware to the Raspberry Pi Pico 2 (MicroPython must already be on it, see below).
#   bash tools/flash_pico.sh            # Pico connected by USB (to the Pi 5 or to a laptop)
#
# First time only: install MicroPython on the Pico 2:
#   1. hold the BOOTSEL button while plugging the Pico into USB -> a drive "RP2350" appears
#   2. copy the RP2350 (Pico 2) MicroPython .uf2 from https://micropython.org/download/RPI_PICO2/
#      onto that drive; the Pico reboots into MicroPython
# Needs mpremote:  pip install mpremote   (on the Pi: .venv/bin/pip install mpremote)
set -euo pipefail
HERE="$(cd "$(dirname "$0")/.." && pwd)"
MPR="$(command -v mpremote || echo "$HERE/.venv/bin/mpremote")"
# the service talks to the Pico over the UART, not USB, but stop it so the robot stays still
sudo systemctl stop wro-robot 2>/dev/null || true
"$MPR" connect auto cp "$HERE/firmware/pico/main.py" :main.py
"$MPR" connect auto reset
echo "Firmware copied. The Pico LED blinks once a second (on 0.5 s, off 0.5 s) when main.py runs."
echo "Check:  python3 tools/hw_check.py --only pico"

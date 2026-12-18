#!/usr/bin/env bash
# Copy the Robot 4 firmware to the Raspberry Pi Pico (MicroPython must already be on it).
#   bash tools/flash_pico_robot4.sh        # Pico connected by USB (to the Pi 5 or to a laptop)
#
# First time only: install MicroPython on the Pico:
#   1. hold BOOTSEL while plugging the Pico into USB -> a drive "RPI-RP2" (Pico) or "RP2350" (Pico 2) appears
#   2. copy the matching MicroPython .uf2 onto it (micropython.org/download/RPI_PICO/ or /RPI_PICO2/)
# Needs mpremote:  .venv/bin/pip install mpremote
set -euo pipefail
HERE="$(cd "$(dirname "$0")/.." && pwd)"
MPR="$(command -v mpremote || echo "$HERE/.venv/bin/mpremote")"
sudo systemctl stop wro-robot wro-robot4 2>/dev/null || true
"$MPR" connect auto cp "$HERE/firmware/pico_robot4/main.py" :main.py
"$MPR" connect auto reset
echo "Robot 4 firmware copied. The Pico LED blinks once a second when main.py runs."
echo "Check:  .venv/bin/python tools/robot4_test.py status"

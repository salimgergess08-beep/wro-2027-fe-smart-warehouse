#!/usr/bin/env bash
# Turn radios off (on) for competition runs. Usage: sudo bash deploy/competition_mode.sh on|off
set -euo pipefail
case "${1:-}" in
  on)  rfkill block wifi; rfkill block bluetooth; echo "radios OFF (competition mode)";;
  off) rfkill unblock wifi; rfkill unblock bluetooth; echo "radios ON (development mode)";;
  *) echo "usage: $0 on|off"; exit 1;;
esac

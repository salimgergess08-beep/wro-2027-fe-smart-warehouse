#!/usr/bin/env bash
# Competition helper.
#   sudo bash deploy/competition_mode.sh on [1|2]  -> radios OFF (GR 6.4-6.6: no communication with
#                                                   anything outside the robot during runs) and,
#                                                   optionally, select the mission program
#   sudo bash deploy/competition_mode.sh off       -> radios ON (development / practice time)
# Selecting the mission PROGRAM is done before the robot goes into quarantine; nothing about the
# randomised field setup is ever entered (GR 6.14).
set -euo pipefail
REPO="$(cd "$(dirname "$0")/.." && pwd)"
case "${1:-}" in
  on)
    rfkill block wifi; rfkill block bluetooth; echo "radios OFF (competition mode)"
    if [[ -n "${2:-}" ]]; then
      [[ "$2" == 1 || "$2" == 2 ]] || { echo "mission must be 1 or 2"; exit 1; }
      sed -i "s/^mission: .*/mission: $2/" "$REPO/config/mission_sequence.yaml"
      echo "CODE MISSION $2 selected ($( [[ $2 == 1 ]] && echo 'Route Replanning' || echo 'Product Classification')): same program as code_mission_$2.py"
    fi
    systemctl restart wro-robot || true;;
  off) rfkill unblock wifi; rfkill unblock bluetooth; echo "radios ON (development mode)";;
  *) echo "usage: $0 on [1|2] | off"; exit 1;;
esac

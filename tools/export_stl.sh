#!/usr/bin/env bash
# Export every printable part of cad/forklift.scad to cad/stl/*.stl and render a preview PNG.
set -euo pipefail
command -v xvfb-run >/dev/null && XVFB="xvfb-run -a"
cd "$(dirname "$0")/../cad"
mkdir -p stl
parts=(base_plate upper_deck rear_bearing_block front_axle_beam knuckle_left knuckle_right
       wheel_front servo_horn_link mast_column fork_carriage camera_mount tof_bracket)
for p in "${parts[@]}"; do
  echo "exporting $p"
  openscad -q -o "stl/$p.stl" -D "part=\"$p\"" forklift.scad
done
openscad -q -o assembly.stl -D 'part="assembly"' forklift.scad || true
${XVFB:-} openscad -q --render -o assembly_preview.png --imgsize=1400,1000 --camera=150,0,140,60,0,215,900 --colorscheme=Tomorrow -D 'part="assembly"' forklift.scad || true

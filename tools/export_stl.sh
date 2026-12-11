#!/usr/bin/env bash
# Export every printable part of cad/forklift.scad to cad/stl/*.stl and render preview PNGs.
set -euo pipefail
command -v xvfb-run >/dev/null && XVFB="xvfb-run -a"
cd "$(dirname "$0")/../cad"
mkdir -p stl
rm -f stl/*.stl
parts=(base_plate upper_deck caster_spacer_rear caster_spacer_front mast_column fork_carriage
       camera_mount tof_bracket side_tof_tower)
for p in "${parts[@]}"; do
  echo "exporting $p"
  openscad -q -o "stl/$p.stl" -D "part=\"$p\"" forklift.scad
done
openscad -q -o assembly.stl -D 'part="assembly"' forklift.scad || true
${XVFB:-} openscad -q --render -o assembly_preview.png --imgsize=1400,1000 --camera=0,0,180,60,0,215,1100 --colorscheme=Tomorrow -D 'part="assembly"' forklift.scad || true
${XVFB:-} openscad -q --render -o assembly_side.png --imgsize=1400,1000 --camera=0,0,200,90,0,0,1100 --colorscheme=Tomorrow -D 'part="assembly"' forklift.scad || true
${XVFB:-} openscad -q --render -o assembly_top.png --imgsize=1000,1000 --camera=0,0,0,0,0,0,900 --colorscheme=Tomorrow -D 'part="assembly"' forklift.scad || true

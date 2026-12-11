#!/usr/bin/env bash
# Render 300 turntable frames of cad/forklift.scad (one full turn, fork going up and down twice).
#   bash tools/video/render_turntable.sh build/video/turn
# Needs OpenSCAD and Xvfb (xvfb-run) for the OpenGL preview renderer (~0.6 s per frame).
set -euo pipefail
OUT="$(realpath -m "${1:-build/video/turn}")"
CAD="$(cd "$(dirname "$0")/../../cad" && pwd)"
mkdir -p "$OUT"
render() {
  i=$1
  a=$(python3 -c "print(round(30+360*$i/300,2))")
  z=$(python3 -c "import math;print(round(50+90*(1-math.cos(4*math.pi*$i/300)),1))")
  xvfb-run -a openscad -q --preview -o "$OUT/f$(printf %03d "$i").png" --imgsize=1100,1000 \
    --camera=0,0,190,62,0,"$a",1350 --colorscheme=Tomorrow -D 'part="assembly"' -D view_carriage_z="$z" \
    "$CAD/forklift.scad"
}
export -f render; export OUT CAD
seq 0 299 | xargs -P 4 -I{} bash -c 'render {}'

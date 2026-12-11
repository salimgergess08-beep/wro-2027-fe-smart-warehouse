// =====================================================================
//  WRO 2027 FE Smart Warehouse – Raspberry Pi 5 forklift robot, v3 (differential drive)
//  Parametric chassis in OpenSCAD.  Units: mm.
//  Axes: +X forward, +Y left, +Z up.  ORIGIN = midpoint of the two drive wheels on the ground
//  = the turning centre when the robot spins on the spot.
//
//  Export one printable part:   openscad -o stl/base_plate.stl -D 'part="base_plate"' forklift.scad
//  Full assembly (not printable): part="assembly" (default).   All parts: tools/export_stl.sh
//
//  DESIGN RULE: every point of the robot, including the fork tine and a carried box, stays inside
//  R_MAX = 175 mm of the turning centre, so it can turn 90 deg inside the 400 mm aisles
//  (25 mm clearance each side).  Size limit 500 x 500 x 500 mm (GR 5.6): ours 342 x 236 x 415.
// =====================================================================

part = "assembly";
$fn = 64;

R_MAX      = 175;
// ---------- drive ----------
wheel_d    = 70;      // Pololu 70 x 8 mm wheels
wheel_w    = 8;
wheel_y    = 105;     // wheel centre-plane distance from the centre line (track 210)
motor_d    = 25;      // Pololu 25D HP gearmotor with 48 CPR encoder, 67 mm long (excluding shaft)
motor_l    = 67;
// ---------- base plate ----------
plate_z    = 50;      // underside of the base plate above ground (motors hang below it)
plate_t    = 4;
plate_r    = 172;     // rear outline radius
plate_hw   = 118;     // half width
plate_xf   = 50;      // front edge of the plate (15 mm clearance at full insertion)
// ---------- upper deck (Pi 5) ----------
deck_z     = plate_z + plate_t + 46;
// ---------- mast / lift ----------
mast_x     = 28;      // rear face of the printed mast column (16 deep -> rail face at x=44)
mast_top   = 320;     // top of the printed column above ground
rail_len   = 250;     // MGN9 rail; MGN9C carriage -> 200 mm travel
cam_z      = 400;     // camera lens height
tine_x0    = 70;      // tine leaves the clamp here...
tine_x1    = 170;     // ...and ends here (100 mm exposed); tip radius 171 mm
fork_w     = 30;      // 55 mm box tunnel -> +-12.5 mm lateral tolerance
fork_t     = 3;       // 40 x 3 mm aluminium flat bar (tunnel is 10 mm high)
// ---------- casters ----------
caster_rear_x  = -140;
caster_front_x = 35;  // anti-tip: 3 mm above the ground in normal driving

pi_holes   = [[0,0],[58,0],[0,49],[58,49]];          // Raspberry Pi 5, M2.5
pico_holes = [[0,0],[47,0],[0,11.4],[47,11.4]];      // Pico 2, M2

module hole_pattern(pts, d) { for (p = pts) translate([p[0], p[1], -1]) cylinder(d=d, h=50); }
module slot(len, d, h=50) { hull() { cylinder(d=d,h=h); translate([len,0,0]) cylinder(d=d,h=h); } }

// plate outline: circle R=plate_r clipped to |y| <= plate_hw and x <= plate_xf
module outline2d() {
  intersection() {
    circle(r=plate_r);
    translate([-plate_r, -plate_hw]) square([plate_r + plate_xf, 2*plate_hw]);
  }
}

// ---------------------------------------------------------------- base plate
module base_plate() {
  difference() {
    linear_extrude(plate_t) offset(r=-2) offset(r=2) outline2d();
    // wheel slots
    for (s=[-1,1]) translate([-40, s*wheel_y - 8, -1]) cube([80, 16, 10]);
    // Pololu 25D bracket pair (#2676): motors hang under the plate, axis on the wheel axis
    for (s=[-1,1], x=[-8.5, 8.5]) translate([x, s*(wheel_y-20), -1]) cylinder(d=3.3, h=10);
    // battery strap slots (3S 2200 mAh, 105 x 34 x 25, long axis along Y) at x -150..-116
    for (x=[-158, -112]) for (y=[-45, 30]) translate([x, y, -1]) cube([4, 15, 10]);
    // rear ball caster (3/4" Pololu #955 on a printed spacer)
    for (y=[-11, 11]) translate([caster_rear_x, y, -1]) cylinder(d=2.3, h=10);
    // front anti-tip caster
    for (y=[-11, 11]) translate([caster_front_x, y, -1]) cylinder(d=2.3, h=10);
    // Pico 2 (rear right) and two DRV8874 carriers (front of the battery)
    translate([-100, -95, 0]) hole_pattern(pico_holes, 2.2);
    for (y=[-60, 45]) translate([-95, y, -1]) slot(12, 2.4);
    // D36V50F5 5 V regulator + TMC2209
    translate([-60, 70, -1]) slot(20, 2.4);
    translate([-60, -80, -1]) slot(20, 2.4);
    // deck standoffs (M3)
    for (p = [[-95,-55],[15,-55],[-95,55],[15,55]]) translate([p[0],p[1],-1]) cylinder(d=3.3,h=10);
    // mast foot bolts
    for (y=[-18,18]) translate([mast_x-20, y, -1]) cylinder(d=3.3,h=10);
    // side ToF brackets (left/right at x=0) and front ToF (under the fork, x=52)
    for (s=[-1,1]) translate([-20, s*(plate_hw-8), -1]) cylinder(d=3.3,h=10);
    translate([46, -30, -1]) cylinder(d=3.3,h=10);
    // wire pass-throughs and lightening
    translate([-40, -8, -1]) cube([30, 16, 10]);
    for (y=[-50, 50]) translate([-30, y, -1]) cylinder(d=18, h=10);
  }
}

// ---------------------------------------------------------------- upper deck (Pi 5, buttons, IMU)
module upper_deck() {
  difference() {
    translate([-110, -70, 0]) linear_extrude(3) offset(r=6) offset(r=-6) square([136, 140]);
    for (p = [[-95,-55],[15,-55],[-95,55],[15,55]]) translate([p[0],p[1],-1]) cylinder(d=3.3,h=10);
    translate([-80, -24.5, 0]) hole_pattern(pi_holes, 2.7);       // Pi 5, USB/Ethernet to the rear
    translate([-65, -15, -1]) cube([30, 30, 10]);                // cooler airflow
    translate([-100, 50, -1]) cylinder(d=16.2, h=10);            // start button (16 mm)
    translate([-102, -65, -1]) cube([21.5, 15.5, 10]);           // main power rocker switch
    translate([0, 0, -1]) cylinder(d=22.5, h=10);                // 22 mm EMERGENCY STOP (top centre, easy to hit)
    translate([-10, 30, 0]) hole_pattern([[0,0],[20.3,0],[0,12.7],[20.3,12.7]], 2.7); // BNO085 near the turn centre
  }
}

// ---------------------------------------------------------------- caster spacers
module caster_spacer(h) {        // Pololu #955 ball caster is 18.5 mm high with a 3/4" ball
  difference() {
    translate([-15, -18, 0]) cube([30, 36, h]);
    for (y=[-11, 11]) translate([0, y, -1]) cylinder(d=2.4, h=h+2);
    for (y=[-11, 11]) translate([0, y, h-6]) cylinder(d=5, h=7);   // nut traps
  }
}

// ---------------------------------------------------------------- mast + fork
module mast_column() {
  h = mast_top - plate_z - plate_t;
  difference() {
    union() {
      translate([0,-20,0]) cube([16, 40, h]);
      translate([-26,-20,0]) cube([42, 40, 6]);              // foot
      for (y=[-20, 17]) translate([-26, y, 0]) cube([26, 3, 50]);   // gussets
    }
    for (y=[-18,18]) translate([-20, y, -1]) cylinder(d=3.3,h=10);
    for (z=[15:20:h-10]) translate([10,0,z]) rotate([0,90,0]) cylinder(d=2.8,h=20); // rail screws (M3, 20 mm pitch)
    // NEMA17 pancake stepper at the foot drives the GT2 belt; idler at the top
    translate([-1, 0, 30]) rotate([0,90,0]) cylinder(d=23, h=20);
    translate([-1, 0, h-12]) rotate([0,90,0]) cylinder(d=5.2, h=20);
    translate([8, 14, 10]) rotate([0,90,0]) cylinder(d=2.2, h=20);   // lift home switch
    translate([3, -21, 30]) cube([6, 4, h]);                          // camera cable channel
    translate([3, -5, h-30]) cube([10.4, 10.4, 31]);                  // socket for the 10x10 camera post
  }
}

module fork_carriage() {          // bolts to the MGN9C block (M3 15 x 10) and clamps the tine
  difference() {
    union() {
      translate([0,-25,0]) cube([10, 50, 45]);
      translate([0,-fork_w/2-4,0]) cube([tine_x0 - (mast_x+26) + 8, fork_w+8, 10]);
    }
    for (y=[-7.5,7.5], z=[30,40]) translate([-1,y,z]) rotate([0,90,0]) cylinder(d=3.3,h=20);
    translate([6,-fork_w/2-0.2,3]) cube([40, fork_w+0.4, fork_t+0.2]);       // tine slot
    for (y=[-10,10]) translate([12, y, -1]) cylinder(d=3.3, h=20);          // clamp screws
    translate([-1,-23,20]) cube([12,6,8]);                                    // belt clamp
    translate([3, 14, 38]) cube([6, 9, 8]);                                   // box-seated microswitch
  }
}

module fork_tine() {   // reference: 30 x 3 mm aluminium flat bar, tip chamfered to 1.5 mm
  len = tine_x1 - (mast_x + 26 + 6);
  hull() { cube([len - 6, fork_w, fork_t]); translate([len,4,0]) cube([0.1, fork_w-8, 1.5]); }
}

module camera_mount() {  // Camera Module 3 Wide (25 x 24 mm, M2 21 x 12.5), pitched 45 deg down
  difference() {
    union() {
      translate([-8,-14,0]) cube([16, 28, 22]);
      translate([8,0,22]) rotate([0,45,0]) translate([0,-14,-14]) cube([3, 28, 28]);
    }
    translate([-5.2,-5.2,-1]) cube([10.4, 10.4, 18]);                         // post socket
    translate([8,0,22]) rotate([0,45,0]) for (y=[-10.5,10.5], z=[-6.25,6.25]) translate([-1,y,z]) rotate([0,90,0]) cylinder(d=2.2,h=10);
    translate([8,0,22]) rotate([0,45,0]) translate([-1,-4.5,-4.5]) cube([10,9,9]);   // lens / flex clearance
  }
}

module tof_bracket() { // Pololu VL53L1X carrier 13 x 18 mm, 2 x M2; side units sensor at z~135 (rack board fronts)
  difference() {
    union() { cube([20, 3, 22]); cube([20, 14, 3]); }
    for (x=[3.5,16.5]) translate([x,-1,15]) rotate([-90,0,0]) cylinder(d=2.2,h=10);
    translate([10, 9, -1]) cylinder(d=3.3, h=10);
  }
}

module side_tof_tower() {  // raises a side ToF from the plate (z=54) to z=135 to see the rack board fronts
  difference() {
    translate([-10, -6, 0]) cube([20, 12, 81]);
    translate([0, 0, -1]) cylinder(d=3.3, h=10);
    for (z=[66, 78]) translate([-11, 0, z]) rotate([0, 90, 0]) cylinder(d=2.2, h=22);
  }
}

// ---------------------------------------------------------------- assembly view
module wheel_ref() { color("dimgray") rotate([90,0,0]) cylinder(d=wheel_d, h=wheel_w, center=true); }

module assembly(carriage_z = 50) {     // carriage_z = tine underside height above ground
  color("lightsteelblue") translate([0,0,plate_z]) base_plate();
  color("lightblue") translate([0,0,deck_z]) upper_deck();
  color("green") translate([-51,0,deck_z+12]) cube([85,56,18], center=true);           // Pi 5 + cooler
  color("orange") translate([-150,-52,plate_z+plate_t]) cube([34,105,25]);             // battery
  color("red") translate([0,0,deck_z+3]) cylinder(d=40, h=30);                          // e-stop mushroom
  for (s=[-1,1]) translate([0, s*wheel_y, wheel_d/2]) wheel_ref();
  for (s=[-1,1]) color("gray") translate([0, s*(wheel_y-6), wheel_d/2]) rotate([s*90,0,0]) cylinder(d=motor_d, h=motor_l);
  color("tan") translate([caster_rear_x, 0, plate_z - 31.5]) caster_spacer(31.5 - 18.5 + 18.5);
  color("silver") translate([caster_rear_x, 0, 9.5]) sphere(d=19);
  color("tan") translate([caster_front_x, 0, plate_z - 28.5]) caster_spacer(28.5);
  color("silver") translate([caster_front_x, 0, 12.5]) sphere(d=19);
  color("tan") translate([mast_x,0,plate_z+plate_t]) mast_column();
  color("black") translate([mast_x+16,-4.5,plate_z+plate_t+30]) cube([7,9,rail_len]);   // MGN9 rail
  color("silver") translate([mast_x+19,-5,mast_top-30]) cube([10,10,cam_z-mast_top+20]); // 10x10 alu camera post
  color("tan") translate([mast_x+24,0,cam_z-14]) camera_mount();
  color("tan") translate([mast_x+26,0,carriage_z-3]) fork_carriage();
  color("silver") translate([mast_x+32,-fork_w/2,carriage_z]) fork_tine();
  for (s=[-1,1]) color("tan") translate([-20, s*(plate_hw-8), plate_z+plate_t]) side_tof_tower();
  color("tan") translate([46,-30,plate_z+plate_t]) rotate([0,0,-90]) tof_bracket();
  // R_MAX check circle (reference only)
  %translate([0,0,1]) cylinder(r=R_MAX, h=1);
}

// ---------------------------------------------------------------- part selector
view_carriage_z = 50;              // tine height for renders/animation (-D view_carriage_z=...)
if (part == "assembly")            assembly(view_carriage_z);
else if (part == "base_plate")     base_plate();
else if (part == "upper_deck")     upper_deck();
else if (part == "caster_spacer_rear")  caster_spacer(31.5);
else if (part == "caster_spacer_front") caster_spacer(28.5);
else if (part == "mast_column")    mast_column();
else if (part == "fork_carriage")  fork_carriage();
else if (part == "camera_mount")   camera_mount();
else if (part == "tof_bracket")    tof_bracket();
else if (part == "side_tof_tower") side_tof_tower();

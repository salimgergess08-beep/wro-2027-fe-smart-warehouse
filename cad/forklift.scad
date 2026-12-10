// =====================================================================
//  WRO 2027 FE Smart Warehouse – Raspberry Pi 5 forklift robot
//  Parametric chassis in OpenSCAD.  Units: mm.
//  Axes: +X forward, +Y left, +Z up.  X=0 is the rearmost point of the robot.
//
//  Export one printable part:
//    openscad -o stl/base_plate.stl -D 'part="base_plate"' forklift.scad
//  Show the full assembly (not printable): part="assembly"  (default)
//  All parts: run  tools/export_stl.sh
//
//  Envelope target: <=296 L x 190 W x <=295 H; fork tine exposed ~95 mm (box is 100 mm deep)  (prior-season FE limit 300x200x300)
// =====================================================================

part = "assembly";
$fn = 48;

// ---------- key dimensions ----------
wheel_d      = 70;    // Pololu 70x8 mm wheel
wheel_w      = 8;
track_outer  = 190;   // outside of wheel to outside of wheel
wheelbase    = 130;
rear_axle_x  = wheel_d/2;              // 35
front_axle_x = rear_axle_x + wheelbase; // 180
plate_t      = 4;
plate_l      = 190;   // base plate length (x = 10..200)
plate_w      = 120;   // base plate width (wheels outside it)
plate_x0     = 10;
plate_z      = 18;    // underside of base plate above ground (ground clearance)
deck_z       = plate_z + plate_t + 45;  // upper deck (Pi 5) height
deck_l       = 104;   // deck x = 40..144 (mast column starts at 150)
deck_w       = 100;

mast_x       = 150;   // rear face of mast column
mast_h       = 272;   // top of mast above ground
rail_len     = 230;   // MGN9 rail, MGN9C (short) carriage -> ~200 mm travel
fork_len     = 92;    // tine length beyond carriage
fork_w       = 40;    // must be < 55 mm pallet tunnel
fork_t       = 3;     // 3 mm aluminium flat bar (tunnel is 10 mm high)

// Raspberry Pi 5 mounting holes: 58 x 49 mm, M2.5
pi_holes = [[0,0],[58,0],[0,49],[58,49]];
// Raspberry Pi Pico 2: 47.0 x 11.4 mm, M2 holes
pico_holes = [[0,0],[47,0],[0,11.4],[47,11.4]];

module rounded_plate(l, w, t, r=6) {
  linear_extrude(t) offset(r) offset(-r) square([l, w]);
}

module hole_pattern(pts, d) { for (p = pts) translate([p[0], p[1], -1]) cylinder(d=d, h=50); }

module slot(len, d, h=50) { hull() { cylinder(d=d,h=h); translate([len,0,0]) cylinder(d=d,h=h); } }

// ---------------------------------------------------------------- base plate
module base_plate() {
  difference() {
    translate([plate_x0, -plate_w/2, 0]) rounded_plate(plate_l, plate_w, plate_t);
    // battery strap slots (3S 2200 mAh pack ~105 x 34 x 25, long axis along Y, at x 50..84)
    for (x = [44, 86]) for (y = [-35, 20]) translate([x, y, -1]) cube([4, 15, 10]);
    // Pico 2 holes (M2), rear left
    translate([22, 20, 0]) hole_pattern(pico_holes, 2.2);
    // DRV8874 carrier (Pololu 4035, 0.6" x 1.0") – 2 x M2 slots
    translate([22, -45, -1]) slot(15, 2.4);
    // 5 V 5.5 A buck (Pololu D36V50F5) + 6 V buck – M2 slots
    translate([150, -50, -1]) slot(20, 2.4);
    translate([150,  45, -1]) slot(20, 2.4);
    // deck standoffs (M3), 4 corners of deck footprint
    for (p = [[48,-40],[136,-40],[48,40],[136,40]]) translate([p[0],p[1],-1]) cylinder(d=3.3,h=10);
    // rear motor bracket slots (Pololu 25D bracket #2676; motor axis along Y, 20 mm behind the axle,
    // m=1 20T:20T printed spur gears). Slotted along X to set gear mesh.
    for (y=[-30,-10]) translate([10, y, -1]) slot(10, 3.3);
    // rear bearing block holes
    for (s=[-1,1], x=[-7,7]) translate([rear_axle_x+x, s*53, -1]) cylinder(d=3.3,h=10);
    // front axle beam bolts
    for (y=[-35,35]) translate([front_axle_x-8, y, -1]) cylinder(d=3.3,h=10);
    // steering servo pocket (MG996R body 40.7 x 19.7)
    translate([105, -10, -1]) cube([41, 20.5, 10]);
    // mast bolts
    for (y=[-18,18]) translate([mast_x-24, y, -1]) cylinder(d=3.3,h=10);
    // wire pass-throughs
    translate([100, -8, -1]) cube([30, 16, 10]);
    // lightening holes
    translate([180, 32, -1]) cylinder(d=14,h=10);
  }
}

// ---------------------------------------------------------------- upper deck (Pi 5)
module upper_deck() {
  difference() {
    translate([40, -deck_w/2, 0]) rounded_plate(deck_l, deck_w, 3);
    for (p = [[48,-40],[136,-40],[48,40],[136,40]]) translate([p[0],p[1],-1]) cylinder(d=3.3,h=10);
    // Pi 5 holes (board x = 51..136), USB/Ethernet facing rear
    translate([55, -24.5, 0]) hole_pattern(pi_holes, 2.7);
    // airflow under the Pi 5 active cooler
    translate([70, -15, -1]) cube([30, 30, 10]);
    // start button (16 mm) and main switch (rocker 21x15) at rear of deck
    translate([128, 38, -1]) cylinder(d=16.2, h=10);
    translate([118, -47, -1]) cube([21.5, 15.5, 10]);
    // BNO085 (Adafruit 4754, 25.4 x 17.8, M2.5 holes 20.3 x 12.7) near the centre of rotation
    translate([44, 30, 0]) hole_pattern([[0,0],[20.3,0],[0,12.7],[20.3,12.7]], 2.7);
  }
}

// ---------------------------------------------------------------- rear motor + axle blocks
module rear_bearing_block() {
  // holds one 626ZZ (6x19x6) bearing for the 6 mm rear axle
  difference() {
    translate([-12, -6, 0]) cube([24, 12, rear_axle_x - plate_z - plate_t + 14]);
    translate([0, -7, rear_axle_x - plate_z - plate_t]) rotate([-90,0,0]) cylinder(d=19.1, h=6.2);
    translate([0, -7, rear_axle_x - plate_z - plate_t]) rotate([-90,0,0]) cylinder(d=8, h=20);
    for (x=[-7,7]) translate([x,0,-1]) cylinder(d=3.3,h=8);
  }
}

// ---------------------------------------------------------------- steering
module front_axle_beam() {
  difference() {
    translate([-8, -70, 0]) cube([16, 140, 8]);
    for (y=[-35,35]) translate([0, y, -1]) cylinder(d=3.3,h=10);
    // king-pin holes (M3 bolts), at y = +-66
    for (y=[-66,66]) translate([0, y, -1]) cylinder(d=3.2,h=10);
  }
}

module knuckle() {
  // M3 king pin vertical; M5 stub axle bolt horizontal; Ackermann arm pointing rearward/inboard
  ack = atan((plate_w/2 - 6) / wheelbase); // Ackermann angle so arm lines point at rear axle centre
  difference() {
    union() {
      translate([-7, -5, -6]) cube([14, 14, 20]);              // body
      rotate([0,0,180-ack]) translate([0,-4,0]) cube([28, 8, 6]); // steering arm
    }
    translate([0,0,-10]) cylinder(d=3.2, h=40);                // king pin
    translate([0, 0, 4]) rotate([-90,0,0]) cylinder(d=5.2, h=30); // M5 stub axle
    rotate([0,0,180-ack]) translate([24,0,-1]) cylinder(d=3.2,h=10); // tie-rod ball link hole
  }
}

module wheel_front() {
  // printed hub for 2 x 625ZZ (5x16x5) + 70x4 mm O-ring / silicone band tyre
  difference() {
    cylinder(d=wheel_d-6, h=wheel_w);
    translate([0,0,-1]) cylinder(d=16.1, h=5.6);
    translate([0,0,wheel_w-4.6]) cylinder(d=16.1, h=5);
    translate([0,0,-1]) cylinder(d=12, h=20);
    // tyre groove
    translate([0,0,wheel_w/2]) rotate_extrude() translate([wheel_d/2-3,0]) circle(d=4.2);
  }
}

module servo_horn_link() { // tie rod centre link (servo horn to both knuckles)
  difference() {
    hull() { cylinder(d=8,h=4); translate([0,110,0]) cylinder(d=8,h=4); }
    for (y=[0,55,110]) translate([0,y,-1]) cylinder(d=3.2,h=10);
  }
}

// ---------------------------------------------------------------- mast + fork
module mast_column() {
  // 20 x 40 printed column the MGN9 rail screws onto (M3 every 20 mm)
  h = mast_h - plate_z - plate_t - 10;
  difference() {
    union() {
      translate([0,-20,0]) cube([16, 40, h]);
      translate([-30,-20,0]) cube([46, 40, 6]);              // foot
      translate([-30,-3,0]) cube([30, 6, 60]);               // gusset
    }
    for (y=[-18,18]) translate([-24, y, -1]) cylinder(d=3.3,h=10);
    for (z=[15:20:h-10]) translate([10,0,z]) rotate([0,90,0]) cylinder(d=2.8,h=20); // rail screws
    // stepper (NEMA17 pancake) mount at the foot: belt drive
    translate([-1, -15.5, 20]) rotate([0,90,0]) cylinder(d=23, h=20);
    // limit switch holes at bottom
    translate([8, 14, 10]) rotate([0,90,0]) cylinder(d=2.2, h=20);
    // camera cable channel
    translate([4, -21, 30]) cube([6, 4, h]);
  }
}

module fork_carriage() {
  // bolts to MGN9H carriage (M3, 15 x 10 pattern) and clamps the 40x3 aluminium tine
  difference() {
    union() {
      translate([0,-25,0]) cube([10, 50, 45]);
      translate([0,-fork_w/2-4,15]) cube([15, fork_w+8, 10]);     // tine clamp (raised 15 mm -> tine reaches level 2; short so it stops at the box face)
    }
    for (y=[-7.5,7.5], z=[33,43]) translate([-1,y,z]) rotate([0,90,0]) cylinder(d=3.3,h=20);
    translate([8,-fork_w/2-0.2,18]) cube([40, fork_w+0.4, fork_t+0.2]); // tine slot
    for (y=[-10,10]) translate([11, y, 10]) cylinder(d=3.3, h=20);     // tine clamp screws
    translate([-1,-23,15]) cube([12,6,8]);                              // belt clamp
  }
}

module fork_tine() { // reference only – cut from 40 x 3 mm aluminium flat bar, chamfer tip to 1.5 mm
  hull() { cube([fork_len+20, fork_w, fork_t]); translate([fork_len+20,4,0]) cube([0.1, fork_w-8, 1.5]); }
}

module camera_mount() {
  // Camera Module 3: 25 x 24 mm board, M2 holes 21 x 12.5; tilted 30 deg down, sits on top of the mast
  difference() {
    union() {
      translate([-10,-20,0]) cube([26, 40, 5]);
      translate([10,0,5]) rotate([0,30,0]) translate([0,-14,0]) cube([3, 28, 28]);
    }
    for (y=[-18,18]) translate([0,y,-1]) cylinder(d=3.3,h=10);
    translate([10,0,5]) rotate([0,30,0]) for (y=[-10.5,10.5], z=[4.5,17]) translate([-1,y,z]) rotate([0,90,0]) cylinder(d=2.2,h=10);
    translate([10,0,5]) rotate([0,30,0]) translate([-1,-4.5,10]) cube([10,9,9]); // lens clearance
  }
}

module tof_bracket() { // Pololu VL53L1X carrier 13 x 18 mm, 2 x M2 holes
  difference() {
    union() { cube([20, 3, 22]); cube([20, 14, 3]); }
    for (x=[3.5,16.5]) translate([x,-1,15]) rotate([-90,0,0]) cylinder(d=2.2,h=10);
    translate([10, 9, -1]) cylinder(d=3.3, h=10);
  }
}

// ---------------------------------------------------------------- assembly view
module wheel_ref() { color("dimgray") rotate([90,0,0]) cylinder(d=wheel_d, h=wheel_w, center=true); }

module assembly(fork_z = 28) {   // carriage z; tine underside = fork_z + 18
  color("lightsteelblue") translate([0,0,plate_z]) base_plate();
  color("lightblue") translate([0,0,deck_z]) upper_deck();
  color("green") translate([55+29,-24.5+24.5,deck_z+11]) cube([85,56,18], center=true);           // Pi 5 + cooler
  color("orange") translate([50,-52,plate_z+plate_t]) cube([34,105,25]);                       // battery (ref)
  for (s=[-1,1]) translate([rear_axle_x, s*(track_outer/2-wheel_w/2), wheel_d/2]) wheel_ref();
  for (s=[-1,1]) translate([front_axle_x, s*(track_outer/2-wheel_w/2), wheel_d/2]) wheel_ref();
  color("silver") translate([rear_axle_x,0,wheel_d/2]) rotate([90,0,0]) cylinder(d=6,h=track_outer-10,center=true);
  for (s=[-1,1]) translate([rear_axle_x, s*53, plate_z+plate_t]) rear_bearing_block();
  color("gray") translate([rear_axle_x-20,28,wheel_d/2]) rotate([90,0,0]) cylinder(d=25,h=68); // 25D motor (ref)
  translate([front_axle_x, 0, plate_z-8]) front_axle_beam();
  color("tan") translate([mast_x,0,plate_z+plate_t]) mast_column();
  color("black") translate([mast_x+16,-4.5,plate_z+plate_t+5]) cube([10,9,rail_len]);         // MGN9 rail (ref)
  color("tan") translate([mast_x+26,0,fork_z]) fork_carriage();
  color("silver") translate([mast_x+34,-fork_w/2,fork_z+18]) fork_tine();
  color("tan") translate([mast_x+8,0,plate_z+plate_t+mast_h-plate_z-plate_t-10]) camera_mount();
  color("tan") translate([182,-40,plate_z+plate_t]) rotate([0,0,-90]) tof_bracket();
}

// ---------------------------------------------------------------- part selector
if (part == "assembly")           assembly();
else if (part == "base_plate")    base_plate();
else if (part == "upper_deck")    upper_deck();
else if (part == "rear_bearing_block") rear_bearing_block();
else if (part == "front_axle_beam")    front_axle_beam();
else if (part == "knuckle_left")  knuckle();
else if (part == "knuckle_right") mirror([0,1,0]) knuckle();
else if (part == "wheel_front")   wheel_front();
else if (part == "servo_horn_link") servo_horn_link();
else if (part == "mast_column")   mast_column();
else if (part == "fork_carriage") fork_carriage();
else if (part == "camera_mount")  camera_mount();
else if (part == "tof_bracket")   tof_bracket();

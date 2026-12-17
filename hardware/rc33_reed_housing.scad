// =========================================================================
//  MotoTrak - RC-33 reed switch housing (base unit)
//  The reed switch lies flat, its sensing end against the thin TOUCH WALL
//  (the x = 0 end). Hold the magnet fob end-on against that wall.
//  The 4 mm cable leaves through a supported boss at the opposite end.
//  Flat base flange with a zip-tie slot at every corner.
//  Lid is a separate part, glued and sealed. Print both in ASA:
//    housing - upright, flange on the bed, no supports
//    lid     - flat side down, lip up
//
//  MEASURE YOUR SWITCH and set sensor_d / sensor_len.
//  Defaults are the published RC-33 sensor size (~10 mm dia x 18 mm long).
// =========================================================================

/* [Reed switch - measure with calipers] */
sensor_d    = 10.0;   // switch body diameter
sensor_len  = 18.0;   // switch body length
splice_len  = 20.0;   // room behind the switch for the lead-to-cable splice

/* [Cable] */
cable_d     = 4.0;    // pigtail cable diameter
cable_clear = 0.3;    // added to the hole diameter
boss_len    = 5.0;    // length of the strain-relief boss outside the back wall

/* [Zip ties] */
tie_w       = 3.6;    // zip tie width
tie_t       = 1.4;    // zip tie thickness
ear         = 8.0;    // flange width beyond each side wall

/* [Walls] */
wall        = 2.0;    // side and back walls
touch_wall  = 1.2;    // thin end wall the fob touches (thinner = more range)
floor_t     = 3.0;    // base flange / floor thickness
lid_t       = 2.0;    // lid plate thickness
lid_lip     = 1.5;    // lid locating lip height
lid_clear   = 0.2;    // gap per side between lip and inner wall (glue room)

/* [Which parts] */
part = "both";        // "housing", "lid" or "both"

$fn = 64;

// ---- derived ----
int_w  = sensor_d + 4;
int_h  = sensor_d + 3;
int_l  = sensor_len + splice_len;
L_out  = touch_wall + int_l + wall;
W_out  = int_w + 2 * wall;
H_box  = floor_t + int_h;
z_c    = floor_t + sensor_d / 2 + 0.5;          // switch / cable axis height
fl_x0  = 0;
fl_x1  = L_out + boss_len;                       // flange runs under the boss
fl_w   = W_out + 2 * ear;
hole_d = cable_d + cable_clear;

module rounded_rect(x, y, h, r) {
    linear_extrude(h)
        offset(r) offset(-r) square([x, y]);
}

module teardrop_x(d, len) {
    // hole along X, teardrop point up so it prints without support
    rotate([0, 90, 0]) rotate([0, 0, 90])
        linear_extrude(len)
            union() { circle(d = d); rotate(45) square(d / 2); }
}

module housing() {
    difference() {
        union() {
            // base flange
            translate([fl_x0, -fl_w / 2, 0]) rounded_rect(fl_x1 - fl_x0, fl_w, floor_t, 2);
            // box walls
            translate([0, -W_out / 2, 0]) cube([L_out, W_out, H_box]);
            // strain-relief boss, supported down to the flange
            translate([L_out - 0.01, 0, z_c]) rotate([0, 90, 0]) cylinder(h = boss_len + 0.01, r = 4);
            translate([L_out - 0.01, -4, floor_t - 0.01]) cube([boss_len + 0.01, 8, z_c - floor_t + 0.01]);
        }
        // cavity
        translate([touch_wall, -int_w / 2, floor_t]) cube([int_l, int_w, int_h + 1]);
        // cable hole through back wall and boss
        translate([L_out - wall - 1, 0, z_c]) teardrop_x(hole_d, wall + boss_len + 2);
        // zip-tie slots at all four corners (tie runs along the length)
        for (sx = [6, fl_x1 - 6], sy = [-1, 1])
            translate([sx - (tie_w + 0.6) / 2, sy * (W_out / 2 + ear / 2) - (tie_t + 0.6) / 2, -1])
                cube([tie_w + 0.6, tie_t + 0.6, floor_t + 2]);
    }
    // two cradle ribs holding the switch on its axis, front end at the touch wall
    for (rx = [touch_wall + 3, touch_wall + sensor_len - 5])
        difference() {
            translate([rx, -int_w / 2, floor_t - 0.01]) cube([2, int_w, z_c - floor_t + 0.01]);
            translate([rx - 1, 0, z_c]) rotate([0, 90, 0]) cylinder(h = 4, r = sensor_d / 2 + 0.25);
        }
}

module lid() {
    // printed flat side down; lip drops inside the housing
    rounded_rect(L_out, W_out, lid_t, 1);
    translate([touch_wall + lid_clear, wall + lid_clear, lid_t - 0.01])
        cube([int_l - 2 * lid_clear, int_w - 2 * lid_clear, lid_lip + 0.01]);
}

if (part == "housing" || part == "both") translate([0, 0, 0]) housing();
if (part == "lid"     || part == "both") translate([0, fl_w / 2 + 6, 0]) lid();

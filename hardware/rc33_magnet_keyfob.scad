// =========================================================================
//  MotoTrak - RC-33 magnet keychain capsule
//  Holds the MAGNET half of an RC-33 recessed reed contact on a key ring.
//  Print upright (magnet face down on the bed), ASA.
//
//  The magnet slides in from the BOTTOM face and sits flush with it, so the
//  magnet face is the face you hold against the hidden reed switch.
//
//  MEASURE YOUR MAGNET and set magnet_d / magnet_len below. The defaults are
//  RC-33 magnet size (~10 mm dia x 18-19 mm long; the published 14 mm was
//  too short - the magnet stuck out ~5 mm).
// =========================================================================

/* [Magnet - measure with calipers] */
magnet_d     = 10.0;  // magnet body diameter
magnet_len   = 19.0;  // magnet body length (RC-33 magnet measured ~18-19 mm; 19 lets an 18 mm magnet sit flush)
flange_d     = 0;     // lip/flange diameter at one end (0 = no flange)
flange_h     = 0;     // lip/flange thickness (0 = no flange)
fit_clear    = 0.25;  // added to diameter: press fit + glue (0.15 tighter, 0.35 looser)

/* [Capsule] */
body_d       = 16.0;  // outer diameter
body_h       = 27.0;  // height of the straight section (dome sits on top)
base_chamfer = 0.6;   // chamfer on the bottom outer edge (helps elephant's foot)
entry_chamfer= 0.5;   // lead-in chamfer at the pocket mouth

/* [Key ring hole] */
ring_d       = 5.0;   // ring hole diameter
ring_z       = 29.0;  // height of ring hole centre above the bottom face

/* [Face dot - off by default; the exposed magnet face already shows the side] */
dot_d        = 1.6;
dot_depth    = 0;     // set to 0.6 to add a recessed dot on the bottom rim

$fn = 96;

pocket_d = magnet_d + fit_clear;
r_body   = body_d / 2;

module body() {
    union() {
        // straight section with bottom chamfer
        cylinder(h = base_chamfer, r1 = r_body - base_chamfer, r2 = r_body);
        translate([0, 0, base_chamfer])
            cylinder(h = body_h - base_chamfer, r = r_body);
        // dome
        translate([0, 0, body_h]) sphere(r = r_body);
    }
}

module pocket() {
    // magnet bore, open at the bottom face
    translate([0, 0, -1]) cylinder(h = magnet_len + 1, d = pocket_d);
    // 45-degree conical ceiling: prints without bridging, leaves a glue gap
    translate([0, 0, magnet_len])
        cylinder(h = pocket_d / 2, r1 = pocket_d / 2, r2 = 0);
    // lead-in chamfer at the mouth
    translate([0, 0, -0.01])
        cylinder(h = entry_chamfer, r1 = pocket_d / 2 + entry_chamfer, r2 = pocket_d / 2);
    // optional counterbore for a flanged magnet (flange ends up flush at the face)
    if (flange_d > 0 && flange_h > 0)
        translate([0, 0, -1]) cylinder(h = flange_h + 1, d = flange_d + fit_clear);
}

module ring_hole() {
    // teardrop profile pointing up, so the hole prints upright without support
    translate([0, 0, ring_z])
        rotate([90, 0, 0])
            linear_extrude(height = body_d + 2, center = true)
                union() {
                    circle(d = ring_d);
                    rotate(45) square(ring_d / 2);
                }
}

module face_dot() {
    // recessed dot on the bottom rim, between the pocket and the outer edge
    dot_r = (pocket_d / 2 + entry_chamfer + r_body - base_chamfer) / 2;
    if (dot_depth > 0)
        translate([dot_r, 0, -0.01]) cylinder(h = dot_depth + 0.01, d = dot_d, $fn = 32);
}

difference() {
    body();
    pocket();
    ring_hole();
    face_dot();
}

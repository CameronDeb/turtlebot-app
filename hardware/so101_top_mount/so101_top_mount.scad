// SO-101 arm adapter for the TurtleBot 4 top plate.
// Numbers come from params.scad, which make_mount.py writes: change them there and re-run it.
// Origin = midpoint of the two front top-plate screws, +X forward, +Y left, Z up from the top plate.
// Print flat (as modelled), PETG or ASA, 5 walls, 40 % gyroid. Then press in 4 M4 heat-set inserts.
include <params.scad>
$fn = 48;

module footprint2d() {
    intersection() {
        union() {
            translate(BLOCK[0]) square([BLOCK[1][0] - BLOCK[0][0], BLOCK[1][1] - BLOCK[0][1]]);
            // arms out to the two front standoff screws
            for (p = STANDOFF_HOLES)
                hull() {
                    translate(p) circle(d = BAR_W);
                    translate([p[0], p[1] > 0 ? BLOCK[1][1] - 1 : BLOCK[0][1] + 1]) square([BAR_W, 2], center = true);
                }
        }
        // stay on the plate
        intersection() {
            translate(PLATE_CENTRE) circle(r = PLATE_RADIUS - EDGE_KEEP, $fn = 360);
            translate([-500, -500]) square([500 + (FLAT_FRONT ? EDGE_AHEAD - EDGE_KEEP : 500), 1000]);
        }
    }
}

module counterbored(p) {
    translate([p[0], p[1], -1]) cylinder(d = CLEAR_D, h = T + 2);
    translate([p[0], p[1], UNDER_HEAD]) cylinder(d = HEAD_D, h = T);
}

difference() {
    linear_extrude(T) footprint2d();
    // locating pocket: the arm base drops in and can only sit one way
    translate([0, 0, T - POCKET]) linear_extrude(POCKET + 1) offset(delta = POCKET_CLEAR) polygon(ARM_OUTLINE);
    // heat-set inserts under the arm base's 4 wing holes
    for (p = ARM_HOLES) translate([p[0], p[1], T - POCKET - INSERT_DEPTH]) cylinder(d = INSERT_D, h = INSERT_DEPTH + 1);
    // screws into the two front standoffs (replace the stock screws with longer ones)
    for (p = STANDOFF_HOLES) counterbored(p);
    // new bolts through the drilled plate holes, nut + washer underneath
    for (p = NEW_BOLTS) counterbored(p);
    // small mark at the pan axis to check the arm position
    translate([PAN_AXIS[0], PAN_AXIS[1], T - POCKET - 0.6]) cylinder(d = 3, h = 1);
}

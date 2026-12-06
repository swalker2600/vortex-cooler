// =============================================================================
// Vortex cooler tank
//
//   LID   : lid bottom ring (hinged) + lid top cap, around a short 5" tube
//   TANK  : tank top ring (inlet port, hinged) + tank base (drain funnel)
//   STAND : stand + joiner sleeve
//
// Pick what to render with `part` (Customizer dropdown or -D part="..."):
//   "assembly" shows everything in place, with the acrylic tubes as ghosts.
//   Every other choice is laid out in its print orientation, sitting on z = 0.
//
// Hinge: the pin runs outboard of the wall, one knuckle radius below the tank's
// top face. Tank knuckles hang under that face; lid knuckles reach down past
// it, outside the tank wall. Both rings print upside down (tank top ring on
// its top face, lid bottom ring on its rim), so every knuckle grows straight
// up off the part with no overhang steeper than 45 degrees, and the pin holes
// are teardrops. Pin: 3 mm rod, M3 screw, or 3 mm filament (length is echoed).
//
// Self-contained apart from BOSL2 (NPT threads).
// =============================================================================

include <BOSL2/std.scad>
include <BOSL2/threading.scad>

/* [Part] */
part     = "assembly"; // [assembly, lid, lid_bottom_ring, lid_top_cap, tank, tank_top_ring, tank_base, stand, stand_body, stand_joiner]
lid_open = 0;          // [0:5:150] assembly only: how far the lid is swung open, degrees

/* [Tube and walls] */
ws  = 1.2;             // printed wall around the tube
dia = INCH * 5.05;     // socket bore for the 5" OD acrylic tube

/* [Tank] */
tank_height   = 240;   // base bottom to the top ring's top face
ring_h        = 30;    // tank top ring height
plate_t       = 2;     // top plate of the tank top ring
bottle_hole_d = dia - 20;
base_h        = 45;    // tank base height
port_pos      = [0, dia/2 + 15, -5]; // inlet boss centre, relative to the ring's mid-height
port_angle    = 45;    // inlet direction, degrees about Z
boss_r        = 20;

/* [Lid] */
lid_height   = 80;     // lid tube length + 2 * floor
lid_cup_h    = 15;     // height of each lid ring/cap
lid_hole_d   = dia - 10;
seat_chamfer = 5;      // 45 degree seat inside the lid cups; 5 = the whole ledge, no flat overhang
lid_gap      = 0.3;    // lid ring floats this far above the tank when closed

/* [Hinge] */
hinge_angle = 180;     // where the hinge sits around the tank (inlet boss is at 0)
knuckles    = 7;       // odd count: the tank gets both outer knuckles
knuckle_w   = 8;       // pitch along the pin
knuckle_gap = 0.4;     // side clearance between neighbouring knuckles
knuckle_d   = 12;
pin_d       = 3.2;     // hole for a 3 mm pin
hinge_clr   = 0.5;     // radial clearance, lid knuckles to tank wall

/* [Stand] */
leg_height = 90;

/* [Hidden] */
$fn = 64;

od      = dia + 2*ws;
R       = od / 2;
J       = tank_height;            // the joint: tank top face, world Z
lid_z0  = J + lid_gap;            // underside of the lid bottom ring
lid_top = lid_z0 + lid_height + 2*ws;

hinge_r   = knuckle_d / 2;
hinge_a   = hinge_r;              // pin depth below the joint
hinge_y   = R + hinge_r + hinge_clr; // pin distance from the tank axis
hinge_len = knuckles * knuckle_w;
reach     = 12;                   // how far knuckle roots bury into the wall

echo(str("tank OD = ", od, " mm"));
echo(str("hinge pin: ", pin_d - 0.2, " mm x ", hinge_len + 4, " mm"));

// =============================================================================
// Part selector
// =============================================================================

if      (part == "assembly")        assembly();
else if (part == "lid")             { print_lid_bottom_ring(); translate([od + 40, 0, 0]) print_lid_top_cap(); }
else if (part == "lid_bottom_ring") print_lid_bottom_ring();
else if (part == "lid_top_cap")     print_lid_top_cap();
else if (part == "tank")            { print_tank_top_ring(); translate([od + 60, 0, 0]) print_tank_base(); }
else if (part == "tank_top_ring")   print_tank_top_ring();
else if (part == "tank_base")       print_tank_base();
else if (part == "stand")           { print_stand(); translate([od + 70, 0, 0]) print_stand_joiner(); }
else if (part == "stand_body")      print_stand();
else if (part == "stand_joiner")    print_stand_joiner();
else assert(false, str("unknown part: ", part));

// Print orientations. Each puts the part on the bed at z = 0.
module print_lid_bottom_ring() translate([0, 0, lid_z0 + lid_cup_h]) rotate([180, 0, 0]) lid_bottom_ring();
module print_lid_top_cap()     cup(lid_cup_h);
module print_tank_top_ring()   translate([0, 0, J]) rotate([180, 0, 0]) tank_top_ring();
module print_tank_base()       tank_base();
module print_stand()           rotate([180, 0, 0]) stand();
module print_stand_joiner()    translate([0, 0, 15]) stand_joiner();

// Everything in place. Tubes and pin are ghosts (%), so they never export.
module assembly() {
    stand();
    stand_joiner();
    tank_base();
    tank_top_ring();

    lid_pose() {
        lid_bottom_ring();
        lid_top_cap();
        %translate([0, 0, lid_z0 + 2*ws]) tube(lid_height - 2*ws);
    }

    %translate([0, 0, plate_t]) tube(J - 2*plate_t);
    %at_hinge() translate([0, hinge_y, -hinge_a]) rotate([0, 90, 0])
        cylinder(h = hinge_len + 4, d = pin_d - 0.2, center = true);
}

// =============================================================================
// LID
// =============================================================================

// Cup open at the top, floor on the tank, hinge knuckles hanging off one side.
module lid_bottom_ring() {
    difference() {
        union() {
            translate([0, 0, lid_z0]) cup_body(lid_cup_h);
            at_hinge() knuckle_set(lid = true) lid_knuckle_2d();
        }
        translate([0, 0, lid_z0]) cup_cavity(lid_cup_h, lid_hole_d);
    }
}

// Same cup turned over, closed on top.
module lid_top_cap() {
    translate([0, 0, lid_top]) rotate([180, 0, 0]) cup(lid_cup_h);
}

// Swings the lid about the hinge pin by lid_open degrees.
module lid_pose() {
    rotate([0, 0, hinge_angle])
        translate([0, hinge_y, J - hinge_a])
            rotate([-lid_open, 0, 0])
                translate([0, -hinge_y, -(J - hinge_a)])
                    rotate([0, 0, -hinge_angle])
                        children();
}

module cup(h, hole_d = 0) {
    difference() {
        cup_body(h);
        cup_cavity(h, hole_d);
    }
}

module cup_body(h) cylinder(h = h, d = od);

module cup_cavity(h, hole_d = 0) {
    translate([0, 0, 2*ws])
        ccyl(h = h - 2*ws + 0.01, d1 = dia, d2 = dia + 1, bc = seat_chamfer, center = false);
    if (hole_d > 0)
        translate([0, 0, -1]) cylinder(h = h + 2, d = hole_d);
}

// =============================================================================
// TANK
// =============================================================================

// Top ring: socket for the tube underneath, 2 mm top plate with the bottle
// hole, tangential 1/4" NPT inlet, hinge knuckles under the top face.
module tank_top_ring() {
    mid = [0, 0, J - ring_h/2];

    difference() {
        union() {
            ring_outer();
            port_boss(mid + port_pos);
            at_hinge() knuckle_set(lid = false) tank_knuckle_2d();
        }
        translate([0, 0, J - ring_h - plate_t])
            ccyl(h = ring_h, d = dia, tc = 3, center = false);
        translate([0, 0, J - ring_h - 1])
            cylinder(h = ring_h + 2, d = bottle_hole_d);
        inlet_port(mid + port_pos);
    }
}

module ring_outer()
    translate([0, 0, J - ring_h]) ccyl(h = ring_h, d = od, tc = 3, center = false);

// Boss around the inlet. Hulled with a copy shifted 20 mm inward and up, then
// cut at the top face, so its upper side becomes a ramp steeper than 45 degrees: the ring
// prints upside down and that ramp is then the boss's underside.
module port_boss(p) {
    intersection() {
        hull() {
            port_boss_raw(p);
            translate([0, -20, 24]) port_boss_raw(p);
        }
        translate([0, 0, J - ring_h]) cylinder(h = ring_h, r = 2*R);
    }
}

module port_boss_raw(p) {
    h = boss_r * 1.7;
    hull() {
        intersection() {
            ring_outer();
            translate(p) {
                rotate([0, 90, port_angle]) translate([0, 0, -h])
                    cylinder(h = h, d1 = boss_r*2, d2 = boss_r);
                sphere(boss_r);
            }
        }
        translate(p) rotate([0, 0, port_angle]) rotate([0, 90, 0])
            cylinder(h = 0.001, d = 20);
    }
}

module inlet_port(p) {
    translate(p) rotate([0, 0, port_angle]) rotate([0, 90, 0]) {
        translate([0, 0, 3])
            npt_threaded_rod(size = 1/4, $fn = 96, internal = true, $slop = 0.1, anchor = TOP);
        cylinder(h = 80, d = INCH/4, center = true);
    }
}

// Base: tube socket over a paraboloid drain funnel, 1/2" NPT drain below.
module tank_base() {
    difference() {
        ccyl(h = base_h, d = od, bc = 3, center = false);
        translate([0, 0, 21]) funnel();
        cylinder(h = 99, d = INCH/2, center = true);
        translate([0, 0, 7.5]) rotate([0, 180, 0])
            npt_threaded_rod(size = 1/2, $fn = 96, internal = true, $slop = 0.1, anchor = CENTER);
    }
}

module funnel() {
    H  = 10;
    Rp = INCH * 5/2;
    hull() {
        rotate_extrude(convexity = 4)
            polygon(concat([[0, 0]], [for (z = [0 : H/100 : H]) [Rp * sqrt(z/H), z]], [[0, H]]));
        translate([0, 0, H]) cylinder(h = base_h - H - 15, d = dia);
    }
}

// =============================================================================
// HINGE
// Hinge frame: X along the pin, +Y radially out at the hinge, Z = 0 on the
// tank's top face. Profiles are drawn in (Y, Z) and extruded along X.
// =============================================================================

module at_hinge() rotate([0, 0, hinge_angle]) translate([0, 0, J]) children();

// Tank owns the even knuckles (both ends), the lid the odd ones.
module knuckle_set(lid) {
    for (i = [0 : knuckles - 1])
        if ((i % 2 == 1) == lid)
            translate([(i - (knuckles - 1)/2) * knuckle_w, 0, 0])
                rotate([90, 0, 90])
                    linear_extrude(knuckle_w - knuckle_gap, center = true)
                        children();
}

// Pin hole with its point toward -Z: both rings print upside down, so the
// point faces up on the bed.
module pin_hole_2d() {
    translate([hinge_y, -hinge_a])
        hull() {
            circle(d = pin_d);
            translate([0, -pin_d / sqrt(2)]) circle(d = 0.01);
        }
}

// Tank knuckle: a block under the top face with a rounded outer end and a
// 45 degree chamfer up to the top face. Printed upside down: flat on the bed,
// chamfer at 45 degrees, round on top.
module tank_knuckle_2d() {
    difference() {
        hull() {
            translate([hinge_y, -hinge_a]) circle(r = hinge_r);
            translate([R - reach, -hinge_a - hinge_r]) square([0.01, hinge_a + hinge_r]);
            // 45 degree chamfer tangent to the knuckle, instead of a square corner
            translate([hinge_y + hinge_r * sqrt(2) - hinge_a, -0.01]) square(0.01);
        }
        pin_hole_2d();
    }
}

// Lid knuckle: drops from the lid wall past the joint, staying hinge_clr
// clear of the tank wall. Its top is a 45 degree gusset tangent to the round
// knuckle, which becomes the underside when the lid ring prints upside down.
module lid_knuckle_2d() {
    top = lid_gap + lid_cup_h;
    t   = [hinge_y, -hinge_a] + hinge_r * [1, 1] / sqrt(2);  // gusset tangent point
    zg  = t.y + t.x - (R - reach);                           // gusset height at the root

    difference() {
        union() {
            difference() {
                intersection() {
                    hull() {
                        translate([hinge_y, -hinge_a]) circle(r = hinge_r);
                        translate([R - reach, lid_gap]) square(0.01);
                        translate([R - reach, zg]) square(0.01);
                    }
                    translate([R - 2*reach, -50]) square([4*reach, 50 + top]);
                }
                // stay clear of the tank wall below the joint...
                translate([R - 2*reach, -50]) square([2*reach + hinge_clr, 50 + lid_gap]);
                // ...and keep the inner side below the pin round, or it
                // sweeps into the tank wall as the lid opens
                translate([R - 2*reach, -50]) square([hinge_y - R + 2*reach, 50 - hinge_a]);
            }
            translate([hinge_y, -hinge_a]) circle(r = hinge_r);
        }
        pin_hole_2d();
    }
}

// =============================================================================
// STAND
// =============================================================================

// Flared stand with three arches; its top (z = 0) carries the tank base.
module stand() {
    th     = 4.8 + 15 + leg_height;
    arch_w = 90;

    translate([0, 0, -th/2])
        difference() {
            union() {
                translate([0, 0, -15/2]) cylinder(h = th - 15, d1 = od + 40, d2 = od, center = true);
                cylinder(h = th, d = od, center = true);
            }
            translate([0, 0, -15/2 - 0.1])
                cylinder(h = th - 15 + 0.2, d1 = od + 40 - 20, d2 = od - 20, center = true);
            translate([0, 0, -2.4]) cylinder(h = th, d = od - 20, center = true);
            cylinder(h = 199, d = 73, center = true);

            translate([0, 0, -15 - arch_w/2])
                clock(r = arch_w/2, skip = 120)
                    rotate([0, 90, 90]) {
                        hull() holes(width = th, size = arch_w);
                        hull() holes(width = th*2 - 16, size = 16);
                    }
        }
}

// Sleeve over the seam between stand and tank base.
module stand_joiner() bushing(h = 30, o = od + 2*ws + 0.3, i = od + 0.3, center = true);

// =============================================================================
// Helpers (from ebox-ears-lid.scad)
// =============================================================================

module tube(h) bushing(h = h, o = INCH * 5, i = INCH * 4.5);

// Grid of holes, optionally tapered or countersunk.
module holes(width = 0.0001, depth = 0.0001, height = 100, size = 3.5, countersunk = 0,
             spin = 0, rotatehole = 0, fn = 60, taper = false, center = true) {
    rotate([0, 0, spin])
        for (x = [-width/2 : width : width/2], y = [-depth/2 : depth : depth/2])
            translate([x, y, 0]) {
                rotate([0, 0, rotatehole])
                    if (!taper) cylinder(h = height, d = size, center = center, $fn = fn);
                    else        cylinder(h = height, d2 = size, d1 = size - taper, center = center, $fn = fn);

                if (countersunk > 0 && taper)
                    translate([0, 0, -height/2])
                        cylinder(h = countersunk/2, d2 = size, d1 = size + countersunk, center = center, $fn = fn);

                if (countersunk > 0 && !taper)
                    for (s = [-1, 1])
                        translate([0, 0, s * height/2])
                            cylinder(h = countersunk, d = size + countersunk, center = center, $fn = fn);
            }
}

// Tube: outer d o, bore i, optional taper on both.
module bushing(h, o, i, taper = 0, ifn = 0, ofn = 0, center = false) {
    translate([0, 0, center ? -h/2 : 0])
        difference() {
            if (taper) cylinder(h = h, d1 = o + taper, d2 = o, $fn = ofn);
            else       cylinder(h = h, d = o, $fn = ofn);

            translate([0, 0, -0.01])
                if (taper) cylinder(h = h + 0.02, d1 = i + taper, d2 = i, $fn = ifn);
                else if (i) cylinder(h = h + 0.02, d = i, $fn = ifn);
        }
}

// Repeat children around a circle of radius r every `skip` degrees.
module clock(r, skip = 30, start = 0, end = 359, rot = false, zrot = true) {
    for (a = [start : abs(skip) : end + start])
        translate([sin(a) * r, cos(a) * r, 0])
            rotate([0, (rot && skip > 0) ? skip/2 : 0, zrot ? 180 - a : 0])
                children();
}

// Cylinder or cone with 45 degree chamfers: tc on the top edge, bc on the bottom.
module ccyl(h, r, r1, r2, d, d1, d2, tc = 0, bc = 0, center = true) {
    assert(is_undef(r)  || is_undef(d),  "Provide r or d, but not both.");
    assert(is_undef(r1) || is_undef(d1), "Provide r1 or d1, but not both.");
    assert(is_undef(r2) || is_undef(d2), "Provide r2 or d2, but not both.");
    assert(h > 0, "h must be greater than zero.");
    assert(tc <= h && bc <= h, "tc and bc must not exceed h.");

    base = !is_undef(d) ? d/2 : r;
    e1   = !is_undef(d1) ? d1/2 : !is_undef(r1) ? r1 : base;
    e2   = !is_undef(d2) ? d2/2 : !is_undef(r2) ? r2 : base;

    assert(!is_undef(e1) && !is_undef(e2), "Provide r or d when r1/d1 or r2/d2 is omitted.");
    assert(e1 > 0 && e2 > 0, "All resulting radii must be greater than zero.");
    assert(bc <= e1, "bc must not be greater than r1.");
    assert(tc <= e2, "tc must not be greater than r2.");

    translate(center ? [0, 0, -h/2] : [0, 0, 0])
        rotate_extrude()
            polygon([[e1 - bc, 0], [e1, bc], [e2, h - tc], [e2 - tc, h], [0, h], [0, 0]]);
}

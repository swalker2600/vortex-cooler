// =============================================================================
// 200 mm water block clamp: two water blocks with Peltiers between them
//
// Two holders, each with a 40 x 200 mm water block in a pocket, clamp a row
// of Peltiers between the blocks. Each pocket is p_gap deeper than its block,
// so the holder faces stay apart and leave an air gap between the hot and
// cold sides. The hose ports come out through slots in one end wall.
//
// M3 screws go down through 3.5 mm clearance holes in the top holder and
// self-tap into 2.8 mm holes in the bottom one. An M3 nut pocket under each
// bottom hole is the fallback if a thread strips.
//
// Pick what to render with `part`. "assembly" shows the stack with the
// blocks and Peltiers as ghosts; the parts render bottom down, pocket up,
// which prints with no supports.
// =============================================================================

/* [Part] */
part = "assembly"; // [assembly, top, bottom, both]
explode = 0;        // [0:5:60] assembly only: pull the stack apart to show the inside

/* [Water block] */
wb_width        = 41;    // pocket, block + clearance
wb_length       = 201;
wb_thickness    = 11;
wb_port_spacing = 27;    // hose ports, centre to centre
wb_port_d       = 13;

/* [Peltiers] */
peltiers    = 5;
peltier     = 40;
peltier_t   = 3.4;

/* [Holder] */
width      = 105;
ws         = 9.6;        // wall under and around the block
end_extra  = 10;         // extra length, split between the two ends
p_gap      = 1;          // pocket depth above the block: forces an air gap
                         // between the hot and cold plates

/* [Clamp screws] */
screw_span  = 92.5;      // across the holder, centre to centre
screw_pitch = 73;        // three groups along the holder
screw_rows  = [-25, 0, 25];
clear_d     = 3.5;       // top holder: M3 clearance
tap_d       = 2.8;       // bottom holder: M3 self-tapping
nut_af      = 5.7;       // M3 nut across flats, with clearance
nut_h       = 2.6;       // nut pocket depth

/* [Air gap under the block] */
air_pockets = 5;
air_size    = 35;
air_depth   = 2;

/* [Hidden] */
$fn = 64;

pocket_h = wb_thickness + p_gap;
length   = wb_length + 2*ws + end_extra;
holder_h = pocket_h + ws;
face_gap = peltier_t - 2*p_gap;              // between the two holder faces
stack_h  = 2*holder_h + face_gap;

echo(str("holder: ", width, " x ", length, " x ", holder_h, " mm"));
echo(str("faces ", face_gap, " mm apart; clamp stack ", stack_h,
         " mm; M3 screw to reach the nut: ", stack_h - nut_h + 2.4, " mm or longer"));

// =============================================================================
// Part selector
// =============================================================================

if      (part == "assembly") assembly();
else if (part == "top")      holder(top = true);
else if (part == "bottom")   holder(top = false);
else if (part == "both")     { translate([-(width/2 + 10), 0, 0]) holder(top = false);
                               translate([  width/2 + 10,  0, 0]) holder(top = true); }
else assert(false, str("unknown part: ", part));

module assembly() {
    e = explode;

    color("SteelBlue") {
        holder(top = false);
        translate([0, 0, stack_h + 2*e]) rotate([0, 180, 0]) holder(top = true);
    }

    // both blocks and the Peltiers between them: ghosts when closed,
    // solid when exploded so they can be seen
    if (e > 0) stack_contents(e);
    else       %stack_contents(0);
}

module stack_contents(e) {
    color("Silver") {
        translate([0, 0, ws]) water_block();
        translate([0, 0, stack_h - ws + 2*e]) mirror([0, 0, 1]) water_block();
    }
    color("Tan")
        for (i = [0 : peltiers - 1])
            translate([0, (i - (peltiers - 1)/2) * wb_length / peltiers, ws + wb_thickness + peltier_t/2 + e])
                cube([peltier, peltier, peltier_t], center = true);
}

// =============================================================================
// Holder (bottom on the bed, pocket up)
// =============================================================================

module holder(top) {
    translate([0, 0, ws])
        difference() {
            // body: ws below the pocket floor, top face flush with the pocket
            translate([0, 0, (pocket_h - ws)/2])
                cube([width, length, holder_h], center = true);

            // pocket for the block, open at the top
            translate([0, 0, pocket_h/2])
                cube([wb_width, wb_length, pocket_h + 0.001], center = true);

            // hose-port slots through the +Y end wall: centred on the block's
            // mid-thickness and running up out of the top face
            translate([0, wb_length/2 + ws/2, wb_thickness/2])
                for (x = [-1, 1] * wb_port_spacing/2)
                    translate([x, 0, 0])
                        hull()
                            for (z = [0, wb_thickness])
                                translate([0, 0, z]) rotate([90, 0, 0])
                                    cylinder(h = ws + 10.001, d = wb_port_d, center = true, $fn = 60);

            // clamp screws: clearance in the top holder; tapping holes and
            // nut pockets (on the bed side) in the bottom one
            screw_grid() {
                cylinder(h = 100, d = top ? clear_d : tap_d, center = true, $fn = 60);
                if (!top)
                    translate([0, 0, -ws - 0.01])
                        cylinder(h = nut_h + 0.01, d = nut_af / cos(30), $fn = 6);
            }

            // air pockets under the block
            for (i = [0 : air_pockets - 1])
                translate([0, (i - (air_pockets - 1)/2) * wb_length / air_pockets, (0.01 - air_depth)/2])
                    cube([air_size, air_size, air_depth + 0.01], center = true);
        }
}

module screw_grid()
    for (i = [-1 : 1], y = screw_rows, x = [-1, 1])
        translate([x * screw_span/2, i * screw_pitch + y, 0])
            children();

// The block, sitting on z = 0.
module water_block()
    translate([0, 0, wb_thickness/2])
        cube([wb_width - 1, wb_length - 1, wb_thickness], center = true);

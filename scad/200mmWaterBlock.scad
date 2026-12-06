// =============================================================================
// Holder for a 40 x 200 mm water block
//
// The block drops into a pocket from the top, with its hose ports coming out
// through slots in one end wall. Peltiers sit on the block, and heat sinks
// screw down over them into M3 tapping holes on the top face (three sets,
// one per heat sink). Shallow pockets under the block leave an air gap
// for insulation.
//
// Prints as rendered, bottom on the bed, with no supports.
// =============================================================================

/* [Water block] */
wb_width        = 41;    // pocket, block + clearance
wb_length       = 201;
wb_thickness    = 11;
wb_port_spacing = 27;    // hose ports, centre to centre
wb_port_d       = 13;

/* [Holder] */
width      = 105;
ws         = 9.6;        // wall under and around the block
end_extra  = 10;         // extra length, split between the two ends
p_gap      = 1;          // pocket depth above the block: forces an air gap
                         // between the hot and cold plates

/* [Heat sink mounting] */
hs_width     = 89.5;     // heat sink width; holes sit 1.5 mm outside it
hs_pitch     = 73;       // three heat sinks along the block
hs_hole_rows = [-25, 0, 25];
tap_d        = 2.8;      // M3 tapping hole

/* [Air gap under the block] */
air_pockets = 5;
air_size    = 35;
air_depth   = 2;

/* [Hidden] */
$fn = 64;

pocket_h = wb_thickness + p_gap;
length   = wb_length + 2*ws + end_extra;

// Bottom on the bed; the pocket floor is at z = ws.
translate([0, 0, ws]) {
    holder();
    %water_block();
}

// Built around the pocket floor at z = 0.
module holder() {
    difference() {
        // body: ws below the pocket floor, top face flush with the pocket
        translate([0, 0, (pocket_h - ws)/2])
            cube([width, length, pocket_h + ws], center = true);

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

        // M3 tapping holes for the heat sinks
        for (i = [-1 : 1], y = hs_hole_rows, x = [-1, 1])
            translate([x * (hs_width + 3)/2, i * hs_pitch + y, 0])
                cylinder(h = 100, d = tap_d, center = true, $fn = 60);

        // air pockets under the block
        for (i = [0 : air_pockets - 1])
            translate([0, (i - (air_pockets - 1)/2) * wb_length / air_pockets, (0.01 - air_depth)/2])
                cube([air_size, air_size, air_depth + 0.01], center = true);
    }
}

// Ghost of the block in its pocket.
module water_block()
    translate([0, 0, wb_thickness/2])
        cube([wb_width - 1, wb_length - 1, wb_thickness], center = true);

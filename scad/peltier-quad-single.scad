// =============================================================================
// Peltier frame for 40 mm water blocks, with screw-down compression
//
// A row (or grid) of Peltier modules, each sandwiched between two 40 mm water
// blocks, or a water block and a copper plate / heat sink. Each half of the
// frame is a threaded plate with a water-block plate on top. A threaded plug
// screws into each hole and presses its stack together.
//
//   FRAME BOTTOM : threaded plate with hex nut pockets + water-block plate
//   FRAME TOP    : threaded plate with round screw-head pockets + water-block plate
//   PLUG         : threaded compression plug, one per Peltier per side
//
// Pick what to render with `part` (Customizer dropdown or -D part="...").
// "assembly" shows the frame closed, with plugs in place. Every other choice
// renders in print orientation, sitting on z = 0.
//
// Needs BOSL2 for the threads.
// =============================================================================

include <BOSL2/std.scad>
include <BOSL2/threading.scad>

/* [Part] */
part = "frame_bottom"; // [assembly, layout, frame_bottom, frame_top, plug]

/* [Layout] */
num_cols    = 4;
num_rows    = 1;
cooler_size = 41;          // pocket for the 40 mm water block

// double ws for better insulation around cooler & waterblock
ws          = 9.6;    // border between pockets (24 lines of 0.4 mm)

/*
    the peliter is actually 3.4mm, but we want an air gap between the plates as one
    is hot side and the other is cold side.  I think this is one of the reasons why
    my 200mm waterblock assembly performed better.
 */
 
pThickness = 1;  // peliter is 3.4mm, but we are forcing a gap here

/* [Plates] */
block_h    = 11 + pThickness;   // water-block plate: block + half of the 3.4 mm Peltier
thread_h   = 10;           // threaded plate
screw_d    = 3.2;          // M3 through holes on the pocket corners
nut_d      = 5.6;          // M3 nut, across flats (bottom frame)
barb_w     = 15;           // slots for the water block's hose barbs
barb_pitch = 26;
barb_h     = 22;
wire_d     = 4.1;          // Peltier wire channel

/* [Thread] */
thread_d      = 40;
thread_pitch  = 2;
thread_starts = 1;
plug_h        = 8;
plug_clr      = 0.8;       // plug thread diameter is thread_d - plug_clr

/* [Hidden] */
$fn   = 90;
$slop = 0.075;

frame_w = num_cols * (cooler_size + ws);
frame_d = num_rows * (cooler_size + ws);

echo(str("frame: ", frame_w + ws, " x ", frame_d + ws, " mm, ", block_h + thread_h, " mm per half"));

// =============================================================================
// Part selector
// =============================================================================

if      (part == "assembly")     assembly();
else if (part == "layout")       layout();
else if (part == "frame_bottom") frame_bottom();
else if (part == "frame_top")    frame_top();
else if (part == "plug")         plug();
else assert(false, str("unknown part: ", part));

// Both halves closed around the coolers, plugs screwed in from outside.
// The top half is flipped about Y, as in the old inplace view, so the
// hose-barb slots of both halves line up.
module assembly() {
    frame_bottom();
    translate([0, 0, thread_h]) cooler_grid() rotate([180, 0, 0]) plug();

    translate([0, 0, 2 * (thread_h + block_h)]) rotate([0, 180, 0]) {
        frame_top();
        translate([0, 0, thread_h]) cooler_grid() rotate([180, 0, 0]) plug();
    }
}

// Every part side by side, as the old file laid them out.
module layout() {
    translate([ frame_w / 1.6, 0, 0]) frame_bottom();
    translate([-frame_w / 1.6, 0, 0]) frame_top();
    translate([0, frame_d * 1.5, 0]) plug();
}

// =============================================================================
// Frame
// =============================================================================

// Threaded plate on the bed, water-block plate on top of it.
module frame_bottom() frame_half(nut_pockets = true);
module frame_top()    frame_half(nut_pockets = false);

module frame_half(nut_pockets) {
    translate([0, 0, thread_h]) {
        threaded_plate(nut_pockets);
        water_block_plate();
    }
}

// z = 0 .. block_h: square pockets for the blocks, hose-barb slots, wire channel.
module water_block_plate() {
    translate([0, 0, block_h/2])
        difference() {
            plate(block_h);
            screw_holes(block_h);

            cooler_grid() {
                cube([cooler_size, cooler_size, 2*block_h + 20 + 0.001], center = true);

                translate([0, cooler_size/2, 0])
                    span(barb_pitch)
                        cube([barb_w, cooler_size, barb_h], center = true);
                translate([0, 0, block_h/2])
                   rotate([0, 90, 90]) holes(depth=40-wire_d,size=wire_d);
            }
        }
}

// z = -thread_h .. 0: a 40 mm internal thread under each pocket. The screw
// holes are hex nut pockets on the bottom frame, round head pockets on top.
module threaded_plate(nut_pockets) {
    translate([0, 0, -thread_h/2])
        difference() {
            plate(thread_h);
            screw_holes(thread_h, pocket_fn = nut_pockets ? 6 : 60);

            cooler_grid()
                threaded_rod(l = thread_h + 0.001, pitch = thread_pitch, d = thread_d,
                             starts = thread_starts, anchor = CENTER, end_len = 0.5, internal = true);
        }
}

module plate(h) cube([frame_w + ws, frame_d + ws, h], center = true);

// M3 holes on every pocket corner; pocket_fn adds a full-depth pocket
// (6 = hex nut, anything larger = round screw head).
module screw_holes(h, pocket_fn = 0) {
    grid(frame_w, frame_d, num_cols + 1, num_rows + 1) {
        cylinder(h = 99, d = screw_d, center = true);
        if (pocket_fn)
            cylinder(h = 2*h, d = nut_d / cos(180/6), $fn = pocket_fn, center = true);
    }
}

// Centre of each cooler.
module cooler_grid()
    grid(frame_w - cooler_size - ws, frame_d - cooler_size - ws, num_cols, num_rows)
        children();

// =============================================================================
// Plug
// =============================================================================

// Threaded plug: thread on the bed, two grip lugs on top. The face on the bed
// presses the stack; it has a ball dimple in the middle and two tapered slots.
module plug() {
    difference() {
        union() {
            threaded_rod(l = plug_h + 0.001, pitch = thread_pitch, d = thread_d - plug_clr,
                         starts = thread_starts, anchor = BOTTOM, end_len = 0.5,
                         internal = false, $fn = 360);

            // grip lugs
            translate([0, 0, plug_h])
                scale([1, 0.6, 1])
                    holes(width = thread_d - 18, height = 6, size = 10, taper = -5, center = false);
        }
        plug_slots(top = 3, bot = 1.5, gap = 2.5, h = plug_h + 0.1);
        sphere(d = 5);
    }
}

// Two square slots that widen outward as they go up through the plug.
module plug_slots(top, bot, gap, h) {
    for (side = [0, 1])
        rotate([0, 0, side * 180])
            translate([gap/2, 0, 0])
                hull() {
                    translate([(top - bot)/2, 0, h - 0.1]) cube([top, top, 0.2], center = true);
                    cube([bot, bot, 0.2], center = true);
                }
}

// =============================================================================
// Helpers (from ebox-ears-lid.scad)
// =============================================================================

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

// n copies of the children spread evenly across `width` along X.
module span(width, n = 2) {
    for (x = [-width/2 : width/(n-1) : width/2])
        translate([x, 0, 0]) children();
}

// cols x rows copies of the children, centred, spread across width x depth.
module grid(width, depth, cols, rows) {
    sx = (cols != 1) ? width / (cols - 1) : 0;
    sy = (rows != 1) ? depth / (rows - 1) : 0;
    translate([-(cols - 1) * sx / 2, -(rows - 1) * sy / 2, 0])
        for (row = [0 : rows - 1], col = [0 : cols - 1])
            translate([col * sx, row * sy, 0]) children();
}

// ============================================================================
// Waveshare ESP32-S3-Touch-LCD-1.28 — Magic 8-Ball Screw-Together Enclosure
// Pure native OpenSCAD (no external libraries required)
// ============================================================================

/* [Export / View Selection] */
// preview     = assembled halves (semi-transparent top)
// cutaway     = vertical cross-section through USB-C, threads, LiPo & weight
// print_plate = all parts laid flat in support-free print orientation
// top / bottom / retainer / weight_cap = individual parts for STL export
part = "bottom"; // [preview, cutaway, print_plate, top, bottom, retainer, weight_cap]

/* [Overall Sphere Sizing] */
sphere_d      = 88.0;   // Large orange diameter (~85-90 mm)
z_top         = 34.0;   // Top flat bezel height from sphere center
z_bot         = -35.0;  // Bottom flat base height from sphere center
wall_t        = 4.0;    // Main shell wall thickness

/* [Waveshare ESP32-S3-Touch-LCD-1.28 Fitment] */
display_view_d = 33.4;  // Active LCD is 32.4 mm; +1.0 mm shows outer glow ring
board_d        = 37.5;  // Official circular PCB/glass diameter (R = 18.75)
board_clear    = 0.6;   // Diametral print clearance (pocket = 38.1 mm)
bezel_lip_t    = 1.4;   // Front bezel thickness above glass face
board_stack_t  = 4.0;   // Glass front to bare PCB back (adjust with calipers)
usbc_z_offset  = 5.8;   // Distance from glass front to USB-C port centerline
usbc_slot_w    = 14.5;  // Outer USB-C plug boot width clearance
usbc_slot_h    = 9.6;   // Outer USB-C plug boot height clearance

/* [Screw Thread Tuning] */
thread_pitch   = 3.2;   // Coarse 45-deg FDM-friendly pitch
thread_depth   = 1.2;   // Radial thread height (crest-to-root)
thread_clear   = 0.38;  // Radial clearance (0.30 snug, 0.38 standard, 0.45 loose)
neck_r         = 35.5;  // Male thread minor radius (major = 36.7 mm)
neck_wall      = 3.0;   // Male neck wall thickness (inner bore = 65 mm)
neck_h         = 9.0;   // Height of male neck above equator seam

/* [Internal Weight Pocket] */
weight_d       = 42.0;  // Fits 1.5" washers, stacked coins, or steel BBs
weight_h       = 8.0;   // Pocket depth below LiPo bay floor
base_floor_t   = 3.0;   // Solid plastic thickness under weight pocket

/* [Mesh Resolution] */
$fn = 96;               // Use 64 for fast preview, 96 for final STL export

// ============================================================================
// DERIVED GEOMETRY
// ============================================================================
sphere_r     = sphere_d / 2;
inner_r      = sphere_r - wall_t;
pocket_r     = (board_d + board_clear) / 2;
z_glass_seat = z_top - bezel_lip_t;        // 32.6 mm
z_pcb_cap    = 26.0;                       // Ceiling of main LiPo cavity
z_usbc       = z_glass_seat - usbc_z_offset;
z_weight_bot = z_bot + base_floor_t;       // -32.0 mm
z_weight_top = z_weight_bot + weight_h;    // -24.0 mm

neck_inner_r = neck_r - neck_wall;         // 32.5 mm (65 mm LiPo opening)
thread_segs  = min($fn, 64);               // Smooth helix without slow CGAL lag
boss_r       = 23.5;                       // Retainer screw radius (clear of plugs)
boss_ang_1   = 150;                        // Rear-left clear zone
boss_ang_2   = -30;                        // Front-right clear zone

// ============================================================================
// SOLID RIGHT-HANDED HELICAL THREAD GENERATOR (45-DEG TRAPEZOIDAL PROFILE)
// Uses linear_extrude + twist on a polar profile -> 100% manifold in CGAL & Manifold
// ============================================================================
function thread_wave(u) =
    (u < 0.05)  ? 0 :
    (u < 0.425) ? (u - 0.05) / 0.375 :
    (u < 0.575) ? 1 :
    (u < 0.95)  ? (0.95 - u) / 0.375 :
                  0;

module threaded_cylinder(r_minor, depth, pitch, h, segs = 64) {
    turns = h / pitch;
    pts = [
        for (i = [0 : segs - 1])
            let(
                u   = i / segs,
                ang = u * 360,
                r   = r_minor + depth * thread_wave(u)
            )
            [r * cos(ang), r * sin(ang)]
    ];

    linear_extrude(
        height    = h,
        twist     = -360 * turns,  // Negative twist = standard right-handed thread
        slices    = max(16, round(turns * segs)),
        convexity = 10
    )
        polygon(points = pts);
}

// ============================================================================
// UTILITY SHAPES
// ============================================================================
module pill_tunnel_y(w, h, y_start, y_end) {
    r = h / 2;
    dx = max(0.01, (w - h) / 2);
    hull() {
        translate([-dx, y_start, 0]) rotate([90, 0, 0])
            cylinder(r = r, h = y_start - y_end, $fn = 32);
        translate([ dx, y_start, 0]) rotate([90, 0, 0])
            cylinder(r = r, h = y_start - y_end, $fn = 32);
    }
}

// ============================================================================
// PART 1: TOP HEMISPHERE (DISPLAY BEZEL, USB-C TUNNEL, FEMALE THREADS)
// ============================================================================
module top_shell() {
    female_r_minor = neck_r + thread_clear;

    difference() {
        // Outer upper hemisphere capped flat at z_top
        intersection() {
            sphere(r = sphere_r);
            translate([-sphere_r - 2, -sphere_r - 2, 0])
                cube([sphere_d + 4, sphere_d + 4, z_top]);
        }

        // 1. Main internal LiPo cavity (stops at z_pcb_cap so top cap stays solid)
        intersection() {
            sphere(r = inner_r);
            translate([-sphere_r, -sphere_r, 12.2])
                cube([sphere_d, sphere_d, z_pcb_cap - 12.2]);
        }

        // 2. Support-free transition cone from inner cavity to female thread bore
        translate([0, 0, 9.6])
            cylinder(r1 = female_r_minor, r2 = 38.6, h = 2.8);

        // 3. Female threaded bore (starts at z = -1.0 to match male thread phase)
        translate([0, 0, -1.0])
            threaded_cylinder(
                r_minor = female_r_minor,
                depth   = thread_depth,
                pitch   = thread_pitch,
                h       = neck_h + 1.8,   // 0.8 mm headspace above male neck
                segs    = thread_segs
            );

        // 4. Equator entry chamfer so the male neck engages smoothly
        translate([0, 0, -0.1])
            cylinder(r1 = female_r_minor + thread_depth + 0.3, r2 = female_r_minor, h = 1.4);

        // 5. Front display viewing window + subtle outer framing bevel
        translate([0, 0, z_glass_seat - 0.2])
            cylinder(d = display_view_d, h = bezel_lip_t + 0.5);
        translate([0, 0, z_top - 0.8])
            cylinder(d1 = display_view_d, d2 = display_view_d + 1.6, h = 0.85);

        // 6. Circular Waveshare glass/PCB seat pocket (loads from inside)
        translate([0, 0, z_pcb_cap - 0.5])
            cylinder(r = pocket_r, h = (z_glass_seat - z_pcb_cap) + 0.5);

        // 7. PCB chin tab relief (starts 1.8 mm behind front glass so bezel stays round)
        hull() {
            translate([-11.0, -19.5, z_pcb_cap - 0.5])
                cylinder(r = 2.2, h = (z_glass_seat - 1.8) - (z_pcb_cap - 0.5), $fn = 24);
            translate([ 11.0, -19.5, z_pcb_cap - 0.5])
                cylinder(r = 2.2, h = (z_glass_seat - 1.8) - (z_pcb_cap - 0.5), $fn = 24);
            translate([-12.8, -12.0, z_pcb_cap - 0.5])
                cylinder(r = 2.2, h = (z_glass_seat - 1.8) - (z_pcb_cap - 0.5), $fn = 24);
            translate([ 12.8, -12.0, z_pcb_cap - 0.5])
                cylinder(r = 2.2, h = (z_glass_seat - 1.8) - (z_pcb_cap - 0.5), $fn = 24);
        }

        // 8. Recessed USB-C charging port tunnel exiting -Y shoulder
        translate([0, 0, z_usbc])
            pill_tunnel_y(usbc_slot_w, usbc_slot_h, -17.5, -(sphere_r + 4));

        // 9. Internal MX1.25 BAT plug & wire routing relief on +X side of board
        translate([16.0, -5.5, z_pcb_cap - 0.5])
            cube([13.0, 12.0, (z_glass_seat - 2.2) - (z_pcb_cap - 0.5)]);

        // 10. Two M2 self-tapping pilot holes for optional retaining strap
        for (ang = [boss_ang_1, boss_ang_2]) {
            rotate([0, 0, ang])
                translate([boss_r, 0, z_pcb_cap - 0.5])
                    cylinder(d = 1.8, h = 6.0, $fn = 20);
        }
    }
}

// ============================================================================
// PART 2: BOTTOM HEMISPHERE (FLAT BASE, WEIGHT POCKET, LIPO BAY, MALE THREADS)
// ============================================================================
module bottom_shell() {
    difference() {
        union() {
            // Outer lower hemisphere with flat base at z_bot
            intersection() {
                sphere(r = sphere_r);
                translate([-sphere_r - 2, -sphere_r - 2, z_bot])
                    cube([sphere_d + 4, sphere_d + 4, -z_bot]);
            }

            // Solid male threaded neck with clean 45-deg top lead-in bevel
            intersection() {
                translate([0, 0, -1.0])
                    threaded_cylinder(
                        r_minor = neck_r,
                        depth   = thread_depth,
                        pitch   = thread_pitch,
                        h       = neck_h + 1.0,
                        segs    = thread_segs
                    );
                rotate_extrude($fn = thread_segs)
                    polygon([
                        [0, -1.2],
                        [neck_r + thread_depth + 0.5, -1.2],
                        [neck_r + thread_depth + 0.5, neck_h - 2.0],
                        [neck_r - 0.5, neck_h + 0.05],
                        [0, neck_h + 0.05]
                    ]);
            }
        }

        // 1. Main upper LiPo bay through threaded neck
        translate([0, 0, z_weight_top - 0.2])
            cylinder(r = neck_inner_r, h = neck_h - z_weight_top + 2.5);

        // 2. Spherical lower LiPo bay with support-free 45-deg inner ceiling cone
        intersection() {
            sphere(r = inner_r);
            rotate_extrude($fn = $fn)
                polygon([
                    [0, z_weight_top],
                    [inner_r + 1.0, z_weight_top],
                    [inner_r + 1.0, -7.0],
                    [neck_inner_r - 0.1, 0.2],
                    [0, 0.2]
                ]);
        }

        // 3. Recessed bottom weight pocket + 1.8 mm cap seating rim
        translate([0, 0, z_weight_bot])
            cylinder(d = weight_d, h = weight_h + 0.5);
        translate([0, 0, z_weight_top - 1.8])
            cylinder(d = weight_d + 3.2, h = 2.0);
    }
}

// ============================================================================
// OPTIONAL PART 3: PCB RETAINING STRAP (M2x6 SCREWS, BRIDGES CLEAR OF CHIPS)
// ============================================================================
module retainer_strap() {
    pad_h   = max(0.6, (z_glass_seat - board_stack_t) - z_pcb_cap);
    strap_t = 2.2;
    strap_w = 7.0;

    difference() {
        union() {
            hull() {
                translate([-boss_r, 0, 0]) cylinder(d = strap_w, h = strap_t, $fn = 24);
                translate([ boss_r, 0, 0]) cylinder(d = strap_w, h = strap_t, $fn = 24);
            }
            // Two rim-contact pads at r = 17.5 mm (clear of center FPC & ICs)
            translate([-17.5, 0, strap_t])
                cylinder(d = 4.6, h = pad_h, $fn = 20);
            translate([ 17.5, 0, strap_t])
                cylinder(d = 4.6, h = pad_h, $fn = 20);
        }
        // M2 clearance holes
        translate([-boss_r, 0, -0.5]) cylinder(d = 2.4, h = strap_t + 1.0, $fn = 20);
        translate([ boss_r, 0, -0.5]) cylinder(d = 2.4, h = strap_t + 1.0, $fn = 20);
    }
}

// ============================================================================
// OPTIONAL PART 4: WEIGHT ISOLATOR CAP (SEPARATES METAL WEIGHT FROM LIPO)
// ============================================================================
module weight_cap() {
    difference() {
        cylinder(d = weight_d + 2.6, h = 1.6);
        // Finger notch for easy removal
        translate([weight_d / 2 - 1.5, 0, -0.5])
            cylinder(d = 6.0, h = 3.0, $fn = 20);
    }
}

// ============================================================================
// RENDER ROUTER
// ============================================================================
if (part == "top") {
    // Oriented upside-down on flat bezel for support-free printing
    translate([0, 0, z_top]) rotate([180, 0, 0]) top_shell();

} else if (part == "bottom") {
    // Oriented upright on flat base for support-free printing
    translate([0, 0, -z_bot]) bottom_shell();

} else if (part == "retainer") {
    retainer_strap();

} else if (part == "weight_cap") {
    weight_cap();

} else if (part == "print_plate") {
    translate([-48, 0, z_top])  rotate([180, 0, 0]) top_shell();
    translate([ 48, 0, -z_bot]) bottom_shell();
    translate([-48, -56, 0])    retainer_strap();
    translate([ 48, -58, 0])    weight_cap();

} else if (part == "cutaway") {
    // Slice open along X = 0 to inspect USB-C tunnel, interlocking threads, LiPo & weight bay
    difference() {
        union() {
            color("DimGray")     bottom_shell();
            color("SteelBlue")   top_shell();
            color("Orange")
                translate([0, 0, z_pcb_cap])
                rotate([0, 0, boss_ang_2])
                rotate([180, 0, 0])
                retainer_strap();
            color("DarkKhaki")
                translate([0, 0, z_weight_top - 1.6])
                weight_cap();
        }
        translate([0, -60, -60]) cube([60, 120, 120]);
    }

} else {
    // Assembled preview
    color("DimGray") bottom_shell();
    color("LightSlateGray", 0.65) top_shell();
}
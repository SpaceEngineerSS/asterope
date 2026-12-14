// Open tracker kit: sun baffle.
//
// [NOT HARDWARE-VERIFIED] Nothing in this file has been printed, fitted to a
// lens or put in front of a light source. The geometry below is checked by
// check-baffle.mjs, which traces rays through the same section; that is a
// check of the arithmetic, not of a baffle.
//
// Section through the axis. z runs from the front lens element (z = 0)
// towards the sky; the front opening is at z = L.
//
//   a      radius of the clear front element
//   theta  half of the field of view across the sensor diagonal
//   eps    exclusion angle
//   r(z)   = a + clearance + z tan(theta), the cone every vane edge sits on,
//            so no vane cuts into the field corner
//   Re     = r(L), the front opening
//   Rw     = Re + vane_depth, the inner wall
//
// Length. A ray at eps through one edge of the front opening must land
// outside the far edge of the lens:
//
//   L = (2a + clearance) / (tan(eps) - tan(theta))
//
// Vanes, from the front opening backwards, each from two rays.
//
//   Light ray. The steepest ray that can pass under the edge of a vane at z
//   comes from the opposite edge of the front opening. Behind the vane it
//   leaves a stretch of wall dark:
//
//     shadow(z) = (Rw - r(z)) (L - z) / (r(z) + Re)
//
//   so in the cell behind that vane the wall can be lit only below
//   zl = z - shadow(z).
//
//   Sight ray. The next vane, at zb, hides the wall in front of it from every
//   point of the lens up to the line from the opposite lens edge over its own
//   edge, which meets the wall at zb (Rw + a) / (r(zb) + a).
//
//   Setting the two equal puts the lit wall exactly out of sight:
//
//     zb = zl (2a + clearance) / (Rw + a - zl tan(theta))
//
//   The chain ends at the first vane whose shadow reaches the lens plane.
//
// What this does not cover: light scattered by the vane edges themselves,
// two or more bounces, rays that are not in a plane through the axis, a
// source closer to the boresight than eps, and the reflectance of whatever
// the print is finished with.
//
// Printing. The baffle is a stack of plain rings, one per vane, dropped
// into a sleeve from the back and closed by the base that holds the lens.
// Each ring prints flat on its vane with the bevel upwards, the sleeve prints
// on its front lip and the base on its inner face, so nothing needs support.
// part = "plate" lays the parts out that way. The inside of each ring can be
// painted or flocked before it goes in; the base is glued or pinned.
//
//   ring_wall_mm  1.2 is three lines of a 0.4 mm nozzle.
//   sleeve_mm     1.6 is four. The sleeve is what keeps side light out of
//                 the joints between rings.
//   fit_mm        radial play between rings and sleeve and around the lens
//                 barrel. 0.2 suits a printer that holds +-0.1 mm; if the
//                 first ring is tight, raise it.
//   edge_mm       the land left on a vane edge, two 0.2 mm layers. A printed
//                 edge is not a knife edge and will scatter.
//   clearance_mm  added to every vane opening so that print error or a
//                 tilted mount does not vignette the corner.
//
// Ring heights add up, and so do their errors: measure the stack before
// fixing the base. Black filament is not always opaque in the near infrared
// and the sensors in this kit see it. Wall opacity has not been measured.

fov_deg = 22.2;        // full field of view across the sensor diagonal
aperture_mm = 16;      // clear diameter of the front lens element: measure it
exclusion_deg = 35;    // a source at this angle from the boresight, or beyond

lens_barrel_mm = 30;   // outside diameter of the lens front: measure it
vane_depth_mm = 6;     // wall radius minus front opening radius
clearance_mm = 1.0;
ring_wall_mm = 1.2;
sleeve_mm = 1.6;
lip_mm = 1.2;
vane_mm = 1.2;
edge_mm = 0.4;
fit_mm = 0.2;
base_mm = 4;
collar_mm = 8;
collar_wall_mm = 3;
screw_mm = 2.8;        // M3 cuts its own thread
max_vanes = 24;

part = "assembly";     // "assembly", "section" or "plate"

$fn = 120;

assert(fov_deg > 0 && fov_deg < 120, "fov_deg out of range");
assert(exclusion_deg > fov_deg / 2 && exclusion_deg < 90,
       "exclusion_deg must lie between half the field of view and 90");
assert(aperture_mm > 0 && lens_barrel_mm >= aperture_mm,
       "lens_barrel_mm must not be smaller than aperture_mm");

a = aperture_mm / 2;
tt = tan(fov_deg / 2);
L = (2 * a + clearance_mm) / (tan(exclusion_deg) - tt);

function vane_r(z) = a + clearance_mm + z * tt;

Re = vane_r(L);
Rw = Re + vane_depth_mm;
Ro = Rw + ring_wall_mm;
Rs = Ro + fit_mm;
Rso = Rs + sleeve_mm;
bore = lens_barrel_mm / 2 + fit_mm;
min_ring = vane_mm + 0.8;

assert(bore + collar_wall_mm <= Ro, "lens barrel is wider than the baffle");

function shadow(z) = (Rw - vane_r(z)) * (L - z) / (vane_r(z) + Re);
function lit_below(z) = z - shadow(z);
function hidden_below(z) = z * (Rw + a) / (vane_r(z) + a);
function needed(zl) = zl * (2 * a + clearance_mm) / (Rw + a - zl * tt);
function next_vane(z) = max(needed(lit_below(z)), min_ring);

function vanes(z, acc = []) =
    (lit_below(z) <= 0 || len(acc) + 1 >= max_vanes || next_vane(z) > z - min_ring)
        ? concat(acc, [z])
        : vanes(next_vane(z), concat(acc, [z]));

zs = vanes(L);
n = len(zs);
last = zs[n - 1];
residual = max(0, lit_below(last));

echo(str("length_mm=", L, " front_opening_mm=", 2 * Re, " inner_mm=", 2 * Rw,
         " outer_mm=", 2 * Rso));
echo(str("vanes=", n, " z_mm=", zs));
echo(str("vane_opening_mm=", [for (z = zs) 2 * vane_r(z)]));
if (residual > 0)
    echo(str("WARNING: ", residual,
             " mm of wall above the lens plane is lit and in sight; raise vane_depth_mm"));
for (i = [0 : n - 2])
    if (n > 1 && zs[i] - zs[i + 1] < min_ring)
        echo(str("WARNING: rings ", i, " and ", i + 1, " are closer than ", min_ring, " mm"));

module ring(i) {
    top = zs[i];
    bot = i + 1 < n ? zs[i + 1] : 0;
    r = vane_r(top);
    rotate_extrude() union() {
        polygon([[Rw, bot], [Ro, bot], [Ro, top], [Rw, top]]);
        polygon([[r, top], [Rw + 0.01, top], [Rw + 0.01, top - vane_mm],
                 [r + vane_mm - edge_mm, top - vane_mm], [r, top - edge_mm]]);
    }
}

module sleeve() {
    rotate_extrude()
        polygon([[Rs, -base_mm], [Rso, -base_mm], [Rso, L + lip_mm],
                 [Rw, L + lip_mm], [Rw, L], [Rs, L]]);
}

module base() {
    difference() {
        rotate_extrude() union() {
            polygon([[bore, -base_mm], [Ro, -base_mm], [Ro, 0], [bore, 0]]);
            polygon([[bore, -base_mm - collar_mm], [bore + collar_wall_mm, -base_mm - collar_mm],
                     [bore + collar_wall_mm, -base_mm + 0.01], [bore, -base_mm + 0.01]]);
        }
        for (k = [0 : 2])
            rotate([0, 0, 120 * k])
                translate([bore - 1, 0, -base_mm - collar_mm / 2])
                    rotate([0, 90, 0])
                        cylinder(d = screw_mm, h = collar_wall_mm + 2, $fn = 24);
    }
}

module assembly() {
    base();
    sleeve();
    for (i = [0 : n - 1]) ring(i);
}

if (part == "assembly") {
    assembly();
} else if (part == "section") {
    difference() {
        assembly();
        translate([-500, -1000, -500]) cube(1000);
    }
} else if (part == "plate") {
    pitch = 2 * Rso + 6;
    for (i = [0 : n - 1])
        translate([i * pitch, 0, zs[i]]) rotate([180, 0, 0]) ring(i);
    translate([n * pitch, 0, 0]) rotate([180, 0, 0]) base();
    translate([(n + 1) * pitch, 0, L + lip_mm]) rotate([180, 0, 0]) sleeve();
} else {
    assert(false, "part must be assembly, section or plate");
}

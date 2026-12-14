# Open tracker kit

**[NOT HARDWARE-VERIFIED]** Nothing described in this folder has been bought,
printed, assembled or pointed at the sky. These are documents and one CAD
file: a starting point for someone who wants to put Asterope behind a real
lens, written before anyone has.

| File | What it is |
|---|---|
| [bom.md](bom.md) | Two parts lists with prices seen on 2026-12-15 and where they were seen |
| [optical-budget.md](optical-budget.md) | What `asterope design` predicts for each camera and lens, with the commands |
| [baffle.scad](baffle.scad) | Parametric sun baffle for OpenSCAD: `fov_deg`, `aperture_mm`, `exclusion_deg` |
| [check-baffle.mjs](check-baffle.mjs) | Ray check of the baffle's section for a set of parameters |
| [live-daemon-spec.md](live-daemon-spec.md) | Draft of a program that captures, solves and sends attitude; not written |

## The idea

A small global-shutter camera, a fixed lens, a single-board computer and a
printed baffle. The computer takes raw frames, runs the solver that is in
this repository, and sends a quaternion. Two sizes:

- **Small**: OV9281 board camera, 16 mm M12 lens, Raspberry Pi Zero 2 W.
- **Larger**: IMX296 global shutter camera, 16 mm C-mount lens, Raspberry
  Pi 4 or 5.

Neither reaches the "about 80 dollars" this kit was first sketched at; the
sums are in [bom.md](bom.md).

## The baffle

`baffle.scad` takes three numbers.

| Parameter | Meaning |
|---|---|
| `fov_deg` | Full field of view across the sensor diagonal |
| `aperture_mm` | Clear diameter of the front lens element. Measure it: it is larger than the entrance pupil the optical budget uses |
| `exclusion_deg` | Angle from the boresight at and beyond which a source must not light the lens |

From these it derives the length, so that no ray at the exclusion angle
reaches the lens directly, and then places each vane from two rays in the
section through the axis: the steepest ray of light that can pass under the
vane in front, and the line of sight from the far edge of the lens over the
vane behind. The lit part of the wall between two vanes ends where the part
the lens can see begins. Every vane edge sits on the cone of the diagonal
field plus `clearance_mm`, so none cuts into a corner. The derivation is at
the top of the file.

The vanes are therefore not evenly spaced, and their number follows from
the parameters:

| `fov_deg` | `aperture_mm` | `exclusion_deg` | Length, mm | Outside, mm | Vanes at z, mm |
|---|---|---|---|---|---|
| 22.2 | 16 | 35 | 33.7 | 49.2 | 33.7, 24.9, 15.3, 5.4 |
| 14.3 | 22 | 30 | 50.9 | 54.8 | 50.9, 40.4, 28.7, 16.3, 3.5 |
| 16.1 | 10 | 45 | 12.8 | 33.6 | 12.8, 8.3, 3.9 |

The third row also sets `lens_barrel_mm=14`. The aperture values are
placeholders: no lens was measured.

### How it was checked

- OpenSCAD 2021.01 (the official Windows build) compiled the file to STL
  for the three rows above with `part="plate"`, and the first row also as
  an assembly, without an error or a warning.

  ```
  openscad -o baffle.stl -D fov_deg=22.2 -D aperture_mm=16 -D exclusion_deg=35 -D 'part="plate"' baffle.scad
  ```

- `check-baffle.mjs` places the vanes by the same rule and then follows two
  million rays, from the exclusion angle to 89.9 degrees, through the front
  opening of the section. For the three rows, and for four further sets
  from a 10 degree to a 60 degree field, no ray reached the lens and none
  landed on wall that any point of the lens can see.

  ```
  node check-baffle.mjs 22.2 16 35
  ```

That is a check that the file does what its derivation says. It is not a
stray-light measurement, and it leaves out what the derivation leaves out:
scatter from the printed vane edges, two or more bounces, rays outside a
plane through the axis, sources inside the exclusion angle, and the paint.
When the parameters leave a strip of wall both lit and in sight, the file
prints a warning with its height and the check exits with an error.

### Printing

The baffle is a stack of rings, one per vane, in a sleeve, closed by a base
with a collar for the lens. `part="plate"` lays the parts out as they print,
without support. Wall thicknesses, the fit between parts and the land on the
vane edges are parameters, with notes in the file. None of it has been
through a slicer or a printer.

## What is not known

- Whether either camera reaches the predicted limiting magnitude. The
  budget assumes a quantum efficiency, a lens transmission and a noise
  level; none was measured, and the official IMX296 camera has a colour
  sensor, which the budget does not model.
- How fast the solver runs on either computer. No timing was taken on a
  Raspberry Pi.
- Whether a printed, painted baffle of this shape keeps the Sun or the Moon
  out at the exclusion angle.
- Focus at infinity, lens distortion, hot pixels and thermal behaviour of
  the parts listed.

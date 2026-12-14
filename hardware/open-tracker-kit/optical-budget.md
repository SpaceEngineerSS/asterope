# Optical budget

**[NOT HARDWARE-VERIFIED]** Every number in the tables is the output of
`asterope design` at the commit that added this file. It is a closed-form
prediction from assumed properties of parts nobody here has measured.

## What the command assumes

`asterope design` takes the focal length, the entrance pupil diameter, the
pixel pitch, the frame size, the exposure and a rotation rate. The rest is
fixed in the command:

| Quantity | Value |
|---|---|
| Lens transmission | 0.8 |
| Mean quantum efficiency | 0.5 |
| Passband | 300 nm |
| PSF sigma | 1.2 px |
| Read noise | 5 e- RMS |
| Dark current | 10 e-/px/s |
| Sky background | 20 e-/px/s |
| Detection threshold | 5 sigma on the peak pixel |
| Catalog | built-in Hipparcos to V 6.5 |

A real sensor or lens that differs from these moves the result, and the
command has no option for them. The entrance pupil is the focal length
divided by the f-number on the lens, taken wide open.

## Commands

IMX296, 3.45 um, 1456 x 1088:

```
asterope design --focal 16 --aperture 11.43 --pixel 3.45 --width 1456 --height 1088 --exposure 0.1
asterope design --focal 25 --aperture 17.86 --pixel 3.45 --width 1456 --height 1088 --exposure 0.1
```

OV9281, 3.0 um, 1280 x 800:

```
asterope design --focal 16 --aperture 8.0 --pixel 3.0 --width 1280 --height 800 --exposure 0.1
asterope design --focal 25 --aperture 10.42 --pixel 3.0 --width 1280 --height 800 --exposure 0.1
asterope design --focal 25 --aperture 14.71 --pixel 3.0 --width 1280 --height 800 --exposure 0.1
```

The same two 16 mm cameras turning at one degree per second:

```
asterope design --focal 16 --aperture 11.43 --pixel 3.45 --width 1456 --height 1088 --exposure 0.1 --rate 1
asterope design --focal 16 --aperture 8.0 --pixel 3.0 --width 1280 --height 800 --exposure 0.1 --rate 1
```

## Results, camera at rest, 0.1 s

| Sensor | Lens | Pupil, mm | Field, deg | Limiting V | Stars per field | Sky with 5 or more | Cross, arcsec | Roll, arcsec | Streak limit, deg/s |
|---|---|---|---|---|---|---|---|---|---|
| IMX296 | 16 mm f/1.4 | 11.43 | 17.842 | 6.92 | 51.01 | 1.0000 | 0.460 | 2.35 | 1.177 |
| IMX296 | 25 mm f/1.4 | 17.86 | 11.474 | 7.89 | 21.13 | 1.0000 | 0.287 | 2.28 | 0.753 |
| OV9281 | 16 mm f/2.0 | 8.0 | 13.686 | 6.15 | 16.60 | 0.9962 | 0.869 | 6.11 | 1.024 |
| OV9281 | 25 mm f/2.4 | 10.42 | 8.783 | 6.72 | 10.37 | 0.9341 | 0.630 | 6.91 | 0.655 |
| OV9281 | 25 mm f/1.7 | 14.71 | 8.783 | 7.47 | 10.37 | 0.9341 | 0.434 | 4.76 | 0.655 |

The columns are the fields of the JSON the command prints: `fov_deg` (the
field along the long side of the frame), `limiting_magnitude` (where half
of the stars are detected), `stars_per_field`, `solvable` (the fraction of
the sky where the field holds at least five detectable catalog stars),
`cross_arcsec` and `roll_arcsec` (median error across and about the
boresight) and `streak_deg_s` (the rate at which stars are rejected as
streaks).

## Results, turning at 1 deg/s, 0.1 s

| Sensor | Lens | Limiting V | Stars per field | Sky with 5 or more | Cross, arcsec | Roll, arcsec |
|---|---|---|---|---|---|---|
| IMX296 | 16 mm f/1.4 | 5.85 | 24.33 | 1.0000 | 0.485 | 2.47 |
| OV9281 | 16 mm f/2.0 | 4.92 | 4.18 | 0.3538 | 0.955 | 6.72 |

## Reading the numbers

- Star counts stop at the catalog. Where the limiting magnitude is past
  V 6.5 the count is that of the built-in catalog and not of the camera:
  the two 25 mm lenses on the OV9281 differ by 0.75 magnitude and show the
  same 10.37 stars. A narrow lens needs the deeper catalog
  (`data/hip80.astc`) and the command does not take one.
- The OV9281 with a 16 mm f/2.0 lens is the weakest of the five that still
  covers the sky at rest (99.6 % with five stars), and it does not survive
  motion: at one degree per second 35 % of the sky has five stars. The
  small kit is a tracker for a mount that holds still.
- The IMX296 rows assume a monochrome sensor. The Raspberry Pi Global
  Shutter Camera carries the colour IMX296; its filter array passes less
  light to each pixel and its limiting magnitude will be brighter than the
  table says. By how much was not calculated or measured.
- The f/1.4 pupils are those of the lenses wide open. A lens of this price
  at f/1.4 may not hold a 1.2 pixel PSF to the corner; stopped down, the
  pupil and the limiting magnitude fall.

## Field across the diagonal, for the baffle

`baffle.scad` wants the field across the sensor diagonal, which the command
does not print. From the pixel pitch p, the frame w x h and the focal
length f it is `2 atan(p sqrt(w^2 + h^2) / 2f)`:

| Sensor | Diagonal, mm | 16 mm | 25 mm |
|---|---|---|---|
| IMX296 | 6.271 | 22.17 deg | 14.30 deg |
| OV9281 | 4.528 | 16.11 deg | 10.35 deg |

This assumes a lens without distortion.

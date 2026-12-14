# Putting Asterope in flight software

This guide is for someone who has a camera, or is choosing one, and wants an
attitude quaternion out of its frames. It states what the library needs,
what it returns, what it costs, and what has not been verified. Read the
last section before relying on any of it.

## What goes in and what comes out

```
16-bit frame  ->  StarTracker::update(frame, dt)  ->  Fix
                                                       event      Acquired | Tracked | Coasting | Lost
                                                       solution   quaternion, RA/Dec/roll, matched stars,
                                                                  residual, 1-sigma, chance probability
                                                       body_rate  rad/s about the sensor axes
```

- **Frame**: `width * height` values of `u16`, row-major, top row first.
  Any bit depth up to 16; set `SolverConfig::detect.saturation` to the
  largest value the sensor delivers.
- **`dt`**: seconds since the previous frame. Only the tracker uses it.
- **Quaternion**: ICRS to sensor, scalar last, scalar part non-negative.
  `b = A(q) r` takes a catalog direction `r` to the sensor frame, where +Z
  is the boresight, +X is image right and +Y is image down. All conventions
  are in `docs/conventions.md`.

A frame without a solution is a normal outcome (`solution` is `None`), not
an error. Errors are reserved for bad input: a frame of the wrong size, a
damaged catalog or index.

## Three steps

### 1. Describe the camera

A `Camera` is a pinhole with Brown-Conrady distortion: focal length in
pixels, principal point, `k1 k2 k3 p1 p2`. `Camera::from_fov(width, height,
fov_x)` is enough to start. A lens wider than about 70 degrees is better
described as equidistant (`Camera::from_fov_equidistant`); `asterope solve`
without a field of view tries both and reports which one fits. For a real lens, take a handful of frames of
different parts of the sky and run

```
asterope calibrate frames/ --fov 14 --out camera.toml
```

which solves each frame with the approximate field of view, fits focal
length, principal point and `k1` to all matched stars, and prints the
uncertainty of each. Add `--k2` and `--tangential` for wide lenses. On a
narrow field the principal point is weakly determined; the printed sigma
says how weakly.

### 2. Build the index on the ground

```
asterope build-index --builtin hip65 camera.asti \
    --fov 14 --width 1024 --height 1024 \
    --stars-per-field 16 --max-angle 9.85 \
    --catalog-out camera.astc
```

writes the pair index (`docs/index-format.md`) and the catalog cut to match
it. `data/flight-14deg.asti` and `.astc` are exactly this command's output for
the reference camera. Smaller indexes lose success rate in a known way:

| Stars per field | Largest separation | Index | Success at 14 degrees |
|---|---|---|---|
| 25 | frame diagonal | 4.2 MB | 100.00 % |
| 16 | half the diagonal | 558 kB | 99.62 % |
| 12 | 0.6 of the diagonal | 447 kB | 98.52 % |
| 8 | 0.6 of the diagonal | 223 kB | 87.07 % |

(10 000 simulated trials each, no false positive in any; the full table is
in `docs/validation.md`, section 6.) Run `asterope validate --fov <yours>
--profiles 2000` to get the same table for your camera.

### 3. Link it

**Rust.** `asterope-core` is `#![no_std]` with `alloc` and depends only on
`libm`. Default features contain no simulator and no validation code.

```rust
use asterope_core::camera::Camera;
use asterope_core::flight::StarTracker;

static CATALOG: &[u8] = include_bytes!("camera.astc");
static INDEX: &[u8] = include_bytes!("camera.asti");

let camera = Camera::from_fov(1024, 1024, 14f64.to_radians())?;
let mut tracker = StarTracker::from_bytes(camera, CATALOG, INDEX)?;
loop {
    let fix = tracker.update(frame, dt)?;
    if let Some(q) = fix.attitude() {
        // q.x, q.y, q.z, q.w
    }
}
```

`examples/embedded` is this, as a bare-metal image with a frame arena for a
heap.

**Rust, without an allocator.** With `default-features = false` the crate
needs no allocator at all. The catalog is then read in place like the
index, and a frame is solved in memory you lend once:

```rust
use asterope_core::flight::StarTracker;
use asterope_core::scratch::{Scratch, ScratchParts};

let mut tracker = StarTracker::in_place(camera, CATALOG, INDEX)?;
let limits = tracker.limits();
let layout = tracker.scratch_layout(&limits); // elements of each type
let mut scratch = Scratch::from_parts(
    ScratchParts { /* one slice for each type, as long as `layout` says */ },
    camera.width,
    camera.height,
    &tracker.solver().detect,
    &limits,
)?;
loop {
    let fix = tracker.update_in(frame, dt, &mut scratch)?;
    if let Some(q) = fix.attitude() {
        // the matched stars are scratch.matches()
    }
}
```

The bits are those of `update`. A frame that needs more than was lent is
refused with `OutOfScratch`; nothing is asked of an allocator, at start or
later. With an allocator, `ScratchMemory::new(&layout)` sets the slices
aside once, and `Scratch::growing()` is working memory that stops asking
after the first few frames.

**C and C++.** `cargo build --release -p asterope-ffi` produces a static and
a shared library; the header is `crates/asterope-ffi/include/asterope.h`.

```c
AsteropeCamera camera = {0};
camera.width = 1024; camera.height = 1024; camera.fov_x_deg = 14.0;

AsteropeTracker *tracker;
if (asterope_tracker_new(&camera, catalog, catalog_len, index, index_len, &tracker) != ASTEROPE_STATUS_OK) { /* ... */ }

AsteropeFix fix;
asterope_tracker_update(tracker, pixels, 1024 * 1024, dt, &fix);
if (fix.solved) { /* fix.q[0..3], fix.ra_deg, fix.dec_deg, fix.roll_deg */ }
```

The catalog bytes may be released after `asterope_tracker_new`; the index
bytes must stay valid, and unchanged, until `asterope_tracker_free`. A
tracker must not be used from two threads at once.
`crates/asterope-ffi/examples/solve.c` is a complete program.

**C on bare metal.** `asterope_tracker_new` needs an allocator and
therefore an operating system. Firmware uses `asterope_tracker_init`
instead, which builds the tracker in a buffer of yours and reads both
tables where they are:

```c
#define ASTEROPE_BARE_METAL
#include "asterope.h"

static uint64_t arena[1536 * 1024 / 8];   /* asterope_tracker_size says how much */

AsteropeTracker *tracker;
asterope_tracker_init(arena, sizeof arena, &camera, catalog, catalog_len, index, index_len, &tracker);
asterope_tracker_update(tracker, pixels, 1024 * 1024, dt, &fix);
```

Build the library for the target with

```
cargo build --release -p asterope-ffi --no-default-features \
    --features bare-metal,panic-halt --target thumbv7em-none-eabihf
```

It is then `no_std`, contains no allocator, and brings a panic handler that
halts (leave `panic-halt` out if your firmware has one). Both tables must
stay valid and unchanged for as long as the tracker is used, and there is
nothing to free. Every other function of the header works on a tracker
made either way. `examples/bare-metal-c` is a complete firmware image for a
Cortex-M7, run under QEMU in the tests; it has run on no hardware.

## What it costs

Measured for the shipped index and catalog (`docs/validation.md`,
section 7):

| | 1024 x 1024 frame, on the heap | in lent memory |
|---|---|---|
| Code, Cortex-M7, size-optimized | 72 kB | 72 kB |
| Index and catalog in read-only storage | 558 kB + 142 kB | 558 kB + 142 kB |
| Catalog decoded on the heap, once | 426 kB | none: read in place |
| Working memory per frame | 670 kB at the peak (detection); 54 kB (identification); 23 kB (tracking step) | 1 366 kB, lent once |
| Allocations per frame | about 20 | none |
| Stack, on an emulated Cortex-M7 | 14.2 kB | 10.5 kB |
| Frame buffer (yours) | 2 097 kB | 2 097 kB |

The stack was 11.0 and 8.9 kB before a solved attitude carried its whole
covariance and a detection the extent of its trail; a tracker with one
head pays the difference as well.

The lent memory is larger than the heap's peak because it is sized for the
worst frame the settings allow and not for a frame of the sky
(`docs/validation.md`, section 25); `Limits` and `max_runs` set it.

These are for a frame of the sky. Detection memory also grows with what is
in the frame, by about 100 bytes for every run of bright pixels: a frame
with 2 % of hot pixels took 5.1 MB. `DetectConfig::max_runs` bounds it by
refusing such a frame; at 8 192 the most any frame took was 1.8 MB, and
the sky with 0.1 % of hot pixels still passed (`docs/validation.md`,
section 24). Identification is bounded by its search budgets: a search
that fails costs about four times one that succeeds, and no more memory.

Detection memory scales with the pixel count; the rest does not. Nothing is
kept on the heap between frames except the catalog, so an arena that is
reset after each frame works (it then has to hold the sum of a frame's
allocations, about 1 MB).

Time on a desktop processor, single thread: 3.9 ms detection and 0.17 ms
identification per frame; a tracking step replaces the identification. On an
emulated Cortex-M7 a frame takes 44 million instructions on the heap and 40
million in lent memory, and gives the same bits as the desktop
(`docs/validation.md`, section 20). **There is no timing
on a real microcontroller.** Detection is a few passes over the image in
`f64` and integer arithmetic, and it dominates. A core without
a double-precision floating-point unit (Cortex-M4F) runs the same code with
software doubles.

## Things flight data needs that a simulator does not

- **Aberration.** Call `tracker.set_velocity(v)` with the spacecraft's
  velocity relative to the solar-system barycenter in km/s, ICRS axes:
  `ephem::earth_velocity_km_s(julian_date_tt)` plus the orbital velocity.
  Without it attitudes are off by up to 25 arcseconds. Update it a few times
  per orbit.
- **Proper motion.** `Catalog::at_epoch(year)` moves the stars from J2000 to
  the observation date; apply it on the ground before `build-index`, or pass
  `--epoch` to the command-line tools.
- **Saturation and bit depth.** `SolverConfig::default()` assumes 12 bits.
- **Hot pixels** are rejected by shape when isolated. A sensor with clusters
  of them needs a dark frame subtracted first.
- **The Sun, Moon and Earth in or near the field** are not handled beyond a
  smooth background gradient. `orbit::Surroundings` gives their angles from
  the boresight for an orbit position and date; gate the tracker with your
  own exclusion angles.
- **Rate.** Stars trailed over more than about 8 PSF sigmas are rejected as
  streaks: 1.3 deg/s for the reference camera at 0.1 s. Setting
  `DetectConfig::trails` keeps them and holds lock to about 2 deg/s;
  beyond that shorten the exposure.
- **A gyro.** `StarTracker::enable_gyro`, then `gyro(reading, dt)` for every
  reading and `update_aided(frame)` for every frame: the attitude is carried
  through frames without stars, the gyro bias is estimated, and a rolling
  shutter is undone with the gyro's rate (`GyroAiding::row_time`). The
  frames and the gyro readings must share a clock.
- **Rolling shutter without a gyro.** Set `SolverConfig::rolling` with the
  row time and a rate from elsewhere; left alone it costs tens of
  arcseconds at 1 deg/s.

## With a gyro

A star tracker has no attitude while the Earth or the Sun is in the way,
and takes a search to find one again. A rate gyro beside it carries the
attitude across.

```rust
use asterope_core::filter::GyroNoise;
use asterope_core::flight::GyroAiding;

tracker.enable_gyro(GyroAiding::new(GyroNoise {
    angle_random_walk: 5.2e-5,   // rad / sqrt(s): 0.18 deg / sqrt(h)
    rate_random_walk: 5.2e-7,    // rad / s / sqrt(s)
}));

// for every gyro reading, rad/s about the sensor axes, covering dt seconds:
tracker.gyro(reading, dt);
// for every frame, taken at the time of the latest reading:
let aided = tracker.update_aided(frame)?;
// aided.attitude     filtered quaternion, there through frames without stars
// aided.sigma        its one-sigma uncertainty about the sensor axes
// aided.gyro_bias    estimated bias, rad/s
// aided.fix          what the camera alone found in this frame
```

In C the same three calls are `asterope_tracker_enable_gyro`,
`asterope_tracker_gyro` and `asterope_tracker_update_aided`, in degrees per
second, with the filtered attitude in an `AsteropeAided`.

- The two noise figures come from the gyro's data sheet or an Allan
  variance. They set how fast the filter lets the attitude uncertainty grow
  without stars; too small and honest star fixes are turned away.
- The gyro's axes are taken to be the sensor's. A mounting rotation between
  the two has to be applied to the readings first.
- Readings and frames must share a clock. At 1 deg/s a millisecond between
  them is 3.6 arcseconds.
- A star fix that disagrees with the gyro's prediction by more than the
  gate (`GyroAiding::gate`, 30 by default) is reported in
  `aided.innovation` and left out. After five in a row the filter starts
  again from the fix, since it may be the gyro that is wrong.
- The gyro's attitude is where the frame is searched, in a window of three
  sigma up to 40 pixels. Beyond that a pattern search is run.
- With `GyroAiding::row_time` set, the gyro's rate undoes a rolling shutter.

Measured on a simulated sequence in which a third of the frames show no
stars: an attitude on 300 of 300 frames against 200, an error across the
boresight of 1.3 arcseconds RMS against 11.8, and a bias of 97 deg/h known
to 4 deg/h at the end (`docs/validation.md`, section 17).

## Several heads

One camera knows the turn about its boresight about ten times worse than
the other two axes. Two or three heads looking different ways, joined
star by star, know all three alike (`docs/validation.md`, section 29).

```rust
use asterope_core::multihead::{Head, HeadStatus, MultiHeadTracker};

let mut heads = MultiHeadTracker::<2>::new([
    Head { tracker: first, mount: first_mount, exclusion },
    Head { tracker: second, mount: second_mount, exclusion },
])?;

// each frame as it comes, with the time it was taken (any common clock):
heads.observe_in(0, first_frame, t0, &mut scratch)?;
heads.observe_in(1, second_frame, t1, &mut scratch)?;
// then one attitude, at the time asked for:
let fix = heads.fuse(t0);
// fix.attitude     ICRS to body, scalar last and not negative
// fix.covariance   of the error rotation about the body axes, rad^2
// fix.heads        Used, Blinded, Rejected, NoLock or Idle for each head
```

- `mount` is the rotation from a head's sensor axes to the body axes, as
  a quaternion. It is taken as exact unless `MultiHeadConfig::mount_sigma`
  says otherwise; an error in it goes straight into the attitude.
- Each `StarTracker` is an ordinary one, with its own camera, catalog and
  index, and `observe_in` needs the working memory that tracker asks for.
  Heads with the same camera can share one scratch.
- The heads need not expose together. Their stars are carried to the time
  of the attitude by the body rate between the last two attitudes, taken
  as constant, so the first two attitudes use only the frames nearest the
  time asked for.
- A head inside an exclusion angle is the caller's to name:
  `heads.blinders(attitude, position_km, jd_tt)` says which body blinds
  which head, and `heads.blind(i)` leaves that head out.
- A head whose own solution disagrees with the others is reported
  `Rejected` and searches again. With two heads the disagreement is
  settled by the attitude predicted from the frames before, and on the
  very first frame by the number of stars.

`heads.head_fix(i)` is what head `i` alone made of its frame, in body
axes with its whole covariance: the star fix
`filterx::AttitudeFilterX::update(i, attitude, &covariance, gate)` takes.
That filter estimates, beside the attitude and the gyro bias, the gyro's
scale factors and the mounting of every head after the first, each only
when its starting uncertainty is given (`FilterStart`). The first head
defines the body axes.

## Fast turns

At more than about 2 degrees a second and a 0.1 s exposure, stars are
trails too faint to find pixel by pixel. With the rate known, gather them
first:

```rust
use asterope_core::streak::{matched_filter, trail_at_boresight};

let trail = trail_at_boresight(&camera, rate, exposure);   // pixels
let gain = matched_filter(&frame, trail, &mut gathered)?;  // a second frame buffer
// then solve `gathered` with DetectConfig { trails: true, .. }, the
// saturation level multiplied by `gain` and `max_area` raised to about
// sixteen times the trail's length.
```

Gathering trades accuracy for locks. Measured at 3 degrees a second on
1 000 simulated frames: 97.5 % lock against 85.2 % for trails kept as
they are, with a median error across the boresight of 5.8 arcseconds
against 3.6, and one of the 1 000 solutions more than 0.1 degrees from
the truth. That one, like those of section 18, is the right stars fitted
badly: no solution of the 15 000 in the test is more than 2 degrees off.
Below 2 degrees a second, keep the trails as they are.

`gathered` is a buffer the size of the frame. Without a rate,
`streak::common_trail(detections)` reads the trail off the drawn-out
detections of a first pass with `trails: true`. Trails from 3 to 64
pixels are gathered; this is for rates across the boresight
(`docs/validation.md`, section 31).

## Where a satellite is

```rust
use asterope_core::sgp4::{teme_to_j2000, Sgp4};
use asterope_core::tle::Tle;

let tle = Tle::parse(line1, line2)?;          // both checksums must agree
let model = Sgp4::new(&tle)?;                 // near-Earth orbits only
let state = model.propagate(minutes_since_epoch)?;   // km and km/s, TEME
let position = teme_to_j2000(jd).mul_vec(state.position);
```

The heads, the extended filter, the trail filter and the orbit model
are in the Rust core only for now: the command line, the C and Python
interfaces and the workbench do not reach them.

Periods of 225 minutes or more are refused (`DeepSpaceUnsupported`): the
deep-space half of the model is not here. The result is only as good as
the element set: Vallado et al. (2006) put that at about a kilometre at
the epoch, growing by one to three a day. Nothing here measured it.

## On the ground

Under the atmosphere stars are seen higher than they are, by 1 arcminute at
45 degrees of altitude and 5 at 10. For a camera of a few degrees that
shifts the whole field and bends it little; for a wide one it squeezes the
field toward the zenith.

```rust
use asterope_core::solar::zenith;

catalog.refract(zenith(jd_ut, latitude, east_longitude));   // radians
```

The catalog is then the sky as the site sees it at that moment, and an
attitude solved against it refers to the true sky. Do it before building
the index, and again when the sky has turned noticeably: 15 degrees an
hour. `asterope compare-ecsv --refraction` does it for a meteor-camera
frame from the site and time its measurement file states.

On the 21 meteor cameras of the test set it did not bring this solver and
the network's astrometry closer together (median 0.184 degrees against
0.183); the difference there is the fitted lens model
(`docs/validation.md`, Real cameras).

## Planets, and what else is not in the catalog

Venus, Jupiter, Mars and Saturn are brighter than most catalog stars and
will be among the brightest detections when they are in the field. Nothing
has to be done about them: the pattern search steps over a detection it
cannot place, and the acceptance test counts it as unmatched. In 400
simulated fields holding 483 planet images, the brightest at V -4.7, every
frame solved, none falsely, and the accuracy did not change
(`docs/validation.md`, section 16).

`solar::planet` and `solar::moon` give their positions to a few tenths of a
degree, which is enough to know that a bright unknown object is a planet
and not enough to use one as a reference.

## Satellites and other things that cross the field

A satellite that crosses the field during the exposure leaves a streak.
Detection drops it with everything else that is drawn out; with the
exposure time given, the streaks are measured afterwards and those that
moved against the stars are reported with the sky positions of their
ends. This is the `ssa` feature of the core crate: on in the command
line, the Python module and the C library built with `std`, and off in
firmware, which is then not a byte larger for it.

```text
asterope solve frame.fits --fov 14 --exposure 0.1 --time 2026-03-04T05:06:07.250 \
    --tdm objects.tdm --iod objects.iod --wcs frame.wcs
```

`asterope rso` is the same command and insists on the exposure.
`--exposure` is in seconds. `--rate x,y,z` is the body rate in degrees a
second when the camera turned, without which every star trail would be an
object. `--time` is the middle of the exposure in UTC; it places the
planets and the Moon and dates the files. `--json` gains an `rso` list.

```rust
use asterope_core::detect::{streaks_in, Streak, StreakConfig};
use asterope_core::rso::{extract, star_positions, zero_point, RsoConfig, RsoScene};

let fix = tracker.update_in(pixels, dt, &mut scratch)?;
let mut streaks = [Streak::default(); 32];
let measured = streaks_in(&frame, &tracker.solver().detect, &StreakConfig::default(),
                          &scratch, &mut streaks)?;
let mut field = [(0.0, 0.0); 256];
let stars = star_positions(tracker.catalog(), tracker.camera(), attitude, &mut field)?;
let scene = RsoScene {
    camera: tracker.camera(),
    attitude,                       // of this frame, ICRS to sensor
    body_rate: Some(fix.body_rate), // None: at rest against the stars
    exposure: 0.1,
    time: seconds_on_your_clock,
    jd_tt: Some(julian_date),       // None leaves the planets out
    observer_km: position_from_the_earths_center,
    zero_point: zero_point(scratch.matches(), scratch.detections()),
    field: &field[..stars],
};
let stats = extract(&streaks[..measured.found], &scene, &RsoConfig::default(), &mut objects);
```

From C, `asterope_tracker_rso` does the same after an update or a solve
of the same frame. Nothing is allocated in either.

What comes back, and what does not:

- **Two ends, no order.** One frame cannot say which end the object
  entered by. `ends` and `ends_if_reversed` are both orders (they differ
  by more than a swap when the camera turns), and `direction_known` is
  false. `rso::link` with the objects of the frame before sets the order
  when exactly one streak continues exactly one.
- **A time for the middle.** The ends are where the object was half an
  exposure before and after the frame's time. The files written by the
  command line hold one position per object, the middle of the streak at
  the middle of the exposure, since that needs no order. An orbit
  determined from the ends needs the order first.
- **Accuracy.** An end is found to about a tenth of a pixel in simulated
  frames, 5.5 arcseconds for the reference camera, and worse by pixels
  where a star lies on it; the attitude adds its own error, and a timing
  error of the exposure adds the object's rate times that error
  (`docs/validation.md`, section 33; `docs/error-budget.md`).
- **What is left out.** Star trails by the body rate you give, planets
  and the Moon by their positions, particle tracks by their width, and
  streaks cut by the edge of the frame. A wrong rate turns trails into
  objects. Stars that are not in the catalog are not known: two of them
  close together are reported as an object.
- **Where from.** The tracking message names the sensor and the IOD line
  a ground station number. Neither says where a camera in orbit was; that
  goes with your own ephemeris.

`--wcs` writes the world coordinates of the solved frame as FITS
keywords, with the lens distortion as SIP polynomials, for any frame and
with or without `--exposure`. For a FITS input they count rows as the
file stores them.

## Narrow fields

The stars a camera needs grow fainter as its field shrinks, and the catalog
has to follow:

| Field | Catalog | Stars | Index |
|---|---|---|---|
| 8 degrees and wider | the built-in `hip65`, V 6.5 | 8 870 | 0.2 to 4 MB |
| down to 4 degrees | `data/hip80.astc`, V 8 | 41 394 | pair index 22 MB at 4 degrees; pattern table 2.6 MB |
| down to 2 degrees | Hipparcos and Tycho-2 to V 9.5, built with `cargo run -p xtask -- build-tycho` | 212 470 | pair index 146 MB at 2 degrees; pattern table 15 MB |

The detector has to reach those stars, which is a matter of aperture and
exposure; the Design bench and `asterope design` say whether a camera
does. Catalogs of more than 65 535 stars are written with the wide index
records, which every reader takes. The Tycho-2 catalog is not in the
repository; `data/PROVENANCE.md` says where its source is and how it is
built. The figures are for the whole sky and the whole catalog, which a
pattern table needs beside it (1 MB and 5 MB).

For these fields the pattern table is the index to carry
(`docs/validation.md`, section 28):

```
asterope build-index --patterns data/hip80.astc narrow.astp --fov 4
asterope solve frame.fits --fov 4 --catalog data/hip80.astc --index narrow.astp
```

A `.astp` file goes wherever a `.asti` file goes: `StarTracker::from_bytes`
and `in_place`, the C interface and the Python one tell them apart by their
first bytes. The table works only with the catalog it was built from,
whole; it is refused with any other. The search through it takes no
working memory of its own, so `StarTracker::limits` asks for none.

## File integrity

A catalog and an index each carry a CRC-32 over their body and one over
their header, checked by `StarTracker::from_bytes`. In the test that flips
every bit of the shipped pair in turn, 40 896 of them, every flip was
refused (`docs/validation.md`, section 22). An index also records the
catalog it was built from and is refused against any other.

The check is made when the files are opened. A bit that flips in memory
afterwards is found by `StarTracker::scrub` (`asterope_tracker_scrub`),
which reads both tables again and compares them with their checks; in the
test it found every one of 20 000 bits flipped in each table
(`docs/validation.md`, section 26). `scrub_step` spreads the pass over the
gaps between frames: the 700 kB of the shipped tables take 6 million
instructions on the emulated Cortex-M7, a seventh of a frame. The scrub
reports a changed table and repairs nothing; what to do then, a second
copy or a reload, is the flight software's to decide.

`StarTracker::in_place` and `asterope_tracker_init` refuse a table whose
header carries no check of its own, as files written before the header
check existed have it. `from_bytes` still accepts those.

A flipped bit in a frame is a hot pixel to the detector: 1 000 of them in
a frame cost no lock in 60 frames and moved the attitude by 5.5
arcseconds at most.

## The detector's own pattern

A detector adds a dark level that differs from pixel to pixel, and some of
its pixels are stuck. `preprocess::Preprocess` (`asterope_preprocess`)
subtracts a dark frame and replaces listed pixels by the median of their
good neighbors, in the frame buffer itself, before the frame is given to
the tracker. A pattern strong enough to lose every frame is taken out to
the count outside the listed pixels (`docs/validation.md`, section 27).
The dark frame and the list are yours to measure, with the shutter closed
and at the temperature of use.

## From Python

`crates/asterope-py` wraps the same tracker for NumPy arrays:
`docs/python.md`.

## Failure behaviour

| Situation | What you get |
|---|---|
| Too few stars, a bright object, a slew | `Fix` with `solution: None`; `Coasting` for up to three frames when a rate is known, then `Lost` and a new search |
| A solution from the prediction that keeps under half of the last frame's matches, or matches under half of the brightest detections | a pattern search decides; the event is then `Acquired` |
| Frame of the wrong length | `Err(InvalidFrame)` |
| Damaged or mismatched catalog or index | `Err` from `StarTracker::from_bytes`, with the reason |
| A table changed in memory | `Err` from `scrub`, naming the table |
| A frame that needs more working memory than was lent | `Err(OutOfScratch)`; no attitude is reported for the frame |
| Arithmetic corner cases, hostile bytes | error values; the core denies `unwrap`, `expect`, `panic!` and slice indexing, and is tested with corrupted and random inputs |

The acceptance test bounds the probability that a reported solution is a
coincidence, and that bound is returned with every solution
(`chance_probability`). In 10 000 simulated baseline trials there was no
false solution, which bounds the rate below 0.037 % at 95 % confidence, and
only for conditions like the simulated ones. Cross-check against a second
sensor before acting on a single frame.

## What has not been verified

- No part of this has run on flight hardware or on a microcontroller. The
  flight path runs on an emulated Cortex-M7, in Rust and from C firmware,
  with and without an allocator, and gives the same bits as the desktop;
  that is a statement about arithmetic and not about time.
- The real frames it has solved are from ground cameras: meteor cameras and
  a set of star tracker test frames taken from the ground. None is from
  orbit.
- The simulator is a model of a detector. It has vignetting, gain and dark
  patterns, column noise, field-dependent blur, coma, a rolling shutter,
  nonlinearity and blooming at chosen levels; none was fitted to a real
  detector, and ghosts and baffles are not modelled.
- The gyro filters have only seen simulated gyros. The extended one was
  checked against a gyro with scale factors and heads with drifting
  mountings drawn from the model it assumes itself.
- Several heads were joined on simulated frames with exact mountings.
  Nothing was tried with two real cameras.
- Streaks were measured and sorted in simulated frames. No satellite with
  a known orbit was observed, and no orbit was determined from what is
  reported.
- The lost-in-space statistics are for the reference camera and the
  simulated disturbances. Run the validation for your own camera.
- There is no radiation analysis and no timing on a processor. The
  worst-case figures are measured on frames built to be costly, not proved
  from the code. The code has not been through any software-assurance
  process.

`docs/error-budget.md` lists what moves a reported attitude away from the
true one, term by term, and says for each whether it was measured or
derived.

Asterope is a laboratory and a starting point. A team that flies it owns its
verification.

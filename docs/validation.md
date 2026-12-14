# Validation

The test suites live in `asterope_core::validation` and run from one source in
three places: `cargo test --workspace --release`, the `asterope validate`
command, and the Validation bench in the browser. All numbers below were
measured on the committed code with master seed 1.

All mathematics goes through pure-Rust `libm`, so the WebAssembly build
reproduces the native results bit for bit. This is checked, not assumed: a
digest of a full frame and its solution is recorded in `data/parity.txt` and
compared by a Rust test and by a Vitest test that loads the `.wasm` file.

## 1. Sub-pixel centroid accuracy

Single Gaussian stars are placed on a 20 x 20 grid of sub-pixel offsets on a
48 x 48 frame and detected with the default pipeline. The error is the
distance between the measured and true center.

| Condition | PSF sigma (px) | Signal (e-) | Samples | Missed | Mean error (px) | Max error (px) | Cramér-Rao (px) | Verdict |
|---|---|---|---|---|---|---|---|---|
| Noiseless | 0.8 | 20 000 | 400 | 0 | 0.0061 | 0.0110 | | pass |
| Noiseless | 1.0 | 20 000 | 400 | 0 | 0.0004 | 0.0011 | | pass |
| Noiseless | 1.5 | 20 000 | 400 | 0 | 0.0008 | 0.0020 | | pass |
| Noiseless | 2.0 | 20 000 | 400 | 0 | 0.0013 | 0.0036 | | pass |
| Peak SNR 30 | 0.8 | 725 | 10 000 | 0 | 0.0623 | 0.2270 | 0.0474 | reported |
| Peak SNR 30 | 1.0 | 1 083 | 10 000 | 0 | 0.0623 | 0.2125 | 0.0489 | reported |
| Peak SNR 30 | 1.5 | 2 328 | 10 000 | 0 | 0.0630 | 0.2111 | 0.0505 | reported |
| Peak SNR 30 | 2.0 | 4 073 | 10 000 | 0 | 0.0631 | 0.2258 | 0.0511 | reported |
| Peak SNR 60 | 0.8 | 1 449 | 10 000 | 0 | 0.0406 | 0.1335 | 0.0302 | pass |
| Peak SNR 60 | 1.0 | 2 165 | 10 000 | 0 | 0.0405 | 0.1403 | 0.0310 | pass |
| Peak SNR 60 | 1.5 | 4 656 | 10 000 | 0 | 0.0407 | 0.1413 | 0.0319 | pass |
| Peak SNR 60 | 2.0 | 8 147 | 10 000 | 0 | 0.0411 | 0.1463 | 0.0322 | pass |

Pass limit: mean error below 0.05 px.

**Why the noisy limit is enforced at peak SNR 60 and not 30.** "Peak SNR" is
the signal in the brightest pixel of a centered star divided by the
background noise per pixel (5.3 e- here). At peak SNR 30 the Cramér-Rao bound
on the mean radial error is 0.047-0.051 px, so no unbiased estimator can meet
a 0.05 px limit there with margin. The measured error is about 1.3 times the
bound at both levels. The SNR 30 rows are reported without a verdict.

The Cramér-Rao column is an approximation: per-axis variance
`sigma^2 / N + 8 pi sigma^4 b^2 / N^2` for `N` signal electrons and background
noise `b`, times `sqrt(pi / 2)` for the mean of a radial error. The noisy rows
use 25 seeds per grid position.

Error against signal for PSF sigma 1.2 px: 0.25 px at peak SNR 5 (66 %
detected), 0.17 px at 8, 0.12 px at 12, 0.08 px at 20, 0.04 px at 60 and
0.03 px at 120. Every star is detected from peak SNR 8 upward.

## 2. Wahba solver equivalence

10 000 random fields: 3-30 stars inside a cone of 4-12.5 degree half-angle,
0-60 arcsecond direction noise, random weights, and every tenth attitude
within 0.001 degrees of a half turn (where the Gibbs vector is singular).

| Solver | Worst deviation from the SVD solution | Limit | Verdict |
|---|---|---|---|
| QUEST | 8.0e-13 rad | 1e-10 rad | pass |
| Davenport q-method | 8.8e-12 rad | 1e-10 rad | pass |

`tests/wahba_equivalence.rs` repeats the comparison against a second,
independent SVD written with `nalgebra` types inside the test: worst QUEST
4.7e-13 rad, worst q-method 1.6e-12 rad, no case skipped (smallest eigenvalue
gap of K: 2.4e-4).

Two findings from building this suite:

- **Plain QUEST does not meet 1e-10 rad for narrow fields.** Its closed-form
  eigenvector reached 1e-9 rad in the worst-conditioned case. The shipped
  solver adds two inverse-iteration steps (see `docs/algorithms.md`).
- **A library SVD is not automatically a good reference.** `nalgebra`'s
  Golub-Kahan SVD of the same profile matrices deviates from the Jacobi SVD by
  up to 3.9e-9 rad, forty times the tolerance under test, because it loses
  relative accuracy on the two small singular values. The reference is
  therefore a one-sided Jacobi SVD.

## 3. Lost-in-space Monte Carlo

Each trial draws a uniformly random attitude, a hot-pixel fraction between
0.01 % and 0.1 %, zero to five cosmic-ray streaks and, in 30 % of trials, a
stray-light gradient, renders a 1024 x 1024 frame and solves it from scratch.

- **Success**: solved with cross-boresight error <= 60 arcseconds and roll
  error <= 300 arcseconds.
- **False positive**: an attitude reported more than 0.1 degrees from the
  truth.
- **Inaccurate**: solved between those limits.
- No trial is removed from the denominator. Intervals are exact
  Clopper-Pearson 95 %.

### Baseline: 14 degree field, 10 000 trials

| Criterion | Target | Measured | 95 % interval | Verdict |
|---|---|---|---|---|
| Success rate | > 98 % | 100.00 % | 99.96-100.00 % | pass |
| False-positive rate | < 0.1 % | 0 of 10 000 | 0-0.037 % | pass |

| Accuracy of solved trials | Median | 95th percentile | Maximum |
|---|---|---|---|
| Cross-boresight | 0.53″ | 1.28″ | 3.13″ |
| Roll | 3.1″ | 10.2″ | 41.8″ |

The pixel scale is 49″, so the cross-boresight median is about 1/90 pixel.

**On the trial count.** With 1 000 trials and no false positive, the 95 %
upper bound on the false-positive rate is 0.368 %, which does not demonstrate
a 0.1 % target; about 3 700 clean trials are needed. The 1 000-trial run is
what `cargo test` and the browser execute by default and it reports that
caveat. The claim above rests on the 10 000-trial run.

### Field-of-view sweep, 10 000 trials each

| Field | Index stars | Catalog stars per frame | Success | 95 % interval | False positives | No solution | Cross median | Roll median |
|---|---|---|---|---|---|---|---|---|
| 8° | 8 790 | 13.8 | 98.38 % | 98.11-98.62 % | 1 | 161 | 0.56″ | 6.1″ |
| 12° | 7 109 | 31.1 | 100.00 % | 99.96-100.00 % | 0 | 0 | 0.54″ | 3.8″ |
| 16° | 3 990 | 55.2 | 100.00 % | 99.96-100.00 % | 0 | 0 | 0.53″ | 2.8″ |
| 20° | 2 543 | 85.8 | 100.00 % | 99.96-100.00 % | 0 | 0 | 0.54″ | 2.2″ |
| 25° | 1 621 | 133.2 | 100.00 % | 99.96-100.00 % | 0 | 0 | 0.58″ | 1.9″ |

The success target applies to the 12-25 degree range. At 8 degrees the
catalog limit shows: 1.6 % of pointings do not solve, 0.5 % of frames hold
fewer than four catalog stars at all, and one trial in 10 000 returned a
wrong attitude (95 % upper bound 0.056 %).

## 4. Stress sweeps: where it breaks

One sensor quantity is varied at a time with every other disturbance off,
300 trials per step and the same attitudes at every step, on the baseline
camera. "Holds" is the largest tested value with a success rate above 98 %;
"breaks" is the next tested value.

| Quantity | Default | Holds up to | Breaks at | Success there | What fails |
|---|---|---|---|---|---|
| Read noise | 5 e- | 30 e- | 45 e- | 79 % | faint stars drop below the 5 sigma peak threshold |
| Stray light | 0 | 10 000 e-/px/s | 30 000 e-/px/s | 87 % | shot noise of the veiling background |
| Hot pixels | 0 | 0.3 % of pixels | 1 % | 94 % | chance clusters pass the area filter and crowd the pattern stars |
| Cosmic rays | 0 | 20 per frame | 50 per frame | 95 % | short streaks pass as stars |
| PSF sigma | 1.2 px | 3 px | 4 px | 88 % | signal spread below the detection threshold; neighbours merge |
| Exposure | 0.1 s | 0.02 s and longer | 0.01 s | 72 % | too few photons |
| Body rate | 0 | 1 deg/s | 1.5 deg/s | 0 % | an 11 px trail is rejected as a cosmic-ray streak |

Three things in these tables deserve a plain statement:

- **The body-rate limit is a cliff, not a slope.** Between 1 and 1.5 deg/s at
  a 0.1 s exposure the elongation filter starts rejecting every star. A
  shorter exposure moves the cliff proportionally; a real tracker would
  de-streak instead of rejecting.
- **False positives appear under extreme degradation.** Out of 300 trials
  each: one at 2 % hot pixels, one at PSF sigma 4 px and two at 5 px, one at
  3 deg/s. The baseline has none in 10 000, but the 0.1 % bound does not hold
  at those operating points.
- **The sweeps use 300 trials per step**, so a 100 % row only shows the rate
  is above 98.8 % with 95 % confidence.

The full tables are in `docs/validation-report.md`. The browser runs the same
sweeps from the Validation bench.

## 5. Tracking

`tests/lost_in_space.rs` drives the tracker over a rotating camera
(512 x 512, 14 degree field, 4 frames per second):

| Case | Result |
|---|---|
| 0.3, -0.2, 0.5 deg/s, 0.1 s exposure, 40 frames | 1 search, 39 tracked frames, worst error 27.5″ |
| 3 deg/s, 10 ms exposure, 30 frames | 2 searches (the second measures the rate), 28 tracked frames |
| 3 deg/s, 0.1 s exposure | lost in every frame: stars smear over 11 px |

The tracker is a predictor plus the same association and acceptance test as
the lost-in-space path. On its own it has no filter; section 17 puts a gyro
and a filter beside it.

The tracker gives a solution from the prediction a second opinion when it
looks doubtful (`docs/algorithms.md`). `tests/track_ghosts.rs` adds a copy of
the previous frame at 45 % brightness to a frame that has moved by 8 pixels,
as image lag or video compression would: without the check the tracker
reported the wrong attitude in 13 of 20 cases, with it in none.

## 6. Onboard index profiles

`asterope validate --profiles 10000` repeats the baseline Monte Carlo with the
pair index serialized, read back in place, and the solver limited to a cut
catalog, as flight software would run it. Frames are still rendered from the
whole catalog. "Reach" is the largest indexed separation as a fraction of
the frame diagonal.

| Profile | Stars per field | Reach | Index | Catalog | Success (10 000 trials) | 95 % interval | False positives |
|---|---|---|---|---|---|---|---|
| bench (the browser's index) | 25 | 1.0 | 4 205 kB | 213 kB | 100.00 % | [99.96, 100.00] | 0 |
| wide-16 | 16 | 1.0 | 1 768 kB | 142 kB | 99.83 % | [99.73, 99.90] | 0 |
| near-16 | 16 | 0.6 | 740 kB | 142 kB | 99.80 % | [99.69, 99.88] | 0 |
| **tight-16 (shipped as `data/flight-14deg.*`)** | 16 | 0.5 | 558 kB | 142 kB | 99.62 % | [99.48, 99.73] | 0 |
| near-14 | 14 | 0.6 | 585 kB | 126 kB | 99.55 % | [99.40, 99.67] | 0 |
| near-12 | 12 | 0.6 | 447 kB | 108 kB | 98.52 % | [98.26, 98.75] | 0 |
| near-8 | 8 | 0.6 | 223 kB | 72 kB | 87.07 % | [86.40, 87.72] | 0 |

Shortening the reach costs almost nothing down to half the diagonal, because
a pattern only needs four stars that are close together. Dropping fainter
stars is what costs success: below about 12 stars per field the sky has
regions where too few indexed stars share a frame. No profile produced a
false positive in 10 000 trials; every loss is a frame reported as unsolved.

## 7. Memory and code size

Heap use is measured by `tests/budget.rs` with a counting allocator, for the
shipped profile. The frame buffer belongs to the caller and is not counted.

| Frame | Frame buffer | Index, read in place | Detection, peak heap | Identification, peak heap | Tracking step, peak heap | Sum of all allocations in a search frame |
|---|---|---|---|---|---|---|
| 512 x 512 | 524 kB | 0 (558 kB of read-only storage) | 335 kB | 57 kB | 25 kB | 504 kB |
| 1024 x 1024 | 2 097 kB | 0 | 670 kB | 54 kB | 23 kB | 938 kB |
| 2048 x 2048 | 8 389 kB | 0 | 2 637 kB | 50 kB | 23 kB | 3 535 kB |

The decoded catalog stays on the heap: 72 bytes per star, 426 kB for the
shipped 5 923-star catalog. Detection makes about 20 allocations per frame.
The last column is what an arena that frees nothing until the frame is done
has to hold. Identification and a tracking step take about 15 kB more than
they did in 0.1.0: the stars around a candidate attitude are now copied
out of the catalog once, with their identifiers and magnitudes, so that a
catalog read in place need not be asked for them again.

None of this heap is needed. A tracker that is lent its memory asks the
allocator for nothing (section 25).

`examples/embedded` links the tracker without an operating system, with the
shipped index and catalog in read-only data:

| Target | Code | Read-only data | Flash |
|---|---|---|---|
| `thumbv7em-none-eabihf`, `-C target-cpu=cortex-m7`, `opt-level = "s"` | 72 kB | 704 kB | 776 kB |
| `riscv32imac-unknown-none-elf` (software floating point) | 113 kB | 711 kB | 825 kB |

These are link results. The same code runs on an emulated Cortex-M7
(section 20), which gives an instruction count. No timing exists for a
microcontroller: the detection and identification times quoted below
are from a desktop processor. Asterope computes in `f64`; a
Cortex-M4F has a single-precision unit and would run the same code with
software doubles.

## 8. Video

**Stacking** (`tests/video_stack.rs`). A camera rotating at up to 1 degree
per second across and 2 about the boresight takes eight frames 0.1 s apart;
the frames are registered on their own stars and averaged
(`docs/algorithms.md`). At the default exposure the stack holds 53 detections
against 44 in a single frame, with stars within 0.045 px of their true
position in the newest frame and every registration within 0.25 px at the
frame corner. Under-exposed, 24 sequences per row:

| Exposure | Frames held on average | Single frame locks | Stack locks | False locks | Cross / roll, single | Cross / roll, stack |
|---|---|---|---|---|---|---|
| 6 ms | 4.1 of 8 | 4 of 24 | 12 of 24 | 0 | 1.5″ / 25″ | 4.9″ / 17″ |
| 8 ms | 5.7 | 12 | 17 | 0 | 2.5″ / 14″ | 3.6″ / 25″ |
| 12 ms | 7.8 | 23 | 24 | 0 | 2.8″ / 19″ | 2.8″ / 17″ |
| 20 ms | 8.0 | 24 | 24 | 0 | 2.7″ / 12″ | 2.4″ / 11″ |
| 100 ms | 8.0 | 24 | 24 | 0 | 0.8″ / 4″ | 0.8″ / 4″ |

Stacking roughly doubles to triples the lock rate where single frames fail
and changes nothing where they succeed. It is limited by registration: three
stars must be detectable in single frames, which is why only about half of
the eight frames are held at 6 ms. It does not make up for an exposure that
is an order of magnitude too short.

**End to end** (`web/e2e/app.spec.ts`). The browser records a simulated
sequence (0.4 deg/s, one frame every 0.25 s) as VP9 video, reads it back by
seeking at 10 samples per second and tracks it: in the recorded run every
sample was solved (29 of 29) and the right ascension advanced by the
commanded 0.1 degrees per frame. Compression costs accuracy: residuals are
15-40 arcseconds RMS against 5 on the uncompressed frames.

**Real footage: tried, not solved.** Two time-lapse videos from the ESO
archive (`uhd_bt_paranal_03` and `p4paranal`, the 1280 x 720 downloads) were
run through the Video bench with the field of view unknown, sampled twice
per second. Neither produced a lock in any of its 50 and 68 samples. Both
open and close on a title card, and the one frame inspected, three seconds
into the second video, is a twilight landscape with a single star-like
detection. The cause was not investigated further; these are processed
time-lapses of a landscape, not the footage the bench is meant for, and real frames from fixed cameras are covered under "Real cameras" below. The
stacking figures above come from the simulator and from its own frames
passed through a video codec. The attempt did change the bench:
a search that finds nothing now waits 1, 2, 4 and then 8 seconds of video
before the next, instead of stopping after three frames of title card.

## 9. Stellar aberration

`ephem::earth_velocity_km_s` agrees with a two-body orbit from Standish's
mean elements within 0.003 km/s over 1975-2025, two independent
approximations of the same motion. In `tests/flight_assets.rs` frames are
rendered from a sky displaced by the aberration of an observer at 34.4 km/s
(Earth plus a low orbit): the median cross-boresight error is 17.4″ without
the correction and 0.8″ with it.

## 10. Camera calibration

`calibrate::tests` fit synthetic star measurements with known cameras:

| Case | Result |
|---|---|
| 60 degree field, 8 frames of 40 stars, 0.1 px noise, all seven parameters | every parameter within 4 sigma of the truth; focal length ±0.06 px, principal point ±0.12 px, k1 ±0.0004; residual 0.14 px against 0.141 expected |
| 14 degree field, 8 frames of 30 stars, 0.05 px noise, focal length, principal point and k1 | focal length ±0.09 px, principal point ±0.6 px: seven times weaker, as the module documentation explains |

Through the whole pipeline (`asterope simulate` then `asterope calibrate`):
eight simulated frames of a 40 degree camera with k1 = -0.06, started from a
41.5 degree guess, gave a focal length of 1406.73 ± 0.04 px (true 1406.71),
a principal point of (511.29, 511.33) ± 0.11 px (true 511.5) and
k1 = -0.0604 ± 0.0002. The uncalibrated guess does not lock on these frames;
the calibrated camera does. No calibration of a real lens was performed.

## 11. Design predictions against the simulator

`tests/design_vs_sim.rs` evaluates five cameras in closed form
(`design.rs`) and then simulates each at 150 random attitudes and solves
every frame. Pixel pitch 6 um, 1024 x 1024, 0.1 s exposure:

| Lens | Field | Stars per frame, predicted / detected | Locks, predicted / measured | Cross-boresight median, predicted / measured | Roll median, predicted / measured |
|---|---|---|---|---|---|
| 17.4 mm f/1.2 | 20.0° | 85.4 / 88.2 | 100.0 % / 100.0 % | 0.44″ / 0.46″ | 1.8″ / 2.1″ |
| 25 mm f/1.7 (the default sensor) | 14.0° | 42.0 / 44.2 | 100.0 % / 100.0 % | 0.44″ / 0.47″ | 2.5″ / 2.9″ |
| 35 mm f/2.4 | 10.0° | 21.6 / 22.9 | 100.0 % / 100.0 % | 0.43″ / 0.48″ | 3.5″ / 4.5″ |
| 50 mm f/3.4 | 7.0° | 10.6 / 11.4 | 94.6 % / 95.3 % | 0.43″ / 0.53″ | 5.0″ / 6.7″ |
| 25 mm f/5.0 | 14.0° | 8.8 / 9.2 | 86.1 % / 91.3 % | 1.56″ / 2.07″ | 9.0″ / 12.1″ |

The predicted lock rate is the share of sky with five or more detectable
catalog stars in the field. Two constants in the prediction are taken from
measurement rather than derived: the centroid error is 1.3 times the photon
and background bound (suite 1), and the detection threshold acts 1.16 sigma
lower on the mean peak because the detector takes the brightest of several
noisy pixels. The first four cameras see every catalog star, so they test
the star counts and the accuracy model; the last is limited by sensitivity
and tests the photometry, within the simulator's own model of a detector.
The accuracy prediction adds up the information of the stars as an ideal
weighting would. The solver's weights (suite 12) come from measured
signal-to-noise ratios and fall 5 to 35 % short of that, so the prediction
is the optimistic side of the measurement on every row.
The predicted streak limit for the default sensor, 1.31 deg/s, falls between
the 1.0 deg/s that holds and the 1.5 deg/s that fails in suite 4.

None of this checks the photometric constant against a real instrument: the
simulator and the prediction share the assumption about how many electrons a
star delivers.

## 12. Weighing stars by centroid accuracy

A faint star's centroid is several times worse than a bright one's, and a
fit that counts both the same lets the faint ones set the error. Each match
therefore enters the attitude fit with the inverse variance of its centroid,
`1 / (0.03^2 + (s / SNR)^2)` in pixels, where `s` is the measured width of
the star image and 0.03 px is the error pixel sampling leaves at high signal
(suite 1). A saturated star gets 0.3 px in place of 0.03. The reported
uncertainty uses the same weights.

`tests/weighted_attitude.rs` solves the same frames both ways: 400
attitudes per row, and 3 000 for the last, which adds hot pixels, cosmic
rays and stray light.

| Field | Read noise | Disturbances | Locks | Cross-boresight median, equal / weighted | 95 % | Worst | Roll median | Worst |
|---|---|---|---|---|---|---|---|---|
| 14° | 5 e- | no | 400 / 400 | 0.73″ / 0.46″ | 1.57″ / 1.16″ | 2.4″ / 2.0″ | 4.5″ / 3.0″ | 21″ / 20″ |
| 14° | 20 e- | no | 400 / 400 | 1.56″ / 0.81″ | 3.60″ / 2.14″ | 6.8″ / 5.3″ | 9.5″ / 5.3″ | 55″ / 51″ |
| 20° | 5 e- | no | 400 / 400 | 0.79″ / 0.49″ | 1.75″ / 1.01″ | 2.7″ / 1.7″ | 3.0″ / 1.9″ | 20″ / 13″ |
| 8° | 5 e- | no | 396 / 396 | 0.69″ / 0.51″ | 1.63″ / 1.35″ | 4.3″ / 5.6″ | 7.4″ / 5.6″ | 48″ / 65″ |
| 14° | 5 e- | yes | 3 000 / 3 000 | 0.80″ / 0.53″ | 2.01″ / 1.22″ | 4.3″ / 2.9″ | 4.8″ / 3.3″ | 39″ / 29″ |

Which frames lock does not change: the weights act after the stars are
identified. The median error falls by a quarter to a half. At 8 degrees,
with a dozen stars in the field, the worst frame of 396 is worse weighted
than unweighted; everywhere else the tail improves with the median.

The first version of the weighting did not have that property. Weights
alone made the median better and the tail worse under disturbances (95 %
of frames within 2.55″ against 2.02″ unweighted over 10 000 frames), because
a bright star whose centroid a hot pixel or a particle track had spoiled
kept the weight its brightness earned. The fit now cuts the weight of a
star that sits more than three times farther from its predicted place than
its weight allows (`docs/algorithms.md`), which is what the last row shows.

Photographs are fitted with equal weights (`SolverConfig::photograph`),
because there the error of a star comes from the fitted lens model and
grows with distance from the center, whatever the star's brightness.

## 13. Narrow fields with a deeper catalog

`data/hip80.astc` holds the 41 394 Hipparcos stars to V 8, against 8 870 to
V 6.5 in `hip65.astc`. `tests/deep_catalog.rs` simulates 300 attitudes per
field with each catalog, on a sensor with four times the collecting area of
the reference one (a lens this long has the aperture, and V 8 stars need
it):

| Field | Locks, V 6.5 / V 8 | False locks | Pair index, V 6.5 / V 8 |
|---|---|---|---|
| 3° | 7.0 % / 85.0 % | 0 / 0 | 0.9 MB / 13.2 MB |
| 4° | 27.0 % / 99.7 % | 0 / 0 | 1.3 MB / 22.2 MB |
| 5° | 49.3 % / 100.0 % | 0 / 0 | 1.9 MB / 21.6 MB |
| 6° | 77.3 % / 100.0 % | 0 / 0 | 2.5 MB / 23.2 MB |
| 8° | 98.7 % / 100.0 % | 0 / 0 | 4.1 MB / 13.0 MB |

The deeper catalog moves the limit from about 8 degrees to about 4. Time
per frame is the same within 7 %. The indexes here are the wide ones the
workbench builds, 25 stars per field; an onboard profile as in suite 6 has
not been made for the deep catalog, so its flight size is not known. The
catalog file itself is 993 kB. The sensor in this test is assumed, not one
that exists.

## 14. Fields of 2 to 4 degrees with Tycho-2

Below 4 degrees Hipparcos runs out as well. `xtask build-tycho` adds the
Tycho-2 stars that Hipparcos does not hold, 212 470 stars to V 9.5 in all
(`data/PROVENANCE.md`; the 5.1 MB file is built locally and not kept in the
repository). That many stars need the index records with 32-bit star
positions (`docs/index-format.md`). `tests/tycho_fields.rs`, 300 attitudes
per field, on a sensor with sixteen times the collecting area of the
reference one, which is what puts a V 9.5 star five sigma above this noise:

| Field | Locks: V 8 / V 9.5 / V 9.5 with 12 M pairs | False locks | Index stars | Index size |
|---|---|---|---|---|
| 1.5° | 9.7 % / 72.0 % / 92.0 % | 0 / 0 / 0 | 41 232 / 108 100 / 211 279 | 4.6 / 36.2 / 133.6 MB |
| 2° | 33.7 % / 86.3 % / 99.7 % | 0 / 0 / 0 | 41 182 / 86 246 / 168 707 | 6.8 / 39.0 / 146.3 MB |
| 3° | 85.0 % / 97.7 % / 100.0 % | 0 / 0 / 0 | 41 090 / 57 867 / 113 246 | 13.2 / 26.6 / 142.5 MB |
| 4° | 99.7 % / 99.3 % / 100.0 % | 0 / 0 / 0 | 41 056 / 40 494 / 63 354 | 22.2 / 22.4 / 54.2 MB |

The index builder stops at 3 million pairs by default and takes fewer stars
to stay under that, which is what holds the middle column back: with 12
million pairs allowed a 2 degree field locks 299 times in 300. The price is
an index of about 140 MB. Time per frame stays within 20 % of the Hipparcos
case throughout. An index of that size suits a ground computer, not a
flight processor; the pair index grows with the square of the star density.
The table of four-star patterns of section 28 is the way to go lower.
As in suite 13, the sensor is assumed.

## 15. Lens and detector flaws

The simulator's ideal sensor can be given the flaws of a real one
(`sim::Imperfections`; each is checked against its definition in the unit
tests of `sim.rs`). `tests/sensor_flaws.rs` solves 300 random attitudes with
each, on the reference 14 degree camera:

| Sensor | Locks | Over 0.1° off | Cross-boresight median | 95 % | Roll median |
|---|---|---|---|---|---|
| Ideal | 100.0 % | 0 | 0.56″ | 1.20″ | 3.0″ |
| Vignetting, full cos⁴ falloff | 100.0 % | 0 | 0.55″ | 1.23″ | 3.0″ |
| Gain pattern, 2 % RMS | 100.0 % | 0 | 0.49″ | 1.22″ | 2.9″ |
| Dark-current pattern, 100 e-/s RMS | 100.0 % | 0 | 0.56″ | 1.40″ | 3.7″ |
| Column noise, 5 e- RMS | 100.0 % | 0 | 0.63″ | 1.51″ | 3.8″ |
| Star images twice as wide at the corner | 100.0 % | 0 | 0.72″ | 1.56″ | 4.0″ |
| Coma, 15 % of the light in a flare at the corner | 100.0 % | 0 | 0.63″ | 1.29″ | 2.8″ |
| Response 10 % short at full well, full blooming | 100.0 % | 0 | 0.55″ | 1.22″ | 3.0″ |
| All of the above together | 100.0 % | 0 | 1.13″ | 2.76″ | 8.0″ |
| Turning at 1°/s, global shutter | 100.0 % | 0 | 1.22″ | 3.35″ | 7.9″ |
| 1°/s, rolling shutter, 20 µs a row | 100.0 % | 0 | 4.98″ | 13.15″ | 30.7″ |
| the same, undone with the known rate | 100.0 % | 0 | 1.29″ | 3.48″ | 6.8″ |
| 1°/s, rolling shutter, 60 µs a row | 98.3 % | 3 | 36.97″ | 70.83″ | 126.8″ |
| the same, undone with the known rate | 100.0 % | 0 | 1.25″ | 3.45″ | 8.6″ |

None of the static flaws costs a lock at these levels; together they double
the error. A rolling shutter in a turning camera is another matter: each
row shows a different attitude, the image is stretched, and at 60 µs a row
three solutions in 300 land more than 0.1 degrees from the truth. Given the
rate (`SolverConfig::rolling`), every star is moved to where it stood when
the middle row was read, and the result is that of a global shutter. The
rate has to come from somewhere: a gyro (suite 17), or the frames before.

The levels are chosen to be plausible, not taken from a particular
detector.

## 16. The Sun, the Moon and the planets

`solar.rs` gives their directions from mean orbital elements and the
Astronomical Almanac's low-precision series. `tests/solar_system.rs`
compares 87 dates between 1990 and 2040 with ERFA (`plan94`, `epv00`,
`moon98`; the reference values and the script that wrote them are in
`tests/reference/`):

| Body | Largest difference in direction | In distance |
|---|---|---|
| Sun | 0.008° | |
| Mercury | 0.006° | 0.01 % |
| Venus | 0.022° | 0.02 % |
| Mars | 0.036° | 0.07 % |
| Jupiter | 0.117° | 0.09 % |
| Saturn | 0.181° | 0.20 % |
| Uranus | 0.030° | 0.05 % |
| Neptune | 0.017° | 0.03 % |
| Moon | 0.304° | 0.22 % |

That is enough to know whether a body is in the field or near it, and not
enough to use one as a reference. Planet magnitudes follow the phase laws
of the older Astronomical Almanac and have not been compared with
anything here. Bennett's refraction formula is within 4 arcseconds of ERFA's
for dry air from 15 degrees of altitude up, where the two differ by 2 to 3
per cent throughout.

A planet is a bright object no star catalog holds. `tests/planets_in_field.rs`
points the reference camera within 5 degrees of a planet brighter than
V 6.5 at 400 random dates, and solves each frame with and without the
planets drawn (483 planet images in all, the brightest at V -4.7):

| Sky | Locks | False locks | Cross-boresight median | 95 % |
|---|---|---|---|---|
| Stars only | 100.0 % | 0 | 0.52″ | 1.16″ |
| Stars and planets | 100.0 % | 0 | 0.50″ | 1.15″ |

The planets are left unmatched and change nothing. The Moon and the Sun are
not drawn: a disc that fills or floods the frame is a matter of stray light
and exclusion angles, which the simulator represents only as a gradient.

## 17. A gyro beside the camera

`filter.rs` is a multiplicative extended Kalman filter for the attitude and
the gyro bias. `tests/attitude_filter.rs` runs it on a simulated gyro (angle
random walk 0.18°/√h, bias wandering at 3e-5 °/s/√s, read at 50 Hz) and star
fixes at 5 Hz with errors of 2″ across and 15″ about the boresight, over 200
runs of 180 s with a varying rate:

| Check | Result |
|---|---|
| State error weighed by the filter's own covariance (6 if honest) | 6.00 |
| Residual of the star fixes weighed likewise (3 if honest) | 2.99 |
| Covariance against a two-state filter written separately, 5 000 steps | equal to 1e-9 |
| Gyro bias, 125°/h RMS at the start | 1.90°/h RMS after 180 s; the filter states 1.92 |
| A fix 1° wrong offered with the usual confidence | turned away, state unchanged |

| Axis | Star tracker alone, RMS | With the gyro |
|---|---|---|
| x | 2.00″ | 1.87″ |
| y | 2.00″ | 1.86″ |
| boresight | 15.00″ | 7.85″ |

| Time without a star fix | Error, RMS over 300 runs | The filter's own sigma |
|---|---|---|
| 10 s | 62.8″ | 63.5″ |
| 60 s | 187.6″ | 196.7″ |
| 300 s | 823.9″ | 851.3″ |

`tests/gyro_aided.rs` puts the whole chain together through
`StarTracker::update_aided`: a camera turning at up to 0.9°/s with a
rolling shutter of 60 µs a row, 300 frames at 5 Hz, and no stars at all in
frames 100 to 199:

| | Frames with an attitude | Cross RMS | Roll RMS | Largest error while blind | Searches after the gap |
|---|---|---|---|---|---|
| Star tracker alone | 200 of 300 | 11.8″ | 174.6″ | no attitude | 1 |
| With the gyro | 300 of 300 | 1.3″ | 8.8″ | 115″ | 0 |

The rolling shutter is undone with the gyro's rate, and the gyro bias,
97°/h at the start, is known to 4.0°/h at the end.
This is one sequence and one gyro. The gyro is a model, with no scale-factor
error, misalignment or temperature dependence, and the filter assumes its
readings and the frames carry the same clock.

## 18. Stars drawn into trails

A star that moves more than about 8 PSF widths during the exposure is
rejected as elongated, and the camera loses lock at 1.3°/s (suite 4). With
`DetectConfig::trails` such images are kept when they are as wide as a star
and centered along their length. `tests/star_trails.rs`, 300 attitudes per
rate with hot pixels and cosmic rays present, exposure 0.1 s:

| Rate across the boresight | Trail | Locks, rejected / kept | Over 0.1° off | Stars found | Cross-boresight median |
|---|---|---|---|---|---|
| 0 | 0 px | 100.0 % / 100.0 % | 0 / 0 | 41.0 / 41.1 | 0.51″ / 0.51″ |
| 0.5°/s | 3.6 px | 100.0 % / 100.0 % | 0 / 0 | 40.1 / 40.2 | 0.66″ / 0.66″ |
| 1°/s | 7.3 px | 100.0 % / 100.0 % | 0 / 0 | 32.2 / 36.7 | 1.48″ / 1.66″ |
| 1.5°/s | 10.9 px | 0.7 % / 99.7 % | 1 / 0 | 6.1 / 30.7 | 85.17″ / 1.82″ |
| 2°/s | 14.6 px | 1.3 % / 98.7 % | 0 / 0 | 5.9 / 25.3 | 139.87″ / 2.70″ |
| 3°/s | 21.8 px | 1.0 % / 85.0 % | 3 / 2 | 5.4 / 19.0 | 247.30″ / 3.58″ |
| 4°/s | 29.1 px | 0.0 % / 62.0 % | 1 / 1 | 5.1 / 15.8 | - / 4.63″ |
| 6°/s | 43.7 px | 0.0 % / 21.0 % | 0 / 0 | 5.2 / 13.0 | - / 6.95″ |

| Rate about the boresight | Locks, rejected / kept | Over 0.1° off | Stars found | Cross-boresight median |
|---|---|---|---|---|
| 5°/s | 100.0 % / 100.0 % | 0 / 0 | 40.1 / 40.2 | 0.65″ / 0.65″ |
| 10°/s | 100.0 % / 100.0 % | 0 / 0 | 29.5 / 36.9 | 1.23″ / 1.32″ |
| 20°/s | 60.0 % / 99.3 % | 21 / 0 | 11.8 / 27.7 | 2.58″ / 2.11″ |

Keeping trails moves the rate at which 98 % of frames lock from about 1°/s
to 2°/s. Beyond that fewer and fewer stars are found: the same light is
spread over more pixels. The solutions more
than 0.1 degrees off were looked at one by one: all lie between 0.10 and
0.77 degrees from the truth, with the error about the boresight and six or
seven stars matched. That is the right stars fitted badly, not the wrong
stars, which would be tens of degrees off; the test fails on any solution
more than 2 degrees off and there is none. Below 1°/s the trail centroid is
slightly worse than the usual one, which is why the option is off by
default.

## 19. A revolution in orbit

`orbit.rs` carries a camera round a 550 km, 53 degree orbit, with the
Sun, the Earth's limb and the Moon blinding it inside 35, 25 and 10 degrees
of the boresight. `tests/orbit_model.rs` checks the orbit against closed
forms and against a numerical integration of two-body gravity with the J2
term: the orbit plane turns 17.97 degrees in five days and model and
integration end 0.09 degrees apart; the node of the textbook
Sun-synchronous orbit (700 km, 98.19°) moves 0.9856°/day within 0.005; the
eclipsed share of an orbit is 0.3886 against 0.3898 from geometry.

`tests/orbit_availability.rs` then flies one revolution (5 740 s, a frame
every 10 s, stars displaced by the aberration of the Earth's and the
spacecraft's velocity), for four ways of carrying the camera:

| Camera | Blinded by Sun / Earth / Moon | Attitude: alone / with gyro | Longest gap alone | Error RMS: alone / with gyro | Largest error with gyro | Without the aberration correction |
|---|---|---|---|---|---|---|
| Looking away from the Earth | 13.2 % / 0 % / 4.0 % | 82.8 % / 97.9 % | 640 s | 4.5″ / 4.4″ | 972″ | 17.3″ |
| Along the orbit normal | 0 % / 100 % / 0 % | 0 % / 0 % | whole orbit | | | |
| 30° above the orbit normal | 7.7 % / 0 % / 0 % | 92.3 % / 100.0 % | 440 s | 4.8″ / 4.8″ | 1 059″ | 19.7″ |
| Tumbling at 0.5°/s | 9.4 % / 52.4 % / 0 % | 38.2 % / 99.8 % | 360 s | 6.6″ / 6.6″ | 1 201″ | 22.5″ |

The star tracker alone solves every frame it is not blinded in. The second
row is geometry: at 550 km the limb is 23 degrees from the orbit normal,
inside the 25 degree exclusion, so a camera mounted there never works. With
the gyro an attitude is available from the first star fix to the end of
the orbit (the missing 2.1 % in the first row is the stretch before the
first fix, which happened to start blinded), and it drifts to about a
third of a degree by the end of the longest gap. The last column is the
error of the same frames solved without `set_velocity`: 17 to 23
arcseconds, which is the aberration.

The exclusion angles are round numbers for a small baffle, and a blinded
frame is simply one without stars. Stray light short of blinding, and the
Moon or the Earth inside the frame, are not modelled.

## 20. On an emulated processor

`examples/emulated` is the flight path as a bare-metal image for the Arm
MPS2 board with a Cortex-M7 (AN500), run under QEMU 8.2 with
`-icount shift=0`. It starts from the reset vector, solves two 1024 x 1024
frames held in memory with the shipped onboard index and catalog, and
compares each quaternion with the one the build machine computed for the
same frame:

| Frame | Event | Same bits as the build machine | Instructions | Heap in use, peak | Stack in use, peak |
|---|---|---|---|---|---|
| 0 | acquired | yes | 43.6 million | 926 kB | 14.2 kB |
| 1 | tracked | yes | 43.5 million | 899 kB | 14.2 kB |

The stack figures were 11.0 kB here and 8.9 kB in the table below before
a solved attitude carried its whole covariance and a detection the extent
of its trail (sections 29 to 31); they are 14.2 kB and 10.5 kB now. A
tracker with one head pays that whether or not it uses either.

So the result on a 32-bit Arm core with hardware doubles is the same, bit
for bit, as on the desktop, as it is in WebAssembly. A tracked frame costs
as much as an acquired one, because nearly all of a frame is detection. The
heap figure is for the example's frame arena, which frees nothing until the
frame is done and so holds the sum of a frame's allocations; a heap that
frees needs 670 kB (suite 7).

The same image built without an allocator (`node run.mjs --lent`) makes
the tracker through the C interface in a buffer set aside at link time and
reads the catalog and the index where they lie:

| Frame | Event | Same bits as the build machine | Instructions | Heap | Stack in use, peak |
|---|---|---|---|---|---|
| 0 | acquired | yes | 40.1 million | none | 10.5 kB |
| 1 | tracked | yes | 40.0 million | none | 10.5 kB |

The tracker and all its working memory take 1 368 kB of the buffer. Looking
over the 700 kB of tables for changed bits (section 26) takes 6.0 million
instructions.

The image on the heap then solves both frames once more, each by a search
through a table of four-star patterns for the same catalog (221 kB, built
on the build machine, section 28), in lent memory. A frame takes 42.7
million instructions, and the digest of the two attitudes is the recorded
one (`data/parity/pattern.txt`), the same as natively and in WebAssembly.

Last, the image joins the two frames as two heads, feeds the extended
filter with what each head found, runs the trail filter on a corner of
the first frame, and propagates an orbit from its element set (sections
29 to 32; `asterope_core::parity`). Both digests are the recorded ones
(`data/parity/multihead.txt`, `data/parity/sgp4.txt`), as they are
natively and in WebAssembly. Reading the element set, five positions over
a day and the rotation to J2000 take 51 thousand instructions together.

In 0.1.0 a frame took 112.9 million instructions. `node run.mjs --stages`
counts the parts of a frame. "Before" is this version with its working
memory already lent and detection still as it was in 0.1.0, when a frame
took 111.9 million:

| Part of a frame | Before | Now |
|---|---|---|
| Background mesh | 28.4 million | 14.7 million |
| Segmentation into blobs | 63.2 million | 19.5 million |
| Centroids of 64 stars | 18.3 million | 7.6 million |
| Identification | 1.3 million | 1.3 million |
| Identification, catalog read in place | | 1.3 million |

The bits did not change with the count: the recorded digest of a frame's
detections and solution is the one of 0.1.0. What changed is how the same
numbers are reached. The statistics of a mesh cell are taken from a count of
its pixel values instead of a sorted copy of them; a pixel that is darker
than the lowest threshold anywhere between its two mesh knots is passed over
without arithmetic; and the background under a centroid window is read from
the knots of its columns, which were already worked out. Each gives what
the slower way gave, sum for sum in the same order (`docs/algorithms.md`).
A catalog read in place costs the identification 1 % more than a decoded
one.

An emulator counts instructions. It has no caches, no memory wait states
and no notion of how many cycles a double-precision division takes, so this
is not a time. As a floor: a core that retired one instruction per cycle at
480 MHz would need 0.09 s a frame, and a real one will need more.

`examples/bare-metal-c` is the same again as a C program: `main.c` and a
start-up file compiled with `arm-none-eabi-gcc` and linked against the
library built without the standard library and without an allocator. It
makes the tracker in a static buffer, solves the two frames and compares
the quaternions, which are the build machine's bit for bit. No allocator
symbol is in the library or in the image.

## 21. A million fields

The acceptance test bounds the chance that a reported attitude is a
coincidence, and the baseline run found none in 10 000 frames, which only
shows the rate is below 0.037 %. `tests/false_locks.rs` goes to a million by
leaving out the rendering: star positions go straight into the
identification, which is the part that could be fooled.

| Fields | Trials | Attitudes reported | Over 0.1° off | Rate over 0.1° off, 95 % upper bound |
|---|---|---|---|---|
| 8 to 47 points scattered at random, no sky | 1 000 000 | 0 | | 3.7e-6 |
| The sky, one star in ten missed, a tenth of a pixel of centroid error, up to five false objects | 1 000 000 | 999 986 | 0 | 3.7e-6 |

No attitude was reported for a field without a sky, and none more than 0.1
degrees from the truth for a field with one.

The test knows which catalog star each detection is, so matches can be
checked one by one. In 5 152 solutions, half a per cent, one match named a
star other than the one detected: a false object, or a star whose neighbor
was missed, lying within the match radius of a catalog star. One such match
among thirty does not move the attitude.

It did where the fit rested on few stars. The first run of this test found
four solutions between 0.25 and 0.5 degrees off, each with 7 to 10 stars
matched out of 32 to 45 and one of them wrong: stars close together fix the
roll loosely, one bad match turned it, and the stars at the far side of the
field then lay outside the match radius and could not correct it. An
accepted solution that explains under half the detections now gathers the
stars again in a ring four match radii wide around the attitude found
(`lis.rs`), and is replaced if that explains more of them. With that the
four are gone.

The centroid error here is a normal deviate, kinder than a real detector's,
and the false objects are uniformly placed. The bound is for this camera
and these conditions.

## 22. Flipped bits

`tests/bit_flips.rs` flips single bits, as a particle would.

In stored files: every bit of the header and 20 000 bits chosen at random in
the onboard catalog (20 256 flips) and the onboard index (20 640), one at a
time. Every one was refused when the file was opened. The header carries its
own check for this; before it was added, a flipped bit in a header field
such as the slope of the k-vector went unnoticed.

In a frame, 60 frames per row, any of the twelve bits of a pixel:

| Bits flipped per frame | Still solved | Largest change of attitude |
|---|---|---|
| 1 | 60 of 60 | 0.00″ |
| 10 | 59 of 60 | 0.32″ |
| 100 | 60 of 60 | 1.27″ |
| 1 000 | 60 of 60 | 5.50″ |
| 10 000 | 56 of 60 | 19.04″ |

A flipped high bit looks like a hot pixel, and the detector rejects
isolated hot pixels by shape. Memory that holds the program or its working
data is not covered: a flipped bit there is a matter for the processor and
its software, not for this library.

## 23. The error in the terms of a specification

Star tracker specifications (ECSS-E-ST-60-20C) split the error by how it
behaves: noise that changes from frame to frame, error that changes as the
stars cross pixels, error that changes as they cross the field, and bias.
`tests/error_terms.rs` measures the first three on the reference camera, 40
pointings with 40 frames each:

| Term | How it is measured | Across the boresight, per axis | About the boresight |
|---|---|---|---|
| Temporal noise (noise equivalent angle) | one attitude, 40 noisy frames, scatter about their mean | 0.43″ | 4.56″ |
| Pixel spatial error | no noise, attitude moved by up to a pixel, scatter about the mean | 0.08″ | 0.85″ |
| the same with a 2 % gain pattern | | 0.09″ | 0.91″ |
| Field spatial error | no noise, attitude moved by up to 2 degrees, error itself | 0.08″ | 0.80″ |
| the same with the radial distortion wrong by 0.002 | | 0.11″ | 0.85″ |

All are one-sigma values. The other terms of the standard are not errors of
this software: bias and thermo-elastic error belong to the mounting, the
aberration of light is corrected when the velocity is supplied (suite 9),
and the measurement date error is that of the clock the frames are stamped
with.

## 24. The most a frame can cost

A flight computer has to know what a frame can cost at worst, and an
average says nothing about that. `tests/worst_case.rs` builds frames meant
to cost as much as they can, for the shipped onboard index and catalog.

Identification works within fixed budgets: the 14 brightest detections
form at most 364 triads, and at most 2 000 pyramids are verified. Two kinds
of field use them up without ever being accepted:

| Field | Fields | Triads, pyramids at most | Time, worst | Heap, peak |
|---|---|---|---|---|
| The sky | 40 | 24, 1 | 0.21 ms | 55 kB |
| 64 points scattered at random, no sky | 400 | 364, 1 | 0.80 ms | 40 kB |
| The sky mirrored left to right | 400 | 364, 7 | 0.78 ms | 40 kB |

The mirrored sky is the hardest case there is for the lookups: every angle
between two stars is in the index, so each finds as many candidates as it
ever can, and only the handedness check tells a triangle from its mirror
image. None of the 800 fields was given an attitude. A search that fails
costs about four times one that succeeds, and no more memory.

Detection is different. Its time and memory follow what is in the frame:

| Frame, 1024 x 1024 | Frames | Blobs at most | Time, worst | Heap, peak |
|---|---|---|---|---|
| The sky | 40 | 2 676 | 4.6 ms | 670 kB |
| the same with 0.1 % hot pixels and 5 particle tracks | 12 | 3 613 | 5.5 ms | 670 kB |
| 2 % hot pixels and 1 000 particle tracks | 12 | 20 920 | 13.8 ms | 5 142 kB |
| 10 000 stars on a grid | 1 | 10 404 | 21.6 ms | 5 142 kB |
| Every pixel at random, 0 to 4 095 | 6 | 0 | 5.7 ms | 30 kB |
| Saturated everywhere | 1 | 0 | 5.2 ms | 30 kB |

So the 670 kB of section 7 is what a frame of the sky needs, and it is
not a bound: the detector keeps a record of about 100 bytes for every run
of bright pixels in a row, and a frame full of hot pixels has many. The
time goes with the number of blobs that pass the shape tests and get a
centroid, which is why ten thousand clean stars cost more than twenty
thousand hot pixels. A frame with no structure at all costs about what
the sky does: the background mesh and the pass over the pixels are the
same, and they are most of the time.

`DetectConfig::max_runs` is the bound. A frame with more runs is refused
with an error before any more memory is taken. Set to 8 192:

| Frame | Outcome | Time, worst | Heap, peak |
|---|---|---|---|
| The sky | as before | 4.1 ms | 670 kB |
| the same with 0.1 % hot pixels and 5 particle tracks | as before | 3.5 ms | 670 kB |
| 2 % hot pixels and 1 000 particle tracks | refused | 4.9 ms | 1 787 kB |
| 10 000 stars on a grid | refused | 3.0 ms | 1 787 kB |

The default is 400 000, which refuses nothing the stress sweeps of section
4 use and bounds little. Flight software short of memory should set it
from its own detector's worst hot-pixel count.

The times are from a desktop processor and only their ratios carry over.
No frame was built to make one centroid slow: a centroid looks at a window
of at most 39 pixels across, whatever the blob.

## 25. In lent memory

A flight computer may have no allocator, or may not let one be used after
start-up. `StarTracker::in_place` reads the catalog and the index where they
lie and `StarTracker::update_in` solves a frame in memory the caller lends,
sized by `StarTracker::scratch_layout`. `tests/lent_memory.rs` runs one
tracker of each kind over the same frames, with a counting allocator
underneath: 12 frames at each size that turn at half a degree a second and
jump to another part of the sky halfway, so that both search, track, coast
and search again.

| Frame | Working memory lent | Allocations per frame | Same bits as the tracker on the heap |
|---|---|---|---|
| 512 x 512 | 1 326 kB | 0 | yes |
| 1024 x 1024 | 1 366 kB | 0 | yes |
| 2048 x 2048 | 4 023 kB | 0 | yes |

"Same bits" is the event, the quaternion, the residual, the acceptance
bound and every matched star of every frame. The same holds with the
velocity for aberration set and with a gyro alongside and a rolling
shutter, and for the search on its own.

The memory lent is fixed when the tracker is made and is what a frame can
need at the most: the working memory does not grow with what is in the
frame. A megapixel takes 1.4 MB where a frame of the sky takes 0.7 MB on
the heap, because room is kept for the most runs of bright pixels a frame
may hold (one for every 128 pixels, and no fewer than 8 192) and for every
star of the catalog around a candidate attitude; `Limits` lowers both for
a camera whose worst frame is known. A frame with more runs than the limit
is refused, as in section 24.

A catalog read in place gives the stars `Catalog::parse` gives, bit for bit,
also with proper motion and aberration applied (checked for all 5 923). It
works a star out in full, with its square root, only when the stored
direction is near enough to the field: 77 stars for each candidate attitude
on average, where the field holds 44 and the catalog 5 923. On the emulated
Cortex-M7 the identification costs 1 % more than with a decoded catalog
(section 20).

## 26. Tables looked over again

The checksums of a catalog and an index are verified when they are opened
(section 22). A bit that changes afterwards, in memory, was not noticed in
0.1.0. `StarTracker::scrub` reads both tables again and compares them with
the checks in their files, headers included; `scrub_step` does it a piece
at a time, to fit between frames. A catalog decoded onto the heap is
compared with a check taken when the tracker last wrote it.
`tests/scrub.rs`:

| Table | Bits flipped, one at a time | Refused when opened | Found by the scrub | Missed |
|---|---|---|---|---|
| Index, 558 kB | 20 000 | 0 | 20 000 | 0 |
| Catalog read in place, 142 kB | 20 000 | 7 | 19 993 | 0 |
| Decoded catalog, 5 923 stars | 2 000 | | 2 000 | 0 |

The flipped tables were opened without the pass over their records, as if
the bit had changed after the table was in use; the seven refused at once
had the bit in a header. A CRC-32 finds every single changed bit and every
burst of up to 32, and misses one change in four thousand million among the
rest.

The scrub says that a table has changed. It does not repair it: keep a
second copy, or reload. It reads memory and so finds a bit that changed
there; a processor that computes wrongly is not something it can see.

## 27. A dark frame and bad pixels

`preprocess::Preprocess` subtracts a dark frame and replaces each pixel on a
list by the median of its neighbors that are not on it, in the frame where
it lies or into a second buffer. `tests/preprocess.rs` gives 40 simulated
frames a fixed pattern of 0 to 300 counts, twenty times the read noise and
different for every pixel, and 2 997 pixels stuck at full scale or at zero:

| Frame | Solved, of 40 | Hot pixels turned away per frame |
|---|---|---|
| clean | 40 | |
| as the detector delivers it | 0 | 1 489 |
| corrected | 40 | 0 |

Outside the listed pixels a corrected frame is the clean one, count for
count. The attitude of a corrected frame is within 1.9 arcseconds of the
clean frame's: a replaced pixel under a star moves its centroid. The
pattern here was made to spoil the frames; a real detector's dark frame and
bad-pixel map have to be measured, and none was.

## 28. Four-star patterns for narrow fields

The pair index of sections 13 and 14 grows with the square of the star
density: 22 MB at 4 degrees, 146 MB at 2. The pattern table
(`docs/algorithms.md`, `docs/pattern-format.md`) holds chosen groups of four
stars instead. `tests/pattern_index.rs` builds it with its default settings
and solves random attitudes on the sensors of sections 13 and 14, 1024 x
1024 pixels, the catalog read whole:

| Catalog, field | Attitudes | Locks, 95 % interval | False locks | Table | Identification, median / 95 % of frames |
|---|---|---|---|---|---|
| Hipparcos to V 8, 4° | 10 000 | 99.20 %, 99.01 to 99.37 | 0 | 2.61 MB: 25 696 stars, 206 397 patterns | 0.35 ms / 1.3 ms |
| Hipparcos and Tycho-2 to V 9.5, 2° | 1 000 | 98.90 %, 98.04 to 99.45 | 0 | 14.95 MB: 104 029 stars, 830 061 patterns | 1.6 ms / 3.8 ms |

The times are for the identification alone, on a desktop processor, one
thread, with the machine otherwise idle. The slowest frame of the 10 000
took 76 ms and the slowest of the 1 000 took 9 ms. What made them slow
was not looked into.

The table has two settings that trade size for locks: how many of its
brightest stars each circle gives, and how far apart the circles are, as a
fraction of the field. At 4 degrees, 10 000 attitudes each, and on the same
frames the pair index:

| Stars from a circle, spacing | Locks | False locks | Size |
|---|---|---|---|
| 4, 0.16 | 97.84 % | 0 | 1.03 MB |
| 4, 0.12 | 98.58 % | 0 | 1.27 MB |
| 5, 0.25 | 98.85 % | 0 | 2.13 MB |
| 5, 0.21, the default | 99.20 % | 0 | 2.61 MB |
| 5, 0.18 | 99.32 % | 0 | 3.07 MB |
| 6, 0.35 | 98.91 % | 0 | 3.36 MB |
| 6, 0.25 | 99.32 % | 0 | 5.33 MB |
| the pair index | 99.58 % | 0 | 22.15 MB |

So the table locks on 0.4 % fewer frames than the pair index at an eighth
of its size, and going from 3 MB to 5 MB buys nothing. The pair index
does not lock on 0.42 % of these frames either.

With Tycho-2 at 2 degrees, 1 000 attitudes each: 98.4 % at 6.9 MB (4 stars,
0.12), 98.6 % at 12.1 MB (5, 0.25), 98.9 % at 15.0 MB (the default), and
99.7 % of 300 at 31.5 MB (6, 0.25). The pair index needs 146 MB for 99.7 %
of 300 (section 14). The interval at the default setting reaches from
98.0 to 99.5 %: 1 000 attitudes do not say whether it is above or below
99 %.

`tests/pattern_table.rs` treats the table as a stored file, with the one
for the 14 degree flight catalog (221 kB):

| Property | Result |
|---|---|
| Every bit of the header and 20 000 bits anywhere, each flipped alone | 20 768 of 20 768 refused on opening |
| A bit changed after opening, 2 000 times | 2 000 found by the scrub, whole and in steps |
| 100 000 damaged, cut or random files | none accepted, no panic; those opened without the check of the records were searched without a panic |
| A table with another catalog | refused by the tracker, in place and decoded, and by the search |
| Two frames in lent memory, tables read in place | no allocation, and the bits of the tracker on the heap |
| The same catalog and camera twice | the same table, byte for byte |

The frames are simulated and the sensors assumed, as in sections 13 and
14. The table has not been tried on a real narrow-field frame. The
workbench, the unknown-field search and the calibration still build pair
indexes; the table is used when a tracker or the command line is given
one.

## 29. Two and three heads

`tests/multi_head.rs` puts one, two and three of the reference cameras (14
degrees, 1024 x 1024) on one body with their boresights along the body's
z, x and y axes, the shipped onboard catalog and index in each, and joins
them as `docs/algorithms.md` describes. 1 000 random attitudes, every head
solving its own simulated frame by a search, in lent memory:

| Heads | Solved | Over 0.1° off | Median error about the body's x, y, z | Squared error weighed by the reported covariance, mean |
|---|---|---|---|---|
| 1 | 994 of 1 000 | 0 | 0.31″, 0.29″, 3.28″ | 2.71 |
| 2 | 1 000 of 1 000 | 0 | 0.32″, 0.21″, 0.32″ | 2.96 |
| 3 | 1 000 of 1 000 | 0 | 0.21″, 0.20″, 0.20″ | 2.78 |

One head knows the turn about its boresight, here the body's z axis, ten
times worse than the other two. A second head at right angles brings every
axis under 0.4 arcseconds and a third to 0.2. The last column would be 3
for a covariance that states the error exactly; the reported one is a
little pessimistic.

With three heads and 200 attitudes, one head failing in each of three
ways:

| Case | Attitudes solved | Median error | Worst | Over 0.1° off |
|---|---|---|---|---|
| One head blinded | 200 of 200 | 0.64″ | 1.60″ | 0 |
| One head sees no stars | 200 of 200 | 0.60″ | 2.32″ | 0 |
| One head solves the frame of a body turned by 2° | 200 of 200 | 0.60″ | 3.21″ | 0 |

In the third case the head's own solution is a good one of the wrong
attitude; it was reported `Rejected` 200 times of 200 and the other two
gave the attitude. The errors are the lengths of the error rotations, so
they compare with the root of the sum of squares of a row above.

Two heads cannot say which of them is wrong. `two_heads_side_with_the_prediction`
follows a body turning at 0.1°/s with two heads, the second exposing 40
ms after the first, and at one frame gives the second head a sky half a
degree away. That frame came out `[Used, Rejected]`, sided with the
attitude predicted from the frames before, and the rest `[Used, Used]`
with errors of 1.1 to 2.4 arcseconds against a reported sigma of 1.7 to
1.9 (that field has 16 stars in the first head). The first two frames
are solved from the first head alone, since without two attitudes there
is no rate to carry the later exposure back by.

How often heads are blinded together is geometry.
`heads_looking_apart_are_blind_together_less_often` in
`tests/orbit_availability.rs` carries three heads for a year around the
orbit of section 19 (550 km, 53 degrees), the body keeping to the orbit
and each head tilted 45 degrees up from the horizon, with the exclusion
angles of that section, sampled every minute:

| Heads | Clear of the Sun, the Earth and the Moon |
|---|---|
| Toward one side of the orbit | 90.66 % |
| Toward the other side | 89.24 % |
| Backward | 90.40 % |
| Either of the two sides | 99.94 % |
| Any of the three | 99.99 %, the longest time with none 240 s |

The mountings are exact in these tests and the frames are simulated. The
rate between two exposures is taken as constant.

## 30. The filter with scale factors and mountings

`tests/filter_consistency.rs` asks whether `AttitudeFilterX` is as sure
of itself as it should be. 200 runs of 300 seconds, every random
quantity drawn afresh: gyro readings every 0.1 s with white noise, a
walking bias and scale factors drawn at 1 000 parts per million, a body
slewing along three sines of different periods, and a star fix from each
head every second, with a covariance ten times larger about that head's
boresight than across it (0.5 and 5 arcseconds). The second head's
boresight is tilted so that its covariance has terms off the diagonal.
Mountings start 60 arcseconds off and walk as a structure that bends.

The error at the end of a run weighed by the filter's covariance (NEES)
averages the number of states for a consistent filter, and a fix's
residual weighed by its predicted covariance (NIS) averages 3; the
intervals are those the averages of a consistent filter fall in 95 times
of 100. NIS is over the fixes of the last 20 seconds of every run.

| Case | States | Mean NEES | 95 % interval | Mean NIS | 95 % interval |
|---|---|---|---|---|---|
| One head | 6 | 6.24 | 5.52 to 6.48 | 2.93 | 2.92 to 3.08 |
| One head, scale factors, slews of 1°/s | 9 | 8.78 | 8.41 to 9.59 | 3.04 | 2.92 to 3.08 |
| Three heads, mountings drifting | 12 | 11.80 | 11.32 to 12.68 | 3.00 | 2.96 to 3.04 |
| Three heads, mountings, scale factors, slews | 15 | 14.97 | 14.24 to 15.76 | 3.00 | 2.96 to 3.04 |

All eight averages are inside. Two more checks:

- *What is not seen is not learned.* A body at rest for 300 s with three
  heads of which the third never reports: the scale factor sigma stayed at
  1.000e-3, the silent head's mounting went from 60.0 to 60.3 arcseconds
  (its walk), and the reporting head's came down to 0.9. The same body
  slewing at 1°/s brought the scale factor sigma to 1.6e-5.
- *With nothing extra asked for* the filter follows the six-state one of
  section 17 through 600 steps to rounding: attitudes 0 apart at the
  precision printed, biases 5e-20 rad/s apart.

The gyro and the fixes are drawn from the model the filter assumes. That
shows the arithmetic is right and says nothing about a real gyro or a
real structure.

## 31. Trails gathered before detection

Section 18 keeps trails as they lie and loses the faint stars as the
trails grow. `streak::matched_filter` adds the pixels up along the motion
first (`docs/algorithms.md`). `gathering_trails_before_detection_finds_more_stars`
in `tests/star_trails.rs` solves the same frames three ways: trails kept
as in section 18; gathered along the trail the true body rate gives; and
gathered along the trail the drawn-out detections of the frame itself
agree on. 1 000 attitudes per rate, hot pixels and cosmic rays present,
exposure 0.1 s, the rate along neither axis of the detector:

| Rate across the boresight | Trail | Locks: kept / gathered, rate known / gathered, rate from the frame | Over 0.1° off | Blobs taken for stars | Cross-boresight median |
|---|---|---|---|---|---|
| 1°/s | 7.3 px | 100.0 % / 100.0 % / 100.0 % | 0 / 0 / 0 | 36.2 / 47.3 / 45.0 | 1.54″ / 1.77″ / 1.74″ |
| 2°/s | 14.6 px | 98.6 % / 99.4 % / 99.3 % | 1 / 0 / 0 | 24.5 / 55.4 / 47.5 | 2.41″ / 3.18″ / 3.16″ |
| 3°/s | 21.8 px | 85.2 % / 97.5 % / 96.8 % | 2 / 1 / 0 | 18.0 / 44.2 / 50.6 | 3.58″ / 5.83″ / 5.30″ |
| 4°/s | 29.1 px | 61.2 % / 94.9 % / 90.1 % | 1 / 1 / 0 | 14.6 / 57.1 / 48.9 | 4.11″ / 8.08″ / 7.74″ |
| 6°/s | 43.7 px | 21.9 % / 73.2 % / 71.0 % | 1 / 7 / 7 | 11.3 / 41.8 / 45.7 | 5.70″ / 12.53″ / 12.90″ |

At 3°/s gathering takes the lock rate from 85 % to 97 %, and nearly as
far when the trail has to be read off the frame. One of the 1 000 frames
gathered with the known rate at 3°/s came out more than 0.1 degrees from
the truth, so the rate of such solutions there is not zero. The test fails on any
solution more than 2 degrees from the truth, a wrong identification, and
there is none in the 15 000 solves. The solutions between 0.1 and 2
degrees off are the right stars fitted badly, as in section 18; gathering
has more of them at 6°/s (7 in 1 000) than keeping has, because it solves
frames keeping gives up on.

Gathering costs accuracy: a gathered star is twice as long as its trail
and its center is found less sharply, 5.8 arcseconds against 3.6 at 3°/s
on the frames each way solves. Below 2°/s keeping the trails is as good
and more accurate. The filter is not part of `StarTracker`; the caller
runs it and needs a second buffer the size of the frame. Rates about the
boresight were not tried: one trail vector does not fit them.

## 32. Orbits from two-line elements

`tests/sgp4_verification.rs` compares the SGP4 model with the positions
published with Vallado, Crawford, Hujsak and Kelso (2006), in the frame
the model answers in (TEME). The set is fetched by
`node scripts/fetch-sgp4-verification.mjs` and not kept in the
repository; five states of one object are quoted in the test and are
compared on every run.

| What | Result |
|---|---|
| Near-Earth objects of the set, states compared | 9 objects, 158 states over up to 3 days |
| Largest difference in position | 0.000007 m |
| Largest difference in velocity | 0.0000008 m/s |
| Deep-space objects of the set (period of 225 minutes or more) | 21, refused with `DeepSpaceUnsupported` |
| Sets the file holds to provoke the model's own errors | 3, refused earlier, by their checksums |
| 1 000 copies of a set with one digit changed | 1 000 refused |

The published positions are printed to 1e-8 km, which is what the
differences come to: the two implementations agree to the last digit
printed. Most of the set is deep space, which this version does not
propagate, and the three sets meant to make the model fail never reach
it, so its `OrbitDecayed` paths are covered by no published case, only
by a made-up object brought down by drag in the unit tests.

The rotation from TEME to J2000 is tested apart, on the worked example
of Vallado's textbook (6 April 2004): the published J2000 position is
reached within 0.16 m at 10 200 km from the Earth's center, 0.003
arcseconds. That is one date. The published value includes corrections
to the nutation observed for that day, which a prediction does not have.

## 33. What crossed the field

`tests/ssa.rs` draws 1 000 frames of the reference camera (14 degrees,
1024 x 1024, 0.1 s), each with the stars of the catalog, one satellite
streak 30 to 150 pixels long of magnitude 0 to 3, and three particle
tracks on average. Half of the frames turn at 1 to 3 degrees a second, so
that the stars are trails of 7 to 22 pixels themselves, and a quarter
look at Mars, Jupiter or Saturn. Each frame is solved, its streaks are
measured (`detect::streaks_in`) and sorted (`rso::extract`) with the
attitude the solver found, not the true one.

Five runs of 1 000 frames. The rules that tell star trails from objects
were shaped on the first three (seeds 404, 2025 and 7) and then left
alone; the last two (11 and 31337) were drawn afterwards.

| What | Streaks, five runs | Taken for an object |
|---|---|---|
| Star trails, in the frames that turn | 6 806, 6 822, 6 980, 7 453, 6 620 | 0 |
| The planet's trail | 77, 67, 69, 74, 67 | 0; named a planet every time |
| Particle tracks | 1 140, 1 187, 1 181, 1 138, 1 130 | 0 |
| Anything else in the frames at rest | | 0 |

| | Seed 404 | 2025 | 7 | 11 | 31337 |
|---|---|---|---|---|---|
| Frames solved to 0.05 degrees | 996 | 999 | 995 | 997 | 996 |
| Objects found, of those | 984 | 994 | 993 | 987 | 990 |
| Ends, RMS over all, pixels | 0.133 | 0.114 | 0.103 | 0.118 | 0.367 |
| Ends more than a pixel off | 1 | 1 | 0 | 2 | 3 |
| The other ends, RMS, pixels | 0.112 | 0.111 | 0.103 | 0.111 | 0.112 |
| Worst end, pixels | 3.17 | 1.21 | 0.60 | 1.34 | 14.54 |

By magnitude, over the first run: 345 of 346 objects of magnitude 0 to 1
found, 329 of 331 from 1 to 2, 310 of 319 from 2 to 3. Over the five
runs 4 948 of 4 983 objects were found, 99.3 %. The magnitude from the
frame's own stars is within 0.04 of the truth for 90 % of the objects,
with a median of 0.00.

What the table does not flatter:

- Seven ends of 9 896 are more than a pixel off, by up to 14.5 pixels,
  and one of them carries the RMS of the last run to 0.37. In each case a
  star or its trail lies on that end of the streak and the streak is
  measured through it. Nothing flags such an end. Without them the ends
  are found to 0.10 to 0.11 pixels RMS.
- A pixel of this camera is 49.5 arcseconds, so 0.11 pixels is 5.5
  arcseconds. On a camera of 4 degrees and 2048 pixels (7.0 arcseconds a
  pixel) the same fraction of a pixel would be 0.8 arcseconds. That
  figure is arithmetic; no frame of such a camera was drawn for it.
- An object is missed when its streak is broken by a star lying across it
  (the pieces are counted: 2 to 11 a run), and when it runs along a
  star's trail closely enough to be taken for it.
- Before the rules were what they are, the first run took 21 of 2 440
  star trails for objects at 1 to 1.5 degrees a second, and three other
  streaks in frames at rest. Four things were missing: the width of a streak judged
  after the fit and not only by its lit footprint; pixels far off a first
  fit left out of a second; two stars close together, and two trails run
  into one, known by the catalog stars at their ends; and a faint trail
  measured too long, known by the catalog star whose trail it lies along.
- Every star drawn is in the catalog. A real sky has stars below any
  catalog, and two such stars close together, or their trails, would be
  reported as an object.
- The streaks are straight, of even brightness, and drawn with the star
  image of the simulator. A tumbling object, a curved track and a real
  point-spread function are not in the test.

## 34. Which end came first

One frame cannot say which end of a streak the object entered by.
`rso::link` settles it from two frames. `two_frames_settle_the_direction`
makes 1 000 pairs of frames a second apart, each with one or two objects
on great circles at 0.3 to 1.5 degrees a second, half of the pairs with
the camera turning, and with every end displaced by 0.15 pixels of
noise.

| | |
|---|---|
| Objects seen in both frames | 1 495 |
| Observations given an order, over both frames | 2 980 |
| Ordered the wrong way round | 0 |
| Paired with another object | 0 |
| Left without an order by `link` | 6 |

The ends here are computed and then disturbed, not measured in rendered
frames; section 33 measures ends, and this test starts from its accuracy.

## 35. Tracking messages and observation lines

| Format | Test | Result |
|---|---|---|
| CCSDS tracking data message, keyword-value notation | `tdm::tests`, `crates/asterope-py/tests` | A message of two objects reads back field by field: names, times, magnitudes; angles within 1e-9 degrees (0.000004 arcseconds); written again, the same text |
| IOD line | `iod::tests` | A line is laid out column by column as the published description gives it, and its two example lines are read; a line reads back to what the format holds, 0.001 minutes of time in right ascension and 0.0001 degrees in declination (0.9 and 0.36 arcseconds) |
| Text that is not one | `tdm::tests`, `iod::tests` | Truncated, shuffled and overwritten input is refused with an error value, no panic |

No program other than this one read the files. The message was compared
with the CCSDS standard by eye, and the IOD line with its description
and examples.

## 36. World coordinates

`asterope-io` writes the solution as FITS keywords: `TAN` for a
perspective lens, `ARC` for an equidistant one, and the lens distortion
as SIP polynomials. The reverse polynomials (sky to pixel) are the
Brown-Conrady terms themselves; the forward ones (pixel to sky) are
fitted, up to the ninth order. `wcs::tests` compares both with the
camera model over a 21 x 21 grid of the detector:

| Camera | SIP order, forward and reverse | Pixel to sky | Sky to pixel | There and back |
|---|---|---|---|---|
| Pinhole, 11 degrees, 2048 x 1536 | none | 5e-12 px | 7e-12 px | 0 |
| with k1 +0.117 | 3 and 3 | 0.0020 px | 7e-12 px | 0.0020 px |
| with k1 -0.21, k2 +0.4 | 5 and 5 | 0.00008 px | 7e-12 px | 0.00008 px |
| with k1 +0.09 and tangential terms, off-center | 3 and 3 | 0.0015 px | 7e-12 px | 0.0016 px |
| Equidistant, 82 degrees, 1280 x 720 | none | 1e-12 px | 7e-13 px | 0 |
| with k1 -0.13 | 9 and 3 | 0.014 px | 6e-13 px | 0.010 px |
| with k1 and k2 | 9 and 5 | 0.042 px | 6e-13 px | 0.027 px |

The same keywords read by astropy 8 (`crates/asterope-py/tests`, skipped
where astropy is not installed), on a 1280 x 960 detector unless noted,
for the image as shown and as a FITS file stores it:

| Lens | Pixel to sky, astropy against the camera model | Sky to pixel |
|---|---|---|
| 14 degrees, k1 -0.08 | 0.0016 px | 1e-10 px |
| 40 degrees, k1 -0.12, k2 +0.10 | 0.0001 px | 3e-11 px |
| 20 degrees, k1 +0.05 and tangential terms | 0.0065 px | 7e-11 px |
| Equidistant, 88 degrees, k1 -0.13, 1280 x 720 | 0.029 px | 1e-11 px |
| The same lens on 1280 x 960 | 0.149 px | 1e-11 px |
| 14 degrees, no distortion | below 1e-4 px | 1e-10 px |

The last but one row is past what polynomials of the ninth order follow:
in the corners of a 4:3 detector behind the 88 degree lens the forward
polynomials are off by 0.15 pixels. The reverse ones stay exact. The
workbench writes its keywords with this code, and its test compares them
with the camera model to 1e-8 degrees for a lens without distortion.

## 37. A second radial coefficient

When the field of view is fitted, a second radial coefficient is now
tried after the first, and kept only when there are at least 24 matched
stars reaching 0.6 of the way to the corner, the fit improves by more
than the information criterion asks of one more parameter, the radial
law stays monotone over the detector, and no matched star is lost.
Otherwise the result is the one of 0.1.0, bit for bit.

`tests/second_coefficient.rs`, 40 frames each of a 40 degree lens:

| Lens | Frames solved | Given a second coefficient | k1, median | k2, median |
|---|---|---|---|---|
| k1 -0.12 | 40 | 0 | -0.1201 | |
| k1 -0.12, k2 +0.10 | 40 | 40 | -0.1197 | +0.0990 |

On real frames (`crates/asterope-cli/tests/real_frames.rs`, 23 meteor
cameras and 2 star tracker frames, values on record from before the
change): no frame is given a second coefficient, and all 25 rows of
field, k1, pointing, residual, matches and difference at the edge are
the same to the last printed digit before and after. The two frames that
ship with the workbench are unchanged as well.

That includes the cameras whose fitted lens is off by one to two and a
half degrees at the frame edge (US001P, USL003, US000J). On USL003 the
second coefficient lowers the squared residual from 207.54 to 207.29
square pixels, which the criterion counts as worse, not better. Whatever
puts those edges off, it is not a missing second radial term; the
difference at the edge did not change.

## 38. The workbench

What the second version of the workbench added is tested in the browser
(`web/e2e/app.spec.ts`, five scenarios beside the eleven there were) and by
the unit tests of `web/` and of `crates/asterope-wasm`.

| What | Test | Result |
|---|---|---|
| A streak in a real frame | the meteor-camera frame that ships with the workbench, solved with its 82 degree equidistant lens and given an exposure | at least one object reported, drawn, and written as a tracking data message and an IOD line once a time is entered; no file without a time |
| An object through the engine | `a_streak_in_the_frame_is_reported_as_an_object` | a 100 pixel streak drawn into a simulated frame comes back with its ends within a pixel, its rate within 2 %, a magnitude, and a message that reads back |
| The deeper catalog | `the deeper catalog is fetched on request, and its absence is said` | 41 394 stars to V 8.0 after the fetch; with the file missing (HTTP 404) or not a catalog, the 8 870 stars to V 6.5 stay in use and the masthead says so; the frame stays locked through all of it |
| The suites keep their catalog | the worker's second engine | Monte Carlo trials, stress sweeps and replays run on the built-in catalog whatever the benches were given |
| An element set | `mission_follows_a_two_line_element_set`, and in the browser | period 91.6 minutes for the set of the test, the limb 108.5 degrees from straight up all the way round, the boresight's declination within the inclination; a set with a changed digit is refused |
| Several heads | `mission_reports_what_blinds_a_camera_along_an_orbit`, and in the browser | a second head looking down is blinded all the way round and changes no figure of the first; one across the track leaves less time with no head clear |
| A sweep and the benches beside it | `a sweep fills the summary, goes on beside the mission bench, and says what stopped it` | the summary strip fills from a sweep run alone; the sweep goes on while the Mission bench evaluates; a new frame on the Synthetic bench ends it and the suite names that bench |
| The picture of a frame | `the frame is saved as a picture with its layers and telemetry` | 1024 by 1068 pixels for a 1024 frame; the strip under it is ground colour with text; figures and Messier objects change the picture |
| EXIF | `web/src/image/exif.test.ts` | a focal length of 500/10 read as 50 mm in both byte orders; the field from focal length and focal-plane resolution, in centimetres and in inches; the eight orientations turned upright, each against a worked 3 by 2 image |

The module the browser loads:

| | Raw | gzip |
|---|---|---|
| Before the world coordinates moved into it (commit `a7b2b8a`) | 746 614 bytes | 399 815 |
| With world coordinates, SIP and the observation files (`ed9def3`) | 807 920 | 423 840 |
| With streaks, the catalog swap, element sets and several heads | 874 728 | 450 770 |

The workbench writes its world coordinates with the same code as the
command line; the writer it had in TypeScript is gone.

Text colours against the grounds they are written on, by
`npm run contrast`, which reads them from the style sheet (WCAG 2.1 asks
4.5 to 1 of body text):

| Text | on the ground `#0b0c0c` | on a panel `#101212` | on a raised part `#161919` |
|---|---|---|---|
| `--text` | 12.14 | 11.65 | 10.96 |
| `--text-dim` | 6.95 | 6.67 | 6.27 |
| `--text-faint` | 5.16 | 4.95 | 4.66 |
| `--lock` | 11.25 | 10.80 | 10.16 |
| `--warn` | 8.62 | 8.27 | 7.78 |
| `--fault` | 5.68 | 5.45 | 5.13 |
| `--object` | 11.08 | 10.63 | 10.01 |

Before, `--text-faint` stood at 2.65 to 2.94 and `--fault` at 4.06 to
4.50. The check covers the tokens of the style sheet; text drawn on a
canvas uses the same colours by hand and is not read by it.

## Supporting tests

| Property | Test | Result |
|---|---|---|
| Native and WebAssembly agree bit for bit | `parity_digest_matches_the_recorded_value`, `web/src/engine/parity.test.ts` | digest `19664654c34f4e16` on both |
| The pattern table gives the same bits everywhere | `tests/pattern_table.rs`, `pattern_digest_matches_the_recorded_value`, `web/src/engine/parity.test.ts`, `examples/emulated` | digest `58a79687e50eb0ec` natively, in WebAssembly and on the emulated Cortex-M7 |
| Heads, the extended filter, the trail filter and SGP4 give the same bits everywhere | `tests/parity_digests.rs`, `multihead_and_sgp4_digests_match_the_recorded_values`, `web/src/engine/parity.test.ts`, `examples/emulated` | digests `a8af0317c11f1092` and `987bef5f14872c04` natively, in WebAssembly and on the emulated Cortex-M7 |
| Joining heads and the extended filter allocate nothing | `tests/multi_head_memory.rs` | 0 allocations over three attitudes of two heads, filter steps and a gathered frame |
| A changed two-line element set is refused | `a_thousand_sets_with_a_changed_digit_are_refused`, `tle::tests` | 1 000 of 1 000; short, swapped and mismatched lines refused without a panic |
| No panic on hostile input | `tests/robustness.rs`, `fits::tests::survives_corrupted_and_random_files` | 100 000 corrupted catalogs, 100 000 corrupted FITS files, 4 000 arbitrary frames, 3 000 arbitrary sensors, 20 000 degenerate Wahba problems, garbage detections |
| k-vector range equals a brute-force scan | `index::tests::k_vector_range_matches_brute_force` | 10 000 random ranges identical |
| Distortion round trip | `camera::tests::distortion_round_trip_is_sub_nanopixel` | < 1e-9 px |
| Frame and sign conventions | `attitude::angles::tests`, `orion_belt_projects_where_expected`, `web/src/lib/export.test.ts` | north up, east left at roll 0; the keywords the engine writes for the workbench agree with the camera model to 1e-8 degrees |
| Motion blur | `sim::tests::body_rate_smears_stars_without_losing_flux` | flux kept, trail centered, variance grows by L²/12 |
| Catalog reader rejects corruption | `catalog::tests::rejects_corruption_without_panicking` | error values, no panic |
| Same seed, same frame | `sim::tests::same_seed_gives_identical_frames` | bit-identical |
| Scale search and calibration | `scale_search_recovers_an_approximate_field_of_view` | 6 % focal error recovered to 0.005 % |
| Unknown field of view | `unknown_field_of_view_is_found_by_the_ladder` | 17 degree frame found from a 30 degree guess |
| No lock on empty or noise-only frames | `empty_and_noise_only_frames_give_no_solution` | 30 of 30 |
| Serialized index equals the built one | `index::tests::serialized_index_is_searched_in_place`, `tests/flight_assets.rs` | same stars and same 2 000 range results; shipped files reproduce byte for byte |
| Damaged index is refused | `index::tests::damaged_index_bytes_are_rejected` | truncation, magic, version and checksum each reported |
| C interface equals the Rust one | `asterope-ffi/tests/api.rs`, `examples/solve.c` | identical quaternion bits; the C example builds with MSVC `/W4` and with `cc -Wall -Wextra`, and prints the same attitudes as `asterope replay` |
| Command line on real photographs | `asterope solve` on the frames below | same locks, fields and match counts as the browser |
| FITS writer | `fits::tests::encoded_frame_reads_back_unchanged` | round trip exact |
| Whole application | `web/e2e/app.spec.ts` (Playwright) | 16 scenarios in each of three browser engines: lock and slew, loss of lock, sequence tracking, bundled frames with and without a field of view, validation suites, recorded video tracked and exported, design prediction against the simulator, what blinds a camera along an orbit, manual, a mirrored image, a phone-width screen, and the five of section 38 |
| A mirrored frame is refused | `tests/mirrored_image.rs` | 60 of 60 refused; 60 of 60 solved once flipped back |
| Python interface equals the command line | `crates/asterope-py/tests` | 21 tests; the same attitude from the same onboard files; a streak reported with its ends, a tracking message read back, world coordinates against astropy |
| The frames that ship with the workbench stay solved | `crates/asterope-cli/tests/bundled_frames.rs` | the photograph and the meteor-camera frame, solved blind: same lens, field within 0.05 degrees, pointing within 0.02 degrees and no larger residual than on record |
| The C interface keeps to its memory | `asterope-ffi/tests/in_place.rs` under Miri | a tracker made in a caller's buffer, frames, matches, scrub, preprocessing and the argument checks of `asterope_tracker_rso`: no undefined behaviour found |
| The C interface reports a streak | `asterope-ffi/tests/api.rs` | a streak drawn into a solved frame comes back with its ends in pixels and on the sky |
| Real frames stay solved | `crates/asterope-cli/tests/real_frames.rs` | 23 meteor cameras and 2 star tracker frames, solved blind and compared with the values on record; skipped when the frames were not fetched |
| A C program runs the tracker without an allocator | `examples/bare-metal-c` under QEMU | both frames to the build machine's bits |
| Every command in the documentation runs | `scripts/check-doc-commands.mjs` | each `asterope` line of the documents, in order; the onboard files it builds are the shipped ones byte for byte |

**On "panic-free".** The core crates deny `unwrap`, `expect`, `panic!` and
slice indexing through Clippy, and the robustness tests run with overflow
checks on. A check that the compiled WebAssembly contains no panic machinery
at all was planned and dropped: `alloc::Vec` links it for capacity overflow
regardless of what this code does.

## Real cameras

Frames from three kinds of real camera, none of them taken for this
project, solved with `asterope solve` and no field of view given. Each set
comes with something to check the answer against that this software had no
part in.

### Meteor cameras, 88 degree lens (Global Meteor Network, Arizona)

Zenodo record 7904716 (CC BY 4.0): 23 cameras that recorded the same event
on 27 April 2023, each a 1280 x 720 video camera fixed to a building. A
frame here is the `AVEPIXEL` plane of a four-frame file, the mean of 256
video frames (10.24 s at 25 frames per second).

| | Result |
|---|---|
| Cameras solved without a field of view | 23 of 23, in 5 to 6 seconds each |
| Detections matched | 64 to 79 of 80 |
| Lens found | equidistant, 81.1 to 82.7 degrees with `k1` from -0.06 to -0.17 (the network's own calibrations give 88.0 to 89.5 degrees with their distortion model) |

For 21 of the cameras the record holds measurement files in which the
network's calibration assigns a right ascension and declination to pixel
positions along the event's trail. `asterope compare-ecsv` takes the same
pixels through this solution, allows for the sky's rotation between the
frame and each measurement, and reports the angle between the two:

| Median difference at the measured pixels | Cameras |
|---|---|
| under 0.2 degrees (3 pixels) | 11 |
| 0.2 to 0.5 degrees | 6 |
| 0.7 and 1.3 degrees | 2 |
| 2.0 and 2.5 degrees | 2 |

The median over the 21 cameras is 0.18 degrees. The measured pixels lie 7
to 50 degrees off the optical axis, mostly near the frame edge, which is
where a camera model with one distortion coefficient is weakest; the four
larger differences are all 37 degrees or more off axis. A solution that
was wrong would differ by tens of degrees. So the stars are
identified correctly on all 21, and the fitted lens is good to a few
pixels on 17 of them and visibly off toward the edge on four.

These cameras look through the atmosphere, which lifts a star by an
arcminute at 45 degrees of altitude and five at 10, and the solution above
takes no account of it. `compare-ecsv --refraction` moves the catalog stars
to where the atmosphere shows them from each camera's site and time
(Bennett's formula) before solving, and takes the refraction back out of the
sky positions it reports. The median over the 21 cameras goes from 0.183 to
0.184 degrees, and no camera changes by more than 0.07. Refraction is not
what separates the two calibrations; the lens model is.

Six consecutive frames of one camera (US001P, 10.24 s apart), given to
`asterope replay` with the lens found above: one search, then five frames
tracked. The camera looks 4 degrees from the celestial pole and the solved
roll turns by 0.21 degrees in 51 seconds, the sidereal rate.

### Meteor camera, 54 degree lens (Global Meteor Network, Germany)

Zenodo record 6786601 (CC BY 4.0): nine frames of camera DE000C over two
hours of 30 June 2022, with the network's astrometric calibration
(`platepar`).

| | This solution | Network calibration |
|---|---|---|
| Frames solved without a field of view | 8 of 9 | |
| Declination of the frame center | 8.49 to 8.54 degrees | 8.52 degrees |
| Rotation of the frame | 21.63 to 21.66 degrees | 21.86 degrees |
| Scale at the center | 24.0 px per degree (pinhole, 49.9 degrees, `k1` -0.32) | 24.03 px per degree |
| Right ascension between the first two frames, 64.9 minutes apart | 16.26 degrees | 16.27 degrees of sidereal rotation |

The ninth frame is overcast: two stars are visible in it.

### Star tracker test frames, 11 degree field (ESA)

The eight frames of 29 July 2019 that ship with the tetra3 and cedar-solve
star trackers (ESA / Gustav Pettersson, CC BY-SA 3.0 IGO), taken at two
altitudes and four azimuths.

| | Result |
|---|---|
| Frames solved without a field of view | 8 of 8, in 3 to 4 seconds each |
| Field of view found, independently on each frame | 11.428 to 11.445 degrees |
| Stars matched | 9 to 29 |
| Residual | 6 to 11 arcseconds RMS |

Frames taken at the same altitude and at azimuths mirrored about the
meridian must have the same declination. The four such pairs give 11.04
and 11.31, 57.65 and 58.15, 28.94 and 28.94, and 64.20 and 64.22 degrees.

The same eight frames solved by tetra3 itself, with its own centroiding,
pattern database and fit (`crates/asterope-py/examples/compare_tetra3.py`):

| Frame | tetra3: RA, Dec, field | Asterope: RA, Dec, field | Boresights apart | Rolls apart |
|---|---|---|---|---|
| Alt 40, Az -135 | 230.6677°, 11.0356°, 11.424° | 230.6684°, 11.0358°, 11.431° | 2.6″ | 0.001° |
| Alt 40, Az -45 | 172.3688°, 57.6494°, 11.425° | 172.3680°, 57.6491°, 11.430° | 1.9″ | 0.002° |
| Alt 40, Az 135 | 296.7565°, 11.3142°, 11.424° | 296.7567°, 11.3140°, 11.435° | 1.2″ | 0.010° |
| Alt 40, Az 45 | 355.2067°, 58.1531°, 11.422° | 355.2034°, 58.1518°, 11.439° | 7.8″ | 0.002° |
| Alt 60, Az -135 | 240.4642°, 28.9402°, 11.421° | 240.4640°, 28.9408°, 11.433° | 2.2″ | 0.004° |
| Alt 60, Az -45 | 212.2140°, 64.2002°, 11.421° | 212.2133°, 64.2007°, 11.441° | 2.1″ | 0.007° |
| Alt 60, Az 135 | 286.4363°, 28.9445°, 11.419° | 286.4354°, 28.9440°, 11.433° | 3.2″ | 0.000° |
| Alt 60, Az 45 | 314.6939°, 64.2204°, 11.425° | 314.6924°, 64.2243°, 11.436° | 14.1″ | 0.043° |

A pixel of these frames is 40 arcseconds, so the two solvers put the
boresight within a third of a pixel of each other on every frame, with a
median of 2.4 arcseconds. The fields of view differ by 0.1 to 0.2 %;
Asterope fits a radial distortion term together with the field, which moves
the field it reports. The two count roll in opposite senses; the column
compares them after allowing for that. Neither result is the truth, but two
programs that share no code agree.

### What made the wide cameras work

The first attempt solved the 54 degree camera and none of the 88 degree
ones. Three things were missing (`docs/algorithms.md`):

- an equidistant lens model, because a pinhole with a polynomial
  distortion cannot represent a lens that wide;
- a tolerance chosen for that model, since the tolerance meant to absorb
  unknown distortion spans most of a degree at 88 degrees and makes every
  star pattern ambiguous;
- a search over the distortion coefficient that counts matched stars,
  after which the fit no longer stalled with only the central stars
  matched (on one camera matches went from 34 to 74 and the difference at
  the edge from 3.0 to 0.17 degrees).

### Not solved, and not tried

- One frame of camera ES000W (Zenodo 6123485) was taken in evening
  twilight with trees in the corners. It does not solve, and neither does
  the video rendered from that camera's frames.
- Two ESO time-lapse films (section 8).
- **These frames are 10 second means of video, not single video frames,
  and no raw real-time video of the night sky was available under an open
  licence.** What a single 40 ms frame of such a camera would give is not
  measured here.
- No frame from a star tracker in orbit.

## Real photographs
Checked in the browser by dropping each file on the Image bench, once with
the field of view shown and once with "Field of view unknown".

| Image | Field entered | Result | Fitted field | Matches | Without a field of view |
|---|---|---|---|---|---|
| Orion and the Winter Triangle, A. Fujii (ESA/Hubble `heic0206j`), 800 x 600 | 52° | lock | 52.0° | 58 of 80 | lock, 51.8° |
| Big Dipper (`apod4.jpg`, astrometry.net demo set), 719 x 507 | 33° | lock | 33.13° | 71 of 80 | lock, 33.13° |
| Vela supernova remnant (`apod3.jpg`), 800 x 600 | 8° | lock | 8.44° | 25 of 80 | lock, 8.44° |
| Horsehead and Orion's Belt (`apod2.jpg`), 800 x 600 | 7.2° | no lock | | | no lock |
| Cone Nebula (`apod1.jpg`), about 2° | 2° | no lock | | | no lock |
| Illustration of a planet over a star field (`apod5.jpg`), 900 x 675 | 30° | no lock (the guess is wrong) | | | lock, 72.2°, 73 of 80 |

The first image is bundled as an example; the others are not redistributed.

Notes:

- Residuals on photographs are 25-700 arcseconds RMS, that is 0.7-3 pixels.
  They are set by lens distortion and image processing, not by the solver.
- A blind solve takes 2-11 seconds natively for the three frames that lock
  and 15-21 seconds to give up on the three that do not; the browser is
  about twice as slow.
- The Horsehead frame is a narrow field dominated by bright nebulosity, and
  the Cone Nebula field is far too narrow for a V 6.5 catalog. They are
  documented limits, not solved cases.
- The Orion frame carries a watermark whose letters are detected as blobs.
  Ranking pattern candidates by how star-like they are keeps the letters out
  of the search.
- An earlier version of the acceptance test produced a **false lock** on the
  Horsehead frame under loose settings. The multiple-testing correction
  described in `docs/algorithms.md` removed it.
- **A correction.** The illustration was listed here as "painted stars,
  correctly rejected". It does not solve at the 30 degrees that was guessed
  for it, and that was taken for the right answer. Since wide fields
  solve, a search without a field of view locks on it at 72 degrees with
  73 of 80 detections within half a pixel of catalog stars around Orion.
  The background is a real star map: the three bright stars the solution
  places behind the painted planet (Betelgeuse, Alnitak, Mintaka) are
  exactly the bright ones left unmatched, while Rigel, Bellatrix, Saiph,
  Sirius and Aldebaran, outside its disc, are matched. The test set
  therefore holds no image that should be rejected; rejection is covered
  by the empty and noise-only frames of the test suite.
- Three photographs is a small sample. It shows the pipeline works on real
  data at 8, 33 and 52 degrees; it is not a success-rate measurement.

## Timing

Median over 40 frames, 1024 x 1024, default sensor. Native figures are in
`docs/validation-report.md`.

| Stage | Browser (WebAssembly, Edge) |
|---|---|
| Frame synthesis | 29 ms |
| Detection and centroiding | 12.5 ms |
| Identification and attitude | 0.3 ms |

The browser figures were measured with 0.1.0 and not again; natively
detection went from 8.0 ms to 3.9 ms in 0.2.0.

The browser spreads Monte Carlo trials over up to four workers; 100 trials
take about 4 seconds on the development machine.

## Not verified

- The checks of this version were run on one Windows machine, with the
  emulated processor under QEMU on Linux. The GitHub Actions workflow, which
  ran every check of 0.1.0 on Linux, now also tests on macOS on Arm, builds
  with Rust 1.88, runs the C interface under Miri, builds the C firmware
  with the distribution's `arm-none-eabi-gcc` and audits the dependencies;
  those jobs have not run yet, and their first results are not in this
  document.
- The pattern table of section 28 was measured on simulated frames of
  assumed sensors only, with 1 000 attitudes at 2 degrees. It is not part
  of `asterope validate` or of the report that command writes, and the
  workbench does not use it.
- Nothing under `hardware/open-tracker-kit` was bought, printed or
  assembled. Its optical budget is the output of `asterope design` for
  assumed sensors and lenses, its prices were read off shop pages on one
  day, and its baffle was compiled by OpenSCAD for three sets of parameters
  and ray-traced in section by a script that uses the same rule as the CAD
  file. No stray light was measured and the daemon it describes is not
  written.
- The RISC-V build links, with and without an allocator, and has never been
  executed: no RISC-V emulator was installed where the checks ran.
- The real frames under "Real cameras" are not in the repository.
  `node scripts/fetch-real-frames.mjs` fetches one frame of each of the 23
  meteor cameras and the two star tracker frames that could be reached,
  with their checksums, and `crates/asterope-cli/tests/real_frames.rs`
  solves them against the values on record. Where they were not fetched
  the test is skipped, as it is in continuous integration; only the two
  frames that ship with the workbench are tested on every change
  (`crates/asterope-cli/tests/bundled_frames.rs`). Six of the eight star
  tracker frames and the 54 degree camera are not in the set.
- Streaks (section 33) were measured in simulated frames only. The
  meteor-camera frame that ships with the workbench holds a real trail,
  which `asterope solve --exposure` reports, and nothing says where its
  ends truly are. No frame of a satellite with a known orbit was tried,
  and no orbit was determined from a reported observation.
- The end accuracy for a narrow camera (0.8 arcseconds at 4 degrees and
  2048 pixels) is the measured fraction of a pixel times that camera's
  pixel, not a measurement.
- An end of a streak that a star lies on is measured through the star and
  is not flagged. Stars below the catalog are not known to the sorting.
- `rso::link` (section 34) was given ends with noise added, not ends
  measured in frames, and two frames only; it keeps no track over more.
- No other program read the tracking messages or the IOD lines written
  here. An IOD line cannot say where an observer in orbit was.
- The world coordinates were compared with astropy 8 and with no other
  reader. On a 4:3 detector behind the 88 degree lens they are off by
  0.15 pixels in the corners, pixel to sky.
- Miri runs `asterope_tracker_rso` up to a frame that is not solved; the
  measurement of a streak is too slow for it and is tested natively.
- The workbench measures streaks on the Image bench only, with the camera
  taken to be at rest; it does not pair them over frames, and the
  simulator of the Synthetic bench draws no satellite. The one real streak
  it was tried on is the meteor of the bundled frame, whose true ends are
  not known.
- The constellation figures and Messier objects are drawn from positions
  rounded to 0.001 degrees and are a guide to the eye. The figures are one
  author's choice of lines among several in use.
- The Mission bench follows a two-line element set with the near-Earth
  model only, and several heads share one set of exclusion angles. The
  heads of the Mission bench are geometry; no bench joins the attitudes
  of several heads.
- The picture of a frame and the link preview were looked at in three
  browser engines on one machine. How a given site crops the preview was
  not tried.
- The deeper catalog is fetched from the site itself; the workflow that
  builds the site checks that the file is in it, and that workflow has not
  run since.
- Nothing has run on flight hardware or on any microcontroller. The embedded
  build runs under an emulator (section 20), which shows the arithmetic is
  the same and says nothing about time.
- The gyro filters have only seen simulated gyros, and no recorded gyro
  data was used. The extended filter of section 30 was fed a gyro and
  heads drawn from the model it assumes, which checks its arithmetic and
  nothing about a real gyro or a real structure.
- Several heads (section 29) were joined on simulated frames with exact
  mountings, and with a body rate that is constant between two exposures.
  No two real cameras were tried, and joining heads is not part of the
  command line, the C or Python interfaces or the workbench.
- The trail filter (section 31) was measured for rates across the
  boresight on simulated frames. It is not run by `StarTracker` itself,
  and it was not tried on a real trailed frame or for a turn about the
  boresight.
- SGP4 (section 32) covers near-Earth orbits only; the deep-space half is
  not written, and 21 of the 33 published test objects are refused for
  it. The rotation to J2000 was compared with one published example. No
  position was compared with a tracked object.
- The detector flaws of section 15 are models with chosen levels. None was
  fitted to a real detector.
- No raw real-time video of the night sky has been solved. The real frames
  under "Real cameras" are 10 second means of video, plus stills.
- No real lens was calibrated; the calibration is tested on simulated
  measurements only.
- The C example was compiled with MSVC on Windows and with the system
  compiler on Linux, and with nothing else. The C firmware was compiled
  with `arm-none-eabi-gcc` 13.3 and run under QEMU; it has run on no board.
- Miri checked the C interface on a 64 x 64 frame with a few hundred stars,
  which exercises every function that touches the caller's memory. It did
  not run a megapixel frame, which it would take hours over, and it says
  nothing about C code that calls the interface wrongly.
- The dark frame and the bad-pixel list of section 27 are made-up patterns.
  No detector's own were measured.
- The scrub of section 26 was tested by changing bits in copies of the
  tables. No memory was irradiated.
- The photometric constant behind the Design bench is a textbook value and
  was not compared with an instrument.
- The FITS files of one kind of real instrument were read: the four-frame
  files of the Global Meteor Network cameras under "Real cameras". No other
  instrument's files were tried; beyond those the reader is covered by
  generated and corrupted files and by the bundled synthetic frame.
- EXIF field-of-view prefill is unit-tested but was not exercised with a
  camera original.
- The browser checks run in Chromium (Microsoft Edge), Firefox and
  Playwright's WebKit, eleven scenarios each. Recording a sequence as video
  is skipped in WebKit, which has no WebM recorder; Safari itself and any
  phone were not tried. The narrow layout is checked for width only, at
  390 pixels.
- The star-name table was checked against the catalog for existence and
  brightness of all 87 entries and for position of nine of them.

# Changelog

## 0.2.0 (2026-12-15)

The flight core without an allocator, and less than half the work a frame.
Detections and attitudes are the bits of 0.1.0: the recorded digest of the
reference frame did not change, natively, in WebAssembly and on the
emulated Cortex-M7.

### Core

- A frame is solved in memory the caller lends, with no request to an
  allocator: `StarTracker::in_place` and `update_in`, `solve_in`,
  `update_aided_in`; `detect_in`, `identify_in`, `solve_frame_in`. The
  memory is described by `scratch::ScratchLayout` and lent as
  `ScratchParts`. The functions that return vectors run the same code on
  memory that grows, so both give the same bits.
- Without default features the crate needs no allocator at all (feature
  `alloc`, on by default).
- `catalog::CatalogView` reads a catalog in place, giving the stars
  `Catalog::parse` gives bit for bit, also with proper motion and
  aberration; the solver takes either through the `Stars` trait.
- `StarTracker::scrub` and `scrub_step` look the index and the catalog over
  again for bits that changed in memory. `CatalogView::parse_strict` and
  `PairIndex::from_bytes_strict` refuse a file whose header has no check.
- A frame takes 39 % of the instructions it took on an emulated
  Cortex-M7 (44 million against 113 million), by three changes to
  detection that leave every bit as it was: mesh statistics from counts instead of a
  sort, dark pixels passed over with one comparison, and the background
  under a centroid window read from the column table.
- `index::PatternIndex`: a table of four-star patterns for narrow fields
  (`.astp`, `docs/pattern-format.md`), searched in place and without
  working memory of its own. At 4 degrees it locks on 99.20 % of 10 000
  frames in 2.6 MB where the pair index takes 22 MB for 99.58 %; at 2
  degrees with Tycho-2, 98.9 % of 1 000 in 15 MB against 146 MB. No false
  lock in either. `index::Index` is either kind of index, and
  `StarTracker`, `solve_frame`, `lis::identify_with` and the C and Python
  interfaces take both. `asterope build-index --patterns` writes one.
- `multihead::MultiHeadTracker`: up to four heads on one body joined star
  by star into one attitude with a full covariance, in lent memory. Two
  heads at right angles give 0.32 arcseconds about the worst body axis and
  three give 0.21, where one head has 3.28 about its boresight. A head
  whose solution disagrees with the others is left out, and heads that
  expose at different times are carried to one instant by the body rate.
- `filterx::AttitudeFilterX`: the attitude filter with gyro scale factors
  and the mounting of the further heads as optional states, taking star
  fixes with their whole covariance. `filter::AttitudeFilter` is unchanged
  and gives the bits it gave. `GyroAiding::full_covariance` gives the
  six-state filter the whole covariance of a fix as well; off by default.
- `streak::matched_filter` gathers star trails along the motion before
  detection, from a known rate (`trail_at_boresight`) or from the trails
  of the frame (`common_trail`): at 3 degrees a second and 0.1 s, 97.5 %
  and 96.8 % of frames lock against 85.2 %.
- `tle::Tle` reads two-line element sets and refuses one whose checksum
  does not agree; `sgp4::Sgp4` propagates near-Earth orbits, to the last
  printed digit of the published verification positions, and
  `sgp4::teme_to_j2000` turns the result to J2000. Periods of 225 minutes
  or more are refused.
- `asterope_core::parity` holds the computations whose bits are recorded
  under `data/parity/`; the two new digests agree natively, in
  WebAssembly and on the emulated Cortex-M7.
- Feature `ssa`, off by default and not in firmware: `detect::streaks_in`
  measures the long blobs detection drops, each fitted as a segment
  blurred by the star image, and `rso::extract` tells star trails,
  planets and particle tracks from what moved against the stars, which
  it reports with the sky positions of its two ends, a rate and a
  magnitude. `rso::link` settles which end came first from two frames.
  In five runs of 1 000 simulated frames no star trail, planet or
  particle track was taken for an object and 99.3 % of the objects were
  found, their ends to 0.11 pixels RMS apart from seven that a star lay
  on.
- A second radial coefficient is fitted with the field of view when the
  stars ask for it by an information criterion. No frame of the test sets
  does, and they solve to the same values as before.
- `Fit` and `Solution` carry the whole covariance of the attitude
  (`covariance`), and a detection the extent of its trail
  (`BlobShape::trail`).
- `DetectConfig::flight` and `SolverConfig::flight`: settings that bound
  the working memory.
- `preprocess::Preprocess`: a dark frame subtracted and bad pixels replaced
  before detection.
- `StarTracker::set_camera`, for a camera from a calibration.
- Feature `soft-float`, for the interpreter Miri.

### Workbench

- The Image bench measures what crossed the field when it is given the
  exposure time: objects in cyan with the sky position of each end, star
  trails, planets and particle tracks left out, and the positions as a
  tracking data message and IOD lines once the time is entered.
- The catalog to V 8 is fetched on request (1 MB); when it cannot be had
  the built-in one stays and the masthead says why. The validation suites
  keep to the built-in catalog.
- Layers: constellation figures and Messier objects, from sources without
  a copyleft or share-alike licence (`data/PROVENANCE.md`).
- Any frame is saved as a picture with the layers that are on and a strip
  of telemetry.
- Mission bench: the orbit of a two-line element set, followed with SGP4,
  and up to four heads on one body with the share of time none is clear.
- Validation bench: one strip over the suites with what each has shown,
  filled by whichever ran. The Design and Mission benches work on an
  engine of their own and no longer end a running suite; a bench that does
  need the engine ends it, and the suite says which.
- EXIF: a focal length stored as a fraction is read as one (it was read
  as its offset), the field of view also comes from the focal length with
  the focal-plane resolution, and it is scaled to the image width by its
  tangent. An image a browser did not turn upright is turned.
- Text colours stand at least 4.5 to 1 against their grounds
  (`npm run contrast`); the frame has a description for a reader who cannot
  see it. Two layout faults at small sizes are gone: a click on a toggle
  could scroll the page away, and the bar under the frame could push the
  frame over the panel beside it.
- Link previews: Open Graph and Twitter Card tags, with a picture taken
  from the workbench itself.
- Fixed: the second radial coefficient of a tracked frame was read from
  the place of the tracking event.

### Hardware notes

- `hardware/open-tracker-kit`: documents and one CAD file for a camera
  nobody has built, each page marked as not verified on hardware. Two parts
  lists with prices seen on 2026-12-15 (about 90 and about 220 dollars at
  their lowest, not the 80 first hoped for), the prediction of
  `asterope design` for an IMX296 and an OV9281 behind 16 and 25 mm lenses
  with the commands that give it, a draft of a capture-and-solve daemon
  with a packet layout, and `baffle.scad`: a sun baffle from the field of
  view, the lens aperture and an exclusion angle, its vanes placed from the
  ray of light under one vane and the line of sight over the next.
  OpenSCAD compiled it for three sets of parameters and a ray check of its
  section found no path to the lens in one bounce; nothing was printed.

### Library and tools

- C interface: `asterope_tracker_init` builds a tracker in the caller's
  buffer (`asterope_tracker_size` gives the size), and the library builds
  `no_std` and without an allocator with `--no-default-features --features
  bare-metal,panic-halt`. Also `asterope_tracker_scrub`,
  `asterope_tracker_scrub_step`, `asterope_tracker_set_intrinsics`,
  `asterope_preprocess`. `examples/bare-metal-c` is C firmware for a
  Cortex-M7 that runs under QEMU.
- New crate `asterope-catalog` holds the built-in catalog once. The command
  line names it: `asterope build-index --builtin hip65`, `--catalog
  builtin:hip65`, and `asterope catalog --builtin hip65 --out FILE` writes
  it to a file.
- `examples/emulated` also runs without an allocator (`node run.mjs
  --lent`) and counts the parts of a frame (`--stages`).
- `asterope-io` writes and reads CCSDS tracking data messages (`Tdm`) and
  IOD observation lines (`IodObservation`), and writes the world
  coordinates of a solution as FITS keywords (`Wcs`): `TAN` or `ARC` with
  the lens distortion as SIP polynomials, checked against astropy. The
  workbench exports its keywords through this code; they now carry the
  distortion, and an equidistant lens is written as `ARC`.
- `asterope solve --exposure S`, or `asterope rso`, reports what crossed
  the field, with
  `--rate`, `--time`, `--tdm FILE`, `--iod FILE`; `--wcs FILE` writes the
  world coordinates of any solved frame. `--json` gains `k2` and, with an
  exposure, `rso`.
- C interface: `asterope_tracker_rso` and `AsteropeRso` (not in the
  bare-metal build). Python: `Fix.rso`, `write_tdm`, `read_tdm`,
  `wcs_header`, `project`.
- `scripts/fetch-real-frames.mjs` fetches 23 meteor-camera frames and 2
  star tracker frames with their checksums, and
  `crates/asterope-cli/tests/real_frames.rs` solves them against the
  values on record when they are there.
- Tests: the two real frames that ship with the workbench are solved blind
  on every run and compared with the values on record; the C interface runs
  under Miri; every command in the documentation is run.
- Continuous integration also builds with Rust 1.88, tests on macOS on Arm
  and audits the dependencies.

### Breaking

- `AsteropeError` is `#[non_exhaustive]` and has the variants
  `OutOfScratch`, `TleMalformed`, `TleChecksumMismatch`,
  `DeepSpaceUnsupported` and `OrbitDecayed`.
- `lis::Fit`, `lis::Solution`, `detect::BlobShape` and
  `flight::GyroAiding` have a field more each; code that builds them
  field by field needs it.
- `data/hip65.astc` moved to `crates/asterope-catalog/data/hip65.astc`.
- `StarTracker::catalog` returns a `CatalogStore`, which is the decoded
  catalog or one read in place.
- `track::TrackScene` and the functions that took `&Catalog` are generic
  over the `Stars` trait; code that passes a `Catalog` compiles unchanged.
- `StarTracker::index` returns an `index::Index`, and `track::TrackScene`
  holds an `index::IndexRef` (`(&index).into()`).
  The `Stars` trait has a method `records_crc`.
- `asterope_tracker_free` leaves alone a tracker made by
  `asterope_tracker_init`.
- `asterope-io` depends on `asterope-core`.
- `asterope compare-ecsv` prints `k2` after `k1`.
- Web engine: `Intrinsics` has `k2` and `FrameResult` has `wcs`; the
  exported keywords put a string value at column 11, as FITS fixed format
  has it, and `wcsCards` and `wcsPixelToSky` are gone from
  `web/src/lib/export.ts`.

## 0.1.0 (2026-11-24)

First public version.

### Core

- Compact Hipparcos catalog (V <= 6.5, 8 870 stars) with a validating reader.
- Synthetic sensor: pinhole and Brown-Conrady projection, pixel-integrated
  Gaussian PSF, shot and read noise, hot pixels, cosmic rays, stray-light
  gradient, motion blur from the body rate, colour term.
- Detection with a local background mesh, run-based connected components,
  false-star filters and an iterated Gaussian-weighted centroid.
- k-vector pair index and Pyramid identification with whole-field
  verification, a multiple-testing correction and a search budget.
- QUEST, Davenport q-method and Jacobi-SVD solutions of Wahba's problem.
- Focal-length search and calibration for photographs; a ladder of fields
  when the field of view is unknown.
- Frame-to-frame tracker with a rate estimate, coasting and fallback.
- Validation suites: centroid accuracy, Wahba equivalence, lost-in-space
  Monte Carlo, stress sweeps.
- `StarTracker`: camera, catalog, index and tracking state in one object;
  frame in, attitude out.
- Pair index kept in its serialized form (`.asti`) and searched in place, so
  flight software reads it from storage without building or copying it.
  `data/flight-14deg.*` ships one for the reference camera.
- Simulator and validation code behind the `sim` and `validation` features;
  the default build is the flight path.
- Second opinion for doubtful tracked solutions, which stops leftovers of
  the previous frame from holding the lock.
- Registration and stacking of frame sequences.
- Camera calibration from several frames (focal length, principal point,
  `k1 k2 p1 p2`) with parameter uncertainties.
- Stellar aberration and a low-precision Earth velocity.
- Equidistant lens model beside the pinhole; wide lenses are locked from
  the image center outward. Solves real frames of 88 degree meteor cameras.
- FITS image extensions by name, including meteor-network four-frame files.
- Closed-form camera design: limiting magnitude, stars per field, sky
  coverage, accuracy, streak limit.
- Attitude fit weighs each star by the accuracy of its centroid and cuts
  the weight of a star that lies far from its predicted place.
- A solution that explains under half the detections gathers the stars
  again around the attitude found before it is reported.
- Second catalog to V 8 (`data/hip80.astc`, 41 394 stars) for fields down
  to about 4 degrees.
- Tycho-2 stars beside Hipparcos ones (`xtask build-tycho`), and index
  records with 32-bit star positions for catalogs of more than 65 535
  stars; fields down to about 2 degrees.
- Lens and detector flaws in the simulator: vignetting, gain and dark
  patterns, column noise, field-dependent PSF, coma, rolling shutter,
  nonlinearity, blooming.
- Rolling shutter undone in the solver when the rate is known.
- Low-precision Sun, Moon and planets (`solar.rs`), checked against ERFA.
- Attitude filter joining a rate gyro to the star tracker (`filter.rs`),
  and `StarTracker::update_aided` to run the two together.
- Stars drawn into trails by rotation can be kept and centered along
  their length (`DetectConfig::trails`).
- Orbit, pointing profiles and Sun, Earth and Moon exclusion angles
  (`orbit.rs`).
- `examples/emulated`: the flight path run on an emulated Cortex-M7.
- Catalog and index headers carry their own checksum.
- `detect::mirrored` and `asterope solve --mirrored` for images reversed
  by a mirror.
- `DetectConfig::max_runs` bounds the memory detection can take on a
  cluttered frame.
- Python package (`crates/asterope-py`).
- `asterope orbit`: what blinds a camera along an orbit.
- Atmospheric refraction for cameras on the ground (`Catalog::refract`,
  `compare-ecsv --refraction`).

### Interface

- Synthetic, Image and Validation benches.
- Search progress and stop, sequence playback, pipeline-stage isolation.
- Star names, all-sky locator, RA/Dec graticule, residual vectors.
- Export to JSON, CSV, FITS WCS and 16-bit FITS; shareable bench links.
- Bundled example frames.
- Video bench: files and live camera, timeline, sky path, frame stacking,
  attitude log export; the Synthetic bench records sequences as video.
- Design bench with an all-sky coverage map and a simulator check of every
  prediction.
- Manual tab and a one-line statement of what each bench answers.
- Mission bench; lens and detector flaws on the Synthetic bench.
- Mirrored images on the Image bench.
- A single-column layout for narrow screens.
- Runs in Chromium, Firefox and WebKit.

### Library and tools

- `asterope-ffi`: C interface with a generated header, static and shared
  library, and a C example.
- `asterope` command: `solve`, `simulate`, `build-index`, `calibrate`,
  `replay`, `compare-ecsv`, `design`, `validate`.
- `examples/embedded`: bare-metal build for Cortex-M7 and RV32, used to
  measure code size.
- Minimum Rust version 1.88.

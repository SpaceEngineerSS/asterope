//! The star tracker as one object: frames in, attitude out.
//!
//! ```no_run
//! use asterope_core::camera::Camera;
//! use asterope_core::flight::StarTracker;
//!
//! static CATALOG: &[u8] = &[]; // contents of camera.astc
//! static INDEX: &[u8] = &[]; // contents of camera.asti
//!
//! # fn main() -> Result<(), asterope_core::AsteropeError> {
//! let camera = Camera::from_fov(1024, 1024, 14.0_f64.to_radians())?;
//! let mut tracker = StarTracker::from_bytes(camera, CATALOG, INDEX)?;
//! let frame = vec![0u16; 1024 * 1024];
//! let fix = tracker.update(&frame, 0.1)?;
//! if let Some(q) = fix.attitude() {
//!     // q rotates ICRS vectors into the sensor frame, scalar last.
//!     let _ = (q.x, q.y, q.z, q.w);
//! }
//! # Ok(())
//! # }
//! ```
//!
//! Without an allocator the same tracker reads both files in place and
//! works in memory the caller lends it:
//! [`StarTracker::in_place`] and [`StarTracker::update_in`].

use crate::camera::Camera;
#[cfg(feature = "alloc")]
use crate::catalog::Catalog;
use crate::catalog::{CatalogStore, CatalogView, Scrub, ScrubStatus, Stars};
use crate::detect::{detect_in, Frame};
use crate::error::AsteropeError;
use crate::filter::{AttitudeFilter, GyroNoise, Innovation};
use crate::index::Index;
use crate::lis::Fit;
#[cfg(feature = "alloc")]
use crate::lis::Solution;
use crate::math::{Mat3, Quat, Vec3, ARCSEC};
use crate::pipeline::{identify, RollingShutter, Scene, SolverConfig, MAX_PYRAMIDS_PER_FRAME};
use crate::scratch::{Limits, Scratch, ScratchLayout};
use crate::track::{TrackConfig, TrackEvent, TrackScene, Tracker};

/// Result of one frame.
#[cfg(feature = "alloc")]
#[derive(Clone, Debug)]
pub struct Fix {
    pub event: TrackEvent,
    pub solution: Option<Solution>,
    /// Star-like blobs found in the frame.
    pub detections: usize,
    /// Estimated body rate about the sensor axes, radians per second.
    pub body_rate: Vec3,
}

#[cfg(feature = "alloc")]
impl Fix {
    /// Attitude quaternion, ICRS to sensor, scalar last; `None` without a solution.
    pub fn attitude(&self) -> Option<Quat> {
        self.solution.as_ref().map(|s| s.q)
    }
}

/// Result of one frame solved in lent memory. The matched stars of `fit`
/// and the detections stay in the scratch (`Scratch::matches`,
/// `Scratch::detections`).
#[derive(Clone, Copy, Debug)]
pub struct FlightFix {
    pub event: TrackEvent,
    pub fit: Option<Fit>,
    /// Star-like blobs found in the frame.
    pub detections: usize,
    /// Estimated body rate about the sensor axes, radians per second.
    pub body_rate: Vec3,
}

impl FlightFix {
    /// Attitude quaternion, ICRS to sensor, scalar last; `None` without a solution.
    pub fn attitude(&self) -> Option<Quat> {
        self.fit.map(|fit| fit.q)
    }
}

/// A gyro beside the camera: its noise, and how the camera reads out.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GyroAiding {
    pub noise: GyroNoise,
    /// Time between rows of a rolling shutter, seconds; zero for a global
    /// shutter. The gyro's rate is used to undo it.
    pub row_time: f64,
    /// Largest normalized squared residual at which a star fix is taken
    /// into the filter. The default of 30 turns away about one honest fix
    /// in a million and any fix that is wrong by more than a few times the
    /// expected error; a wrong identification is off by thousands.
    pub gate: f64,
    /// A fix that disagrees with the gyro this many times in a row is
    /// believed after all, and the filter starts again from it.
    pub rejections_before_restart: u32,
    /// Give the filter the whole covariance of a star fix instead of its
    /// three sigmas. Off by default, which keeps the results of earlier
    /// versions to the bit.
    pub full_covariance: bool,
}

impl GyroAiding {
    pub fn new(noise: GyroNoise) -> GyroAiding {
        GyroAiding {
            noise,
            row_time: 0.0,
            gate: 30.0,
            rejections_before_restart: 5,
            full_covariance: false,
        }
    }
}

/// Result of one frame with a gyro alongside.
#[cfg(feature = "alloc")]
#[derive(Clone, Debug)]
pub struct AidedFix {
    /// What the camera found in this frame.
    pub fix: Fix,
    /// Filtered attitude at the frame, ICRS to sensor; `None` until the
    /// first star fix.
    pub attitude: Option<Quat>,
    /// One-sigma uncertainty of `attitude` about the sensor axes, radians.
    pub sigma: Vec3,
    /// Estimated gyro bias, rad/s.
    pub gyro_bias: Vec3,
    /// How this frame's star fix sat against the gyro's prediction.
    pub innovation: Option<Innovation>,
}

/// Result of one frame with a gyro alongside, solved in lent memory.
#[derive(Clone, Copy, Debug)]
pub struct AidedFlightFix {
    /// What the camera found in this frame.
    pub fix: FlightFix,
    /// Filtered attitude at the frame, ICRS to sensor; `None` until the
    /// first star fix.
    pub attitude: Option<Quat>,
    /// One-sigma uncertainty of `attitude` about the sensor axes, radians.
    pub sigma: Vec3,
    /// Estimated gyro bias, rad/s.
    pub gyro_bias: Vec3,
    /// How this frame's star fix sat against the gyro's prediction.
    pub innovation: Option<Innovation>,
}

#[derive(Clone, Copy, Debug)]
struct Aided {
    settings: GyroAiding,
    filter: Option<AttitudeFilter>,
    /// Bias-corrected rate from the latest gyro reading.
    rate: Vec3,
    rejections: u32,
}

/// Attitude uncertainty assumed for a first fix that reports none, and the
/// floor under any reported one, radians.
const FIX_SIGMA_FLOOR: f64 = 0.2 * ARCSEC;
const FIRST_FIX_SIGMA: f64 = 60.0 * ARCSEC;
/// Widest window the gyro's prediction is searched in, pixels. Beyond it a
/// pattern search is the safer way to find the stars again.
const MAX_AIDED_WINDOW_PX: f64 = 40.0;
/// Bias of an uncalibrated gyro, rad/s: 0.1 degrees per second.
const INITIAL_BIAS_SIGMA: f64 = 1.745e-3;

/// Progress of a check of the tracker's stored tables that is carried out
/// a piece at a time.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct TableScrub {
    index: Scrub,
    catalog: Scrub,
    index_done: bool,
}

/// Camera, catalog, index, settings and tracking state.
///
/// The index is borrowed, so it can stay in read-only storage. The catalog
/// is decoded into memory once, or with [`StarTracker::in_place`] read
/// where it is as well.
pub struct StarTracker<'a> {
    camera: Camera,
    catalog: CatalogStore<'a>,
    index: Index<'a>,
    solver: SolverConfig,
    track: TrackConfig,
    tracker: Tracker,
    /// Observer velocity over the speed of light already applied to the catalog.
    beta: Vec3,
    aided: Option<Aided>,
    /// Check over a decoded catalog, taken whenever the tracker changed it.
    #[cfg(feature = "alloc")]
    seal: u32,
}

impl<'a> StarTracker<'a> {
    /// Fails with `IndexCatalogMismatch` when the index was not built from
    /// this catalog or from a deeper version of it.
    #[cfg(feature = "alloc")]
    pub fn new(
        camera: Camera,
        catalog: Catalog,
        index: impl Into<Index<'a>>,
    ) -> Result<StarTracker<'a>, AsteropeError> {
        let seal = catalog.seal();
        let mut tracker = StarTracker::bound(camera, CatalogStore::Decoded(catalog), index.into())?;
        tracker.seal = seal;
        Ok(tracker)
    }

    fn bound(
        camera: Camera,
        catalog: CatalogStore<'a>,
        index: Index<'a>,
    ) -> Result<StarTracker<'a>, AsteropeError> {
        let bound = match &index {
            Index::Pairs(pairs) => pairs
                .stars()
                .all(|star| catalog.hip(star.catalog_index as usize) == Some(star.hip)),
            Index::Patterns(patterns) => patterns.catalog_crc() == catalog.records_crc(),
        };
        if !bound || index.star_count() == 0 {
            return Err(AsteropeError::IndexCatalogMismatch);
        }
        Ok(StarTracker {
            camera,
            catalog,
            index,
            solver: SolverConfig::default(),
            track: TrackConfig::default(),
            tracker: Tracker::new(),
            beta: Vec3::ZERO,
            aided: None,
            #[cfg(feature = "alloc")]
            seal: 0,
        })
    }

    /// Builds a tracker from a `.astc` catalog and a `.asti` or `.astp` index. The index
    /// bytes are verified against their checksum and then used in place.
    #[cfg(feature = "alloc")]
    pub fn from_bytes(
        camera: Camera,
        catalog: &[u8],
        index: &'a [u8],
    ) -> Result<StarTracker<'a>, AsteropeError> {
        StarTracker::new(camera, Catalog::parse(catalog)?, Index::from_bytes(index)?)
    }

    /// Builds a tracker that reads both the `.astc` catalog and the `.asti`
    /// or `.astp` index where they are. Both are verified against their checksums,
    /// and files whose headers carry no check of their own are refused.
    /// Nothing is allocated, here or later: frames are solved with
    /// [`StarTracker::update_in`] in memory the caller lends, and the
    /// settings start as [`SolverConfig::flight`].
    pub fn in_place(
        camera: Camera,
        catalog: &'a [u8],
        index: &'a [u8],
    ) -> Result<StarTracker<'a>, AsteropeError> {
        let mut tracker = StarTracker::bound(
            camera,
            CatalogStore::InPlace(CatalogView::parse_strict(catalog)?),
            Index::from_bytes_strict(index)?,
        )?;
        tracker.solver = SolverConfig::flight(&camera);
        Ok(tracker)
    }

    pub fn camera(&self) -> &Camera {
        &self.camera
    }

    /// Replaces the camera by another description of the same detector, as
    /// a calibration gives: focal lengths, principal point, distortion.
    /// Fails with `InvalidCamera` when the frame size differs or a value is
    /// not usable.
    pub fn set_camera(&mut self, camera: Camera) -> Result<(), AsteropeError> {
        let usable = [camera.fx, camera.fy, camera.cx, camera.cy]
            .iter()
            .all(|value| value.is_finite())
            && camera.fx > 0.0
            && camera.fy > 0.0;
        if !usable || camera.width != self.camera.width || camera.height != self.camera.height {
            return Err(AsteropeError::InvalidCamera);
        }
        self.camera = camera;
        Ok(())
    }

    pub fn catalog(&self) -> &CatalogStore<'a> {
        &self.catalog
    }

    pub fn index(&self) -> &Index<'a> {
        &self.index
    }

    pub fn solver(&self) -> &SolverConfig {
        &self.solver
    }

    pub fn set_solver(&mut self, solver: SolverConfig) {
        self.solver = solver;
    }

    pub fn set_track_config(&mut self, track: TrackConfig) {
        self.track = track;
    }

    /// What bounds the working memory of this tracker with its present
    /// settings: every star of the catalog may be looked at around a
    /// candidate attitude, and a leg may bring up as many pairs as lie
    /// within one tolerance of any angle in the index.
    pub fn limits(&self) -> Limits {
        let tolerance = self.solver.tolerance_px * self.camera.pixel_scale();
        // A pattern table is searched without working memory of its own.
        let (index_stars, links) = match &self.index {
            // A leg is looked up one tolerance either way; the hair more
            // covers the rounding of the two ends of that span.
            Index::Pairs(pairs) => (
                pairs.star_count(),
                2 * pairs.most_pairs_within(2.0 * tolerance + 1e-12),
            ),
            Index::Patterns(_) => (0, 0),
        };
        Limits {
            index_stars,
            field_stars: self.catalog.len(),
            links,
            rejected: 64,
        }
    }

    /// The memory [`StarTracker::update_in`] needs with the present
    /// settings and `limits`.
    pub fn scratch_layout(&self, limits: &Limits) -> ScratchLayout {
        ScratchLayout::new(
            self.camera.width,
            self.camera.height,
            &self.solver.detect,
            limits,
        )
    }

    /// Corrects for stellar aberration at the observer's velocity relative
    /// to the solar-system barycenter, km/s in the ICRS axes: the Earth's
    /// velocity (`ephem::earth_velocity_km_s`) plus the orbital velocity.
    /// Solved attitudes then refer to the ICRS axes instead of the apparent
    /// sky, a difference of up to 25 arcseconds. Call it again when the
    /// velocity has changed noticeably; a low Earth orbit turns its 5
    /// arcseconds around every orbit.
    pub fn set_velocity(&mut self, velocity_km_s: Vec3) {
        let beta = crate::ephem::beta(velocity_km_s);
        match &mut self.catalog {
            CatalogStore::InPlace(view) => view.aberrate(beta),
            #[cfg(feature = "alloc")]
            CatalogStore::Decoded(catalog) => {
                catalog.aberrate(beta - self.beta);
                self.seal = catalog.seal();
            }
        }
        self.beta = beta;
    }

    /// Looks over the stored index and catalog for bits that have changed
    /// since the tracker was built, as radiation changes them: the index
    /// and a catalog read in place against the checks in their files, a
    /// decoded catalog against the check taken when it was last written.
    /// The error says which table no longer agrees.
    pub fn scrub(&self) -> Result<(), AsteropeError> {
        self.index.scrub()?;
        match &self.catalog {
            CatalogStore::InPlace(view) => view.scrub(),
            #[cfg(feature = "alloc")]
            CatalogStore::Decoded(catalog) => {
                if catalog.seal() == self.seal {
                    Ok(())
                } else {
                    Err(AsteropeError::CatalogChecksumMismatch)
                }
            }
        }
    }

    /// [`StarTracker::scrub`] a piece at a time, to fit between frames:
    /// reads up to `budget` bytes and returns `None` while the pass is
    /// unfinished, then its outcome, after which the next call starts a new
    /// pass. A decoded catalog is checked whole in the last step.
    pub fn scrub_step(
        &self,
        state: &mut TableScrub,
        budget: usize,
    ) -> Option<Result<(), AsteropeError>> {
        if !state.index_done {
            match self.index.scrub_step(&mut state.index, budget) {
                ScrubStatus::Pending => return None,
                ScrubStatus::Corrupt => {
                    *state = TableScrub::default();
                    return Some(Err(AsteropeError::IndexChecksumMismatch));
                }
                ScrubStatus::Clean => {
                    state.index_done = true;
                    return None;
                }
            }
        }
        let outcome = match &self.catalog {
            CatalogStore::InPlace(view) => match view.scrub_step(&mut state.catalog, budget) {
                ScrubStatus::Pending => return None,
                ScrubStatus::Corrupt => Err(AsteropeError::CatalogChecksumMismatch),
                ScrubStatus::Clean => Ok(()),
            },
            #[cfg(feature = "alloc")]
            CatalogStore::Decoded(catalog) => {
                if catalog.seal() == self.seal {
                    Ok(())
                } else {
                    Err(AsteropeError::CatalogChecksumMismatch)
                }
            }
        };
        *state = TableScrub::default();
        Some(outcome)
    }

    /// Forgets the tracked attitude; the next frame starts with a search.
    pub fn reset(&mut self) {
        self.tracker.reset();
        if let Some(aided) = &mut self.aided {
            aided.filter = None;
            aided.rejections = 0;
        }
    }

    pub fn is_tracking(&self) -> bool {
        self.tracker.is_tracking()
    }

    /// Turns on gyro aiding. Feed readings with [`StarTracker::gyro`] and
    /// frames with [`StarTracker::update_aided`].
    pub fn enable_gyro(&mut self, settings: GyroAiding) {
        self.aided = Some(Aided {
            settings,
            filter: None,
            rate: Vec3::ZERO,
            rejections: 0,
        });
    }

    /// Takes a gyro reading that covers the `dt` seconds since the previous
    /// one (rad/s about the sensor axes). Call it for every reading; the
    /// frames come in between with [`StarTracker::update_aided`].
    pub fn gyro(&mut self, reading: Vec3, dt: f64) {
        if let Some(aided) = &mut self.aided {
            match &mut aided.filter {
                Some(filter) => {
                    filter.propagate(reading, dt);
                    aided.rate = filter.rate(reading);
                }
                None => aided.rate = reading,
            }
        }
    }

    /// Processes a frame taken at the time of the latest gyro reading. The
    /// gyro's attitude is the prediction the frame is solved from, its rate
    /// undoes a rolling shutter, and the star fix corrects the gyro. Without
    /// [`StarTracker::enable_gyro`] this is [`StarTracker::update`] with no
    /// motion assumed.
    #[cfg(feature = "alloc")]
    pub fn update_aided(&mut self, pixels: &[u16]) -> Result<AidedFix, AsteropeError> {
        let mut scratch = Scratch::growing();
        let aided = self.update_aided_in(pixels, &mut scratch)?;
        Ok(AidedFix {
            fix: fix_from(&aided.fix, &scratch),
            attitude: aided.attitude,
            sigma: aided.sigma,
            gyro_bias: aided.gyro_bias,
            innovation: aided.innovation,
        })
    }

    /// [`StarTracker::update_aided`] in the memory of `scratch` and nowhere
    /// else.
    pub fn update_aided_in(
        &mut self,
        pixels: &[u16],
        scratch: &mut Scratch,
    ) -> Result<AidedFlightFix, AsteropeError> {
        let Some(mut aided) = self.aided else {
            let fix = self.update_in(pixels, 0.0, scratch)?;
            return Ok(AidedFlightFix {
                attitude: fix.attitude(),
                sigma: Vec3::ZERO,
                gyro_bias: Vec3::ZERO,
                innovation: None,
                fix,
            });
        };
        detect_in(&self.frame(pixels)?, &self.solver.detect, scratch)?;
        let detections = scratch.detections().len();
        let solver = SolverConfig {
            rolling: (aided.settings.row_time > 0.0 && aided.filter.is_some()).then_some(
                RollingShutter {
                    row_time: aided.settings.row_time,
                    rate: aided.rate,
                },
            ),
            ..self.solver
        };
        // The gyro carries the attitude through a frame without stars, so
        // the tracker need not coast: when the prediction finds nothing it
        // searches at once. The window for the prediction is opened to
        // three sigma of what the filter says it knows.
        let mut track = TrackConfig {
            max_misses: 0,
            ..self.track
        };
        if let Some(filter) = &aided.filter {
            self.tracker.prime(filter.attitude(), aided.rate);
            let sigma = filter.attitude_sigma();
            let three_sigma_px =
                3.0 * sigma.x.max(sigma.y).max(sigma.z) / self.camera.pixel_scale();
            track.window_px = track.window_px.max(three_sigma_px).min(MAX_AIDED_WINDOW_PX);
        }
        let scene = TrackScene {
            camera: &self.camera,
            index: (&self.index).into(),
            catalog: &self.catalog,
            config: &solver,
            track: &track,
        };
        let update = self.tracker.update_in(&scene, 0.0, scratch)?;

        let mut innovation = None;
        if let Some(solution) = &update.fit {
            let sigma = solution.sigma.map_or(
                Vec3::new(FIRST_FIX_SIGMA, FIRST_FIX_SIGMA, FIRST_FIX_SIGMA),
                |s| Vec3::new(s.about_x, s.about_y, s.about_boresight),
            );
            let variance = |s: f64| s.max(FIX_SIGMA_FLOOR) * s.max(FIX_SIGMA_FLOOR);
            let diagonal = Mat3::diagonal(Vec3::new(
                variance(sigma.x),
                variance(sigma.y),
                variance(sigma.z),
            ));
            let floor = FIX_SIGMA_FLOOR * FIX_SIGMA_FLOOR;
            let covariance = match solution.covariance {
                // The floor is added where the three sigmas are raised to it.
                Some(whole) if aided.settings.full_covariance => {
                    whole.add(&Mat3::diagonal(Vec3::new(
                        (floor - whole.r0.x).max(0.0),
                        (floor - whole.r1.y).max(0.0),
                        (floor - whole.r2.z).max(0.0),
                    )))
                }
                _ => diagonal,
            };
            let start = |q: Quat| {
                AttitudeFilter::new(
                    q,
                    sigma.x.max(sigma.y).max(sigma.z).max(FIX_SIGMA_FLOOR),
                    INITIAL_BIAS_SIGMA,
                    aided.settings.noise,
                )
            };
            match &mut aided.filter {
                None => aided.filter = Some(start(solution.q)),
                Some(filter) => {
                    innovation = filter.update(solution.q, &covariance, aided.settings.gate);
                    if innovation.is_some_and(|i| i.accepted) {
                        aided.rejections = 0;
                    } else {
                        aided.rejections += 1;
                        if aided.rejections >= aided.settings.rejections_before_restart {
                            aided.filter = Some(start(solution.q));
                            aided.rejections = 0;
                        }
                    }
                }
            }
        }
        self.aided = Some(aided);
        let filter = aided.filter;
        Ok(AidedFlightFix {
            fix: FlightFix {
                event: update.event,
                fit: update.fit,
                detections,
                body_rate: aided.rate,
            },
            attitude: filter.map(|f| f.attitude()),
            sigma: filter.map_or(Vec3::ZERO, |f| f.attitude_sigma()),
            gyro_bias: filter.map_or(Vec3::ZERO, |f| f.bias()),
            innovation,
        })
    }

    fn frame<'p>(&self, pixels: &'p [u16]) -> Result<Frame<'p>, AsteropeError> {
        Frame::new(self.camera.width, self.camera.height, pixels)
    }

    /// Processes the frame taken `dt` seconds after the previous one:
    /// solved from the predicted attitude when one is known, by a
    /// lost-in-space search otherwise. `pixels` is row-major, top row first.
    #[cfg(feature = "alloc")]
    pub fn update(&mut self, pixels: &[u16], dt: f64) -> Result<Fix, AsteropeError> {
        let mut scratch = Scratch::growing();
        let fix = self.update_in(pixels, dt, &mut scratch)?;
        Ok(fix_from(&fix, &scratch))
    }

    /// [`StarTracker::update`] in the memory of `scratch` and nowhere else.
    /// The matched stars of the fix are then in `Scratch::matches` and the
    /// detections in `Scratch::detections`. Fails with `OutOfScratch` when
    /// the memory is smaller than the frame needs
    /// ([`StarTracker::scratch_layout`]).
    pub fn update_in(
        &mut self,
        pixels: &[u16],
        dt: f64,
        scratch: &mut Scratch,
    ) -> Result<FlightFix, AsteropeError> {
        detect_in(&self.frame(pixels)?, &self.solver.detect, scratch)?;
        let detections = scratch.detections().len();
        let scene = TrackScene {
            camera: &self.camera,
            index: (&self.index).into(),
            catalog: &self.catalog,
            config: &self.solver,
            track: &self.track,
        };
        let update = self.tracker.update_in(&scene, dt, scratch)?;
        Ok(FlightFix {
            event: update.event,
            fit: update.fit,
            detections,
            body_rate: self.tracker.rate(),
        })
    }

    /// [`StarTracker::update_in`] for a frame whose attitude and rate are
    /// predicted from elsewhere, as another camera on the same body gives
    /// them: solved from the prediction when the stars are where it says,
    /// by a search at once when they are not.
    pub(crate) fn update_from_in(
        &mut self,
        pixels: &[u16],
        attitude: Quat,
        rate: Vec3,
        scratch: &mut Scratch,
    ) -> Result<FlightFix, AsteropeError> {
        detect_in(&self.frame(pixels)?, &self.solver.detect, scratch)?;
        let detections = scratch.detections().len();
        self.tracker.prime(attitude, rate);
        let track = TrackConfig {
            max_misses: 0,
            ..self.track
        };
        let scene = TrackScene {
            camera: &self.camera,
            index: (&self.index).into(),
            catalog: &self.catalog,
            config: &self.solver,
            track: &track,
        };
        let update = self.tracker.update_in(&scene, 0.0, scratch)?;
        if let Some(fit) = &update.fit {
            // A step of no duration measures no rate; the given one stands.
            self.tracker.prime(fit.q, rate);
        }
        Ok(FlightFix {
            event: update.event,
            fit: update.fit,
            detections,
            body_rate: rate,
        })
    }

    /// Solves one frame on its own by a lost-in-space search, leaving the
    /// tracking state untouched.
    #[cfg(feature = "alloc")]
    pub fn solve(&self, pixels: &[u16]) -> Result<Fix, AsteropeError> {
        let mut scratch = Scratch::growing();
        let fix = self.solve_in(pixels, &mut scratch)?;
        Ok(fix_from(&fix, &scratch))
    }

    /// [`StarTracker::solve`] in the memory of `scratch` and nowhere else.
    pub fn solve_in(
        &self,
        pixels: &[u16],
        scratch: &mut Scratch,
    ) -> Result<FlightFix, AsteropeError> {
        detect_in(&self.frame(pixels)?, &self.solver.detect, scratch)?;
        let (detections, mut work) = scratch.split();
        let scene = Scene {
            camera: &self.camera,
            index: (&self.index).into(),
            catalog: &self.catalog,
            config: &self.solver,
        };
        let lis = identify(detections, &scene, 0, MAX_PYRAMIDS_PER_FRAME, &mut work)?;
        Ok(FlightFix {
            event: if lis.fit.is_some() {
                TrackEvent::Acquired
            } else {
                TrackEvent::Lost
            },
            fit: lis.fit,
            detections: detections.len(),
            body_rate: Vec3::ZERO,
        })
    }
}

#[cfg(feature = "alloc")]
fn fix_from(fix: &FlightFix, scratch: &Scratch) -> Fix {
    Fix {
        event: fix.event,
        solution: fix.fit.map(|fit| Solution::new(&fit, scratch.matches())),
        detections: fix.detections,
        body_rate: fix.body_rate,
    }
}

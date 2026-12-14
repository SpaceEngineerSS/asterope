//! Python interface to the Asterope star tracker.
//!
//! Frames are two-dimensional `numpy` arrays of `uint16`, row-major with the
//! top row first. Angles cross the boundary in degrees, except residuals and
//! uncertainties, which are in arcseconds.

use asterope_core::calib::solve_unknown_fov;
use asterope_core::camera::{Camera, Distortion, Projection};
use asterope_core::catalog::{Catalog, Designation};
use asterope_core::detect::{detect, streaks_in, Frame, Streak, StreakConfig};
use asterope_core::filter::GyroNoise;
use asterope_core::flight::{Fix as CoreFix, FlightFix, GyroAiding, StarTracker as CoreTracker};
use asterope_core::index::{Index, PairIndex};
use asterope_core::lis::Solution;
use asterope_core::math::{Mat3, Quat, Vec3, ARCSEC, DEG};
use asterope_core::pipeline::SolverConfig;
use asterope_core::rso::{
    extract, radec, star_positions, zero_point, RsoConfig, RsoObservation, RsoScene,
};
use asterope_core::scratch::Scratch;
use asterope_core::sim::SensorModel;
use asterope_core::track::TrackEvent;
use asterope_core::AsteropeError;
use asterope_io::{AngleObservation, Tdm, TdmSegment, UtcTime, Wcs};
use numpy::{PyArray2, PyReadonlyArray2, PyUntypedArrayMethods};
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;

/// The Hipparcos stars to V 6.5, built into the module.
static CATALOG: &[u8] = asterope_catalog::HIP65;

fn invalid(error: AsteropeError) -> PyErr {
    PyValueError::new_err(format!("{error:?}"))
}

fn pixels<'a>(frame: &'a PyReadonlyArray2<'_, u16>) -> PyResult<(u32, u32, &'a [u16])> {
    let [height, width] = [frame.shape()[0], frame.shape()[1]];
    let data = frame
        .as_slice()
        .map_err(|_| PyValueError::new_err("the frame must be a C-contiguous uint16 array"))?;
    Ok((width as u32, height as u32, data))
}

fn camera_for(
    width: u32,
    height: u32,
    fov_deg: f64,
    k1: f64,
    equidistant: bool,
) -> PyResult<Camera> {
    let mut camera = if equidistant {
        Camera::from_fov_equidistant(width, height, fov_deg * DEG)
    } else {
        Camera::from_fov(width, height, fov_deg * DEG)
    }
    .map_err(invalid)?;
    camera.distortion = Distortion {
        k1,
        ..camera.distortion
    };
    Ok(camera)
}

/// Something that moved against the stars during the exposure.
#[pyclass(get_all, frozen)]
#[derive(Clone)]
struct Rso {
    /// (ra, dec) of the two ends of the streak, degrees, ICRS. One frame
    /// does not say which end came first.
    ends_deg: ((f64, f64), (f64, f64)),
    /// (ra, dec) at the middle of the exposure, degrees.
    middle_deg: (f64, f64),
    /// False for a single frame: either end may be the first.
    direction_known: bool,
    /// Rate against the stars, arcseconds per second.
    rate_arcsec_s: f64,
    /// From the matched stars of the same frame; None without them.
    magnitude: Option<f64>,
    snr: f64,
    /// (x, y) of the two ends in the frame, pixels.
    ends_px: ((f64, f64), (f64, f64)),
}

/// What an exposure time adds to a solved frame.
struct Exposure {
    seconds: f64,
    rate: Option<Vec3>,
    jd_tt: Option<f64>,
}

impl Exposure {
    fn new(
        seconds: Option<f64>,
        rate_deg_s: Option<(f64, f64, f64)>,
        jd_tt: Option<f64>,
    ) -> PyResult<Option<Exposure>> {
        match seconds {
            None => Ok(None),
            Some(seconds) if seconds > 0.0 && seconds.is_finite() => Ok(Some(Exposure {
                seconds,
                rate: rate_deg_s.map(|(x, y, z)| Vec3::new(x, y, z).scale(DEG)),
                jd_tt,
            })),
            Some(_) => Err(PyValueError::new_err(
                "the exposure is in seconds, above zero",
            )),
        }
    }
}

/// The objects of a frame whose detection and matches are in `scratch`.
fn objects(
    frame: &Frame,
    tracker: &CoreTracker<'static>,
    attitude: Quat,
    exposure: &Exposure,
    scratch: &Scratch,
) -> PyResult<Vec<Rso>> {
    const MOST: usize = 64;
    let mut streaks = [Streak::default(); MOST];
    let measured = streaks_in(
        frame,
        &tracker.solver().detect,
        &StreakConfig::default(),
        scratch,
        &mut streaks,
    )
    .map_err(invalid)?;
    let mut field = vec![(0.0, 0.0); 4096];
    let stars = star_positions(tracker.catalog(), tracker.camera(), attitude, &mut field)
        .map_err(invalid)?;
    let scene = RsoScene {
        camera: tracker.camera(),
        attitude,
        body_rate: exposure.rate,
        exposure: exposure.seconds,
        time: 0.0,
        jd_tt: exposure.jd_tt,
        observer_km: Vec3::ZERO,
        zero_point: zero_point(scratch.matches(), scratch.detections()),
        field: field.get(..stars).unwrap_or(&[]),
    };
    let blank = RsoObservation {
        ends: [Vec3::Z; 2],
        ends_if_reversed: [Vec3::Z; 2],
        middle: Vec3::Z,
        direction_known: false,
        rate: 0.0,
        mag: None,
        snr: 0.0,
        time: 0.0,
        exposure: 0.0,
        ends_px: [(0.0, 0.0); 2],
    };
    let mut found = [blank; MOST];
    let stats = extract(
        streaks.get(..measured.found).unwrap_or(&[]),
        &scene,
        &RsoConfig::default(),
        &mut found,
    );
    let degrees = |direction: Vec3| {
        let (ra, dec) = radec(direction);
        (ra / DEG, dec / DEG)
    };
    Ok(found
        .iter()
        .take(stats.objects)
        .map(|object| Rso {
            ends_deg: (degrees(object.ends[0]), degrees(object.ends[1])),
            middle_deg: degrees(object.middle),
            direction_known: object.direction_known,
            rate_arcsec_s: object.rate / ARCSEC,
            magnitude: object.mag,
            snr: object.snr,
            ends_px: (object.ends_px[0], object.ends_px[1]),
        })
        .collect())
}

/// One matched star.
#[pyclass(get_all, frozen)]
#[derive(Clone)]
struct Match {
    /// Position of the star in the frame's list of detections.
    detection: u32,
    /// "HIP 27989" or "TYC 1-2-3".
    star: String,
    magnitude: f64,
    residual_arcsec: f64,
}

/// What one frame gave.
#[pyclass(get_all, frozen)]
struct Fix {
    /// A solution was found.
    locked: bool,
    /// "acquired", "tracked", "coasting" or "lost".
    event: &'static str,
    /// (x, y, z, w): ICRS to sensor, scalar last. None without a solution.
    quaternion: Option<(f64, f64, f64, f64)>,
    ra_deg: Option<f64>,
    dec_deg: Option<f64>,
    roll_deg: Option<f64>,
    matches: Vec<Match>,
    rms_arcsec: Option<f64>,
    /// One sigma about the sensor x and y axes and the boresight.
    sigma_arcsec: Option<(f64, f64, f64)>,
    /// Bound on the probability that the solution is a coincidence.
    chance_probability: Option<f64>,
    detections: usize,
    /// Body rate about the sensor axes, degrees per second.
    body_rate_deg_s: (f64, f64, f64),
    /// What moved against the stars; empty unless the frame was given
    /// with its exposure.
    rso: Vec<Rso>,
}

fn event_name(event: TrackEvent) -> &'static str {
    match event {
        TrackEvent::Acquired => "acquired",
        TrackEvent::Tracked => "tracked",
        TrackEvent::Coasting => "coasting",
        TrackEvent::Lost => "lost",
    }
}

fn fix_from(event: TrackEvent, solution: Option<&Solution>, detections: usize, rate: Vec3) -> Fix {
    let tuple = |q: Quat| (q.x, q.y, q.z, q.w);
    Fix {
        locked: solution.is_some(),
        event: event_name(event),
        quaternion: solution.map(|s| tuple(s.q)),
        ra_deg: solution.map(|s| s.pointing.ra / DEG),
        dec_deg: solution.map(|s| s.pointing.dec / DEG),
        roll_deg: solution.map(|s| s.pointing.roll / DEG),
        matches: solution
            .map(|s| {
                s.matches
                    .iter()
                    .map(|m| Match {
                        detection: m.detection,
                        star: Designation::of(m.hip).to_string(),
                        magnitude: m.mag,
                        residual_arcsec: m.residual_arcsec,
                    })
                    .collect()
            })
            .unwrap_or_default(),
        rms_arcsec: solution.map(|s| s.rms_arcsec),
        sigma_arcsec: solution.and_then(|s| s.sigma).map(|s| {
            (
                s.about_x / ARCSEC,
                s.about_y / ARCSEC,
                s.about_boresight / ARCSEC,
            )
        }),
        chance_probability: solution.map(|s| s.chance_probability),
        detections,
        body_rate_deg_s: (rate.x / DEG, rate.y / DEG, rate.z / DEG),
        rso: Vec::new(),
    }
}

fn fix_of(fix: &CoreFix) -> Fix {
    fix_from(
        fix.event,
        fix.solution.as_ref(),
        fix.detections,
        fix.body_rate,
    )
}

/// A camera with its catalog and pair index, and the state that carries a
/// solution from one frame to the next.
#[pyclass]
struct StarTracker {
    inner: CoreTracker<'static>,
    width: u32,
    height: u32,
}

impl StarTracker {
    fn checked<'a>(&self, frame: &'a PyReadonlyArray2<'_, u16>) -> PyResult<&'a [u16]> {
        let (width, height, data) = pixels(frame)?;
        if (width, height) != (self.width, self.height) {
            return Err(PyValueError::new_err(format!(
                "the frame is {width} x {height}, the camera {} x {}",
                self.width, self.height
            )));
        }
        Ok(data)
    }

    /// The fix of a frame solved in `scratch`, with its objects.
    fn with_objects(
        &self,
        data: &[u16],
        fix: &FlightFix,
        exposure: &Exposure,
        scratch: &Scratch,
    ) -> PyResult<Fix> {
        let solution = fix.fit.map(|fit| Solution::new(&fit, scratch.matches()));
        let mut out = fix_from(fix.event, solution.as_ref(), fix.detections, fix.body_rate);
        if let Some(attitude) = fix.attitude() {
            let frame = Frame::new(self.width, self.height, data).map_err(invalid)?;
            out.rso = objects(&frame, &self.inner, attitude, exposure, scratch)?;
        }
        Ok(out)
    }
}

#[pymethods]
impl StarTracker {
    /// A tracker for a camera of the given size and horizontal field of
    /// view. The built-in catalog is used unless `catalog` gives the bytes
    /// of another `.astc` file; the pair index is built here, which takes
    /// a moment. `saturation` is the largest value the sensor delivers.
    #[new]
    #[pyo3(signature = (width, height, fov_deg, *, k1=0.0, equidistant=false, catalog=None, stars_per_field=25.0, saturation=4095, trails=false))]
    #[allow(clippy::too_many_arguments)]
    fn new(
        width: u32,
        height: u32,
        fov_deg: f64,
        k1: f64,
        equidistant: bool,
        catalog: Option<&[u8]>,
        stars_per_field: f64,
        saturation: u16,
        trails: bool,
    ) -> PyResult<StarTracker> {
        let camera = camera_for(width, height, fov_deg, k1, equidistant)?;
        let catalog = Catalog::parse(catalog.unwrap_or(CATALOG)).map_err(invalid)?;
        let index =
            PairIndex::for_camera(&catalog, &camera, stars_per_field, 4.0).map_err(invalid)?;
        let mut inner = CoreTracker::new(camera, catalog, index).map_err(invalid)?;
        let mut solver = SolverConfig::default();
        solver.detect.saturation = saturation;
        solver.detect.trails = trails;
        inner.set_solver(solver);
        Ok(StarTracker {
            inner,
            width,
            height,
        })
    }

    /// A tracker from the bytes of an onboard catalog and index, as written
    /// by `asterope build-index`.
    #[staticmethod]
    #[pyo3(signature = (width, height, fov_deg, catalog, index, *, k1=0.0, equidistant=false))]
    fn from_bytes(
        width: u32,
        height: u32,
        fov_deg: f64,
        catalog: &[u8],
        index: &[u8],
        k1: f64,
        equidistant: bool,
    ) -> PyResult<StarTracker> {
        let camera = camera_for(width, height, fov_deg, k1, equidistant)?;
        let catalog = Catalog::parse(catalog).map_err(invalid)?;
        let index = Index::from_bytes(index).map_err(invalid)?.into_owned();
        Ok(StarTracker {
            inner: CoreTracker::new(camera, catalog, index).map_err(invalid)?,
            width,
            height,
        })
    }

    /// Solves one frame on its own, by a lost-in-space search. With
    /// `exposure` in seconds the streaks of the frame are measured too and
    /// `Fix.rso` lists those that moved against the stars; `rate_deg_s` is
    /// the body rate about the sensor axes when the camera turned, and
    /// `jd_tt` the Julian date, which places the planets and the Moon.
    #[pyo3(signature = (frame, *, exposure=None, rate_deg_s=None, jd_tt=None))]
    fn solve(
        &self,
        frame: PyReadonlyArray2<'_, u16>,
        exposure: Option<f64>,
        rate_deg_s: Option<(f64, f64, f64)>,
        jd_tt: Option<f64>,
    ) -> PyResult<Fix> {
        let data = self.checked(&frame)?;
        let Some(exposure) = Exposure::new(exposure, rate_deg_s, jd_tt)? else {
            return self
                .inner
                .solve(data)
                .map(|fix| fix_of(&fix))
                .map_err(invalid);
        };
        let mut scratch = Scratch::growing();
        let fix = self.inner.solve_in(data, &mut scratch).map_err(invalid)?;
        self.with_objects(data, &fix, &exposure, &scratch)
    }

    /// Processes the frame taken `dt` seconds after the previous one:
    /// tracked from the last solution when there is one. `exposure`,
    /// `rate_deg_s` and `jd_tt` as for `solve`.
    #[pyo3(signature = (frame, dt, *, exposure=None, rate_deg_s=None, jd_tt=None))]
    fn update(
        &mut self,
        frame: PyReadonlyArray2<'_, u16>,
        dt: f64,
        exposure: Option<f64>,
        rate_deg_s: Option<(f64, f64, f64)>,
        jd_tt: Option<f64>,
    ) -> PyResult<Fix> {
        let data = self.checked(&frame)?;
        let Some(exposure) = Exposure::new(exposure, rate_deg_s, jd_tt)? else {
            return self
                .inner
                .update(data, dt)
                .map(|fix| fix_of(&fix))
                .map_err(invalid);
        };
        let mut scratch = Scratch::growing();
        let fix = self
            .inner
            .update_in(data, dt, &mut scratch)
            .map_err(invalid)?;
        self.with_objects(data, &fix, &exposure, &scratch)
    }

    /// Forgets the tracked attitude.
    fn reset(&mut self) {
        self.inner.reset();
    }

    /// Corrects for stellar aberration at this velocity relative to the
    /// solar-system barycenter, km/s in the ICRS axes.
    fn set_velocity(&mut self, velocity_km_s: (f64, f64, f64)) {
        let (x, y, z) = velocity_km_s;
        self.inner.set_velocity(Vec3::new(x, y, z));
    }

    /// Turns on gyro aiding. The random walks are in degrees per root
    /// second and degrees per second per root second; `row_time` is the
    /// rolling-shutter delay between rows in seconds, zero for a global
    /// shutter.
    #[pyo3(signature = (angle_random_walk, rate_random_walk, *, row_time=0.0))]
    fn enable_gyro(&mut self, angle_random_walk: f64, rate_random_walk: f64, row_time: f64) {
        self.inner.enable_gyro(GyroAiding {
            row_time,
            ..GyroAiding::new(GyroNoise {
                angle_random_walk: angle_random_walk * DEG,
                rate_random_walk: rate_random_walk * DEG,
            })
        });
    }

    /// Takes a gyro reading in degrees per second about the sensor axes,
    /// covering the `dt` seconds since the previous one.
    fn gyro(&mut self, rate_deg_s: (f64, f64, f64), dt: f64) {
        let (x, y, z) = rate_deg_s;
        self.inner.gyro(Vec3::new(x, y, z).scale(DEG), dt);
    }

    /// Processes a frame taken at the time of the latest gyro reading.
    /// Returns the frame's own fix, the filtered quaternion (None before
    /// the first star fix), its one-sigma uncertainty in arcseconds and the
    /// estimated gyro bias in degrees per second.
    #[allow(clippy::type_complexity)]
    fn update_aided(
        &mut self,
        frame: PyReadonlyArray2<'_, u16>,
    ) -> PyResult<(
        Fix,
        Option<(f64, f64, f64, f64)>,
        (f64, f64, f64),
        (f64, f64, f64),
    )> {
        let data = self.checked(&frame)?;
        let aided = self.inner.update_aided(data).map_err(invalid)?;
        let per = |v: Vec3, unit: f64| (v.x / unit, v.y / unit, v.z / unit);
        Ok((
            fix_of(&aided.fix),
            aided.attitude.map(|q| (q.x, q.y, q.z, q.w)),
            per(aided.sigma, ARCSEC),
            per(aided.gyro_bias, DEG),
        ))
    }
}

/// A photograph solved without knowing its field of view.
#[pyclass(get_all, frozen)]
struct ImageFix {
    fix: Py<Fix>,
    /// Horizontal field of view found, degrees.
    fov_deg: f64,
    k1: f64,
    /// The lens maps angle, not its tangent, to distance from the center.
    equidistant: bool,
}

/// Solves a photograph of the night sky whose field of view is not known:
/// fields from 6 to 100 degrees are tried, those nearest `hint_fov_deg`
/// first, and the lens is fitted. `catalog` gives the bytes of another
/// `.astc` file.
#[pyfunction]
#[pyo3(signature = (frame, *, hint_fov_deg=20.0, catalog=None))]
fn solve_image(
    py: Python<'_>,
    frame: PyReadonlyArray2<'_, u16>,
    hint_fov_deg: f64,
    catalog: Option<&[u8]>,
) -> PyResult<ImageFix> {
    let (width, height, data) = pixels(&frame)?;
    let catalog = Catalog::parse(catalog.unwrap_or(CATALOG)).map_err(invalid)?;
    let solver = SolverConfig::photograph();
    let view = Frame::new(width, height, data).map_err(invalid)?;
    let detected = detect(&view, &solver.detect).map_err(invalid)?;
    let found = solve_unknown_fov(
        &detected.detections,
        (width, height),
        &catalog,
        &solver,
        hint_fov_deg * DEG,
        (25.0, 4.0),
    )
    .map_err(invalid)?;
    let event = if found.lis.solution.is_some() {
        TrackEvent::Acquired
    } else {
        TrackEvent::Lost
    };
    let fix = fix_from(
        event,
        found.lis.solution.as_ref(),
        detected.detections.len(),
        Vec3::ZERO,
    );
    Ok(ImageFix {
        fix: Py::new(py, fix)?,
        fov_deg: found.camera.fov_x() / DEG,
        k1: found.camera.distortion.k1,
        equidistant: found.camera.projection == Projection::Equidistant,
    })
}

/// Renders the sky a camera would see at a pointing: a `uint16` frame from
/// the simulator's default 12-bit sensor. For trying the solver without a
/// camera.
#[pyfunction]
#[pyo3(signature = (width, height, fov_deg, ra_deg, dec_deg, roll_deg=0.0, *, seed=0, exposure=0.1, rate_deg_s=(0.0, 0.0, 0.0)))]
#[allow(clippy::too_many_arguments)]
fn simulate<'py>(
    py: Python<'py>,
    width: u32,
    height: u32,
    fov_deg: f64,
    ra_deg: f64,
    dec_deg: f64,
    roll_deg: f64,
    seed: u64,
    exposure: f64,
    rate_deg_s: (f64, f64, f64),
) -> PyResult<Bound<'py, PyArray2<u16>>> {
    let camera = Camera::from_fov(width, height, fov_deg * DEG).map_err(invalid)?;
    let catalog = Catalog::parse(CATALOG).map_err(invalid)?;
    let attitude =
        asterope_core::attitude::attitude_from_radec_roll(asterope_core::attitude::RaDecRoll {
            ra: ra_deg * DEG,
            dec: dec_deg * DEG,
            roll: roll_deg * DEG,
        });
    let sensor = SensorModel {
        exposure,
        body_rate: Vec3::new(rate_deg_s.0, rate_deg_s.1, rate_deg_s.2).scale(DEG),
        ..SensorModel::default()
    };
    let image = asterope_core::sim::simulate(catalog.stars(), &attitude, &camera, &sensor, seed)
        .map_err(invalid)?;
    let rows: Vec<Vec<u16>> = image
        .pixels
        .chunks(width as usize)
        .map(<[u16]>::to_vec)
        .collect();
    PyArray2::from_vec2(py, &rows).map_err(|error| PyValueError::new_err(error.to_string()))
}

fn utc(stamp: &str) -> PyResult<UtcTime> {
    UtcTime::parse(stamp)
        .ok_or_else(|| PyValueError::new_err("the time is UTC as YYYY-MM-DDThh:mm:ss[.fff]"))
}

/// A CCSDS tracking data message (KVN) of right ascension and declination.
/// `tracks` is a list of (object name, observations) and each observation
/// (time, ra_deg, dec_deg, magnitude or None), with the time in UTC as
/// "YYYY-MM-DDThh:mm:ss.fff". Angles are written in the EME2000 frame as
/// they come: the ICRS axes differ from it by 0.02 arcseconds.
#[pyfunction]
#[pyo3(signature = (tracks, *, created, sensor="STATION", originator="ASTEROPE"))]
#[allow(clippy::type_complexity)]
fn write_tdm(
    tracks: Vec<(String, Vec<(String, f64, f64, Option<f64>)>)>,
    created: &str,
    sensor: &str,
    originator: &str,
) -> PyResult<String> {
    let segments = tracks
        .into_iter()
        .map(|(object, observations)| {
            Ok(TdmSegment {
                sensor: sensor.to_string(),
                object,
                observations: observations
                    .into_iter()
                    .map(|(time, ra_deg, dec_deg, mag)| {
                        Ok(AngleObservation {
                            time: utc(&time)?,
                            ra_deg,
                            dec_deg,
                            mag,
                        })
                    })
                    .collect::<PyResult<_>>()?,
            })
        })
        .collect::<PyResult<_>>()?;
    Ok(Tdm {
        originator: originator.to_string(),
        created: utc(created)?,
        segments,
    }
    .text())
}

/// The tracks of a tracking data message written by `write_tdm`, in the
/// same shape.
#[pyfunction]
#[allow(clippy::type_complexity)]
fn read_tdm(text: &str) -> PyResult<Vec<(String, Vec<(String, f64, f64, Option<f64>)>)>> {
    let message = Tdm::parse(text).map_err(|error| PyValueError::new_err(format!("{error:?}")))?;
    Ok(message
        .segments
        .into_iter()
        .map(|segment| {
            let observations = segment
                .observations
                .iter()
                .map(|o| (o.time.text(), o.ra_deg, o.dec_deg, o.mag))
                .collect();
            (segment.object, observations)
        })
        .collect())
}

fn lens(
    width: u32,
    height: u32,
    fov_deg: f64,
    distortion: (f64, f64, f64, f64),
    equidistant: bool,
) -> PyResult<Camera> {
    let (k1, k2, p1, p2) = distortion;
    let mut camera = camera_for(width, height, fov_deg, k1, equidistant)?;
    camera.distortion = Distortion {
        k2,
        p1,
        p2,
        ..camera.distortion
    };
    Ok(camera)
}

fn attitude_of(quaternion: (f64, f64, f64, f64)) -> PyResult<Mat3> {
    let (x, y, z, w) = quaternion;
    Quat::new(x, y, z, w)
        .normalized()
        .map(|q| q.to_matrix())
        .ok_or_else(|| PyValueError::new_err("the quaternion has no length"))
}

/// FITS world-coordinate keywords of a camera with the attitude
/// `quaternion` (as in `Fix.quaternion`): TAN for a perspective lens, ARC
/// for an equidistant one, the distortion as SIP polynomials. Rows are
/// counted from the top unless `bottom_first`, the order of a FITS file.
#[pyfunction]
#[pyo3(signature = (width, height, fov_deg, quaternion, *, k1=0.0, k2=0.0, p1=0.0, p2=0.0, equidistant=false, bottom_first=false))]
#[allow(clippy::too_many_arguments)]
fn wcs_header(
    width: u32,
    height: u32,
    fov_deg: f64,
    quaternion: (f64, f64, f64, f64),
    k1: f64,
    k2: f64,
    p1: f64,
    p2: f64,
    equidistant: bool,
    bottom_first: bool,
) -> PyResult<String> {
    let camera = lens(width, height, fov_deg, (k1, k2, p1, p2), equidistant)?;
    let wcs = Wcs::new(&camera, &attitude_of(quaternion)?)
        .ok_or_else(|| PyValueError::new_err("this lens cannot be written as SIP polynomials"))?;
    Ok(if bottom_first {
        wcs.bottom_first(height).text()
    } else {
        wcs.text()
    })
}

/// Where the camera model itself puts the sky position (ra, dec, degrees):
/// (x, y) in pixels from the top left, the first pixel's center at (0, 0).
/// None behind the camera.
#[pyfunction]
#[pyo3(signature = (width, height, fov_deg, quaternion, ra_deg, dec_deg, *, k1=0.0, k2=0.0, p1=0.0, p2=0.0, equidistant=false))]
#[allow(clippy::too_many_arguments)]
fn project(
    width: u32,
    height: u32,
    fov_deg: f64,
    quaternion: (f64, f64, f64, f64),
    ra_deg: f64,
    dec_deg: f64,
    k1: f64,
    k2: f64,
    p1: f64,
    p2: f64,
    equidistant: bool,
) -> PyResult<Option<(f64, f64)>> {
    let camera = lens(width, height, fov_deg, (k1, k2, p1, p2), equidistant)?;
    let (ra, dec) = (ra_deg * DEG, dec_deg * DEG);
    let sky = Vec3::new(dec.cos() * ra.cos(), dec.cos() * ra.sin(), dec.sin());
    Ok(camera.project(attitude_of(quaternion)?.mul_vec(sky)))
}

#[pymodule]
fn asterope(module: &Bound<'_, PyModule>) -> PyResult<()> {
    module.add("__version__", env!("CARGO_PKG_VERSION"))?;
    module.add_class::<StarTracker>()?;
    module.add_class::<Fix>()?;
    module.add_class::<Match>()?;
    module.add_class::<Rso>()?;
    module.add_class::<ImageFix>()?;
    module.add_function(wrap_pyfunction!(solve_image, module)?)?;
    module.add_function(wrap_pyfunction!(simulate, module)?)?;
    module.add_function(wrap_pyfunction!(write_tdm, module)?)?;
    module.add_function(wrap_pyfunction!(read_tdm, module)?)?;
    module.add_function(wrap_pyfunction!(wcs_header, module)?)?;
    module.add_function(wrap_pyfunction!(project, module)?)?;
    Ok(())
}

//! End-to-end frame solving: detection, identification, attitude.

#[cfg(feature = "alloc")]
use alloc::vec::Vec;

use crate::camera::Camera;
use crate::catalog::Stars;
#[cfg(feature = "alloc")]
use crate::detect::{detect, DetectOutput};
use crate::detect::{detect_in, DetectConfig, DetectStats, Detection, Frame};
use crate::error::AsteropeError;
use crate::index::IndexRef;
use crate::lis::{reweigh, search, LisConfig, LisFit};
#[cfg(feature = "alloc")]
use crate::lis::{LisOutput, Solution};
use crate::math::Vec3;
use crate::scratch::{Scratch, Store, Work};

/// Search budget for one frame, counted across every candidate focal length.
pub const MAX_PYRAMIDS_PER_FRAME: u32 = 2000;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SolverConfig {
    pub detect: DetectConfig,
    /// Tolerance on inter-star distances, pixels.
    pub tolerance_px: f64,
    /// Radius for associating detections with predicted stars, pixels.
    pub match_radius_px: f64,
    pub pattern_stars: usize,
    pub max_triads: usize,
    pub min_matches: usize,
    pub max_chance_probability: f64,
    /// Weigh each star by the expected accuracy of its centroid when
    /// fitting the attitude, instead of counting every star equally.
    pub weighted: bool,
    /// Readout of a rolling shutter to undo, when the rate is known.
    pub rolling: Option<RollingShutter>,
}

/// A rolling shutter reads the rows one after another, so in a rotating
/// camera each row shows a slightly different attitude. With the rate
/// known, from a gyro or from the frames before, every star can be moved to
/// where it stood when the middle row was read.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RollingShutter {
    /// Time between consecutive rows, seconds.
    pub row_time: f64,
    /// Angular rate of the sensor about its own axes, radians per second.
    pub rate: Vec3,
}

impl Default for SolverConfig {
    fn default() -> Self {
        SolverConfig {
            detect: DetectConfig::default(),
            tolerance_px: 0.75,
            match_radius_px: 1.5,
            pattern_stars: 14,
            max_triads: 2000,
            min_matches: 5,
            max_chance_probability: 1e-3,
            weighted: true,
            rolling: None,
        }
    }
}

impl SolverConfig {
    /// Settings for a tracker that works in lent memory: the defaults, with
    /// the detection bounded as `DetectConfig::flight` bounds it.
    pub fn flight(camera: &Camera) -> SolverConfig {
        SolverConfig {
            detect: DetectConfig::flight(camera.width, camera.height),
            ..SolverConfig::default()
        }
    }

    /// Settings for photographs and video instead of tracker frames: the
    /// full 16-bit range, larger and softer star images, more pattern stars.
    /// The tolerances suit a narrow field; `calib::auto_tolerances` gives
    /// the values for a particular camera.
    pub fn photograph() -> SolverConfig {
        SolverConfig {
            detect: DetectConfig {
                cell_size: 64,
                peak_sigma: 8.0,
                min_area: 5,
                max_area: 3000,
                max_elongation: 3.0,
                saturation: u16::MAX,
                max_detections: 80,
                ..DetectConfig::default()
            },
            tolerance_px: 2.0,
            match_radius_px: 2.8,
            pattern_stars: 18,
            // The lens model of a photograph is fitted, not known, and its
            // error grows with the brightness-independent distance from the
            // center, so signal-to-noise says little about a star's error.
            weighted: false,
            ..SolverConfig::default()
        }
    }

    pub fn lis_config<C: Stars>(
        &self,
        camera: &Camera,
        catalog: &C,
        prior_pyramids: u32,
        pyramid_cap: u32,
    ) -> LisConfig {
        let scale = camera.pixel_scale();
        LisConfig {
            tolerance: self.tolerance_px * scale,
            match_radius: self.match_radius_px * scale,
            pattern_stars: self.pattern_stars,
            max_triads: self.max_triads,
            min_matches: self.min_matches,
            max_chance_probability: self.max_chance_probability,
            prior_pyramids,
            max_pyramids: pyramid_cap,
            field_radius: camera.half_diagonal(),
            field_solid_angle: camera.solid_angle(),
            verify_mag_limit: catalog.mag_limit(),
        }
    }
}

#[cfg(feature = "alloc")]
pub fn detection_vectors(camera: &Camera, detections: &[Detection]) -> Vec<Vec3> {
    detections
        .iter()
        .map(|d| camera.unproject(d.x, d.y))
        .collect()
}

impl SolverConfig {
    /// Sensor-frame directions of the detections, referred to the instant
    /// the middle row was read when a rolling shutter is to be undone. In
    /// the sensor frame a star moves at `-rate x direction`, so a star read
    /// `delay` late is put back by `rate x direction * delay`.
    #[cfg(feature = "alloc")]
    pub fn vectors(&self, camera: &Camera, detections: &[Detection]) -> Vec<Vec3> {
        let mut out = Store::grown();
        match self.vectors_in(camera, detections, &mut out) {
            Ok(()) => out.as_slice().to_vec(),
            // Memory that grows is never refused.
            Err(_) => Vec::new(),
        }
    }

    pub(crate) fn vectors_in(
        &self,
        camera: &Camera,
        detections: &[Detection],
        out: &mut Store<Vec3>,
    ) -> Result<(), AsteropeError> {
        out.clear();
        let Some(RollingShutter { row_time, rate }) = self.rolling else {
            for d in detections {
                out.push(camera.unproject(d.x, d.y))?;
            }
            return Ok(());
        };
        let middle = 0.5 * (f64::from(camera.height) - 1.0);
        for d in detections {
            let seen = camera.unproject(d.x, d.y);
            let delay = (d.y - middle) * row_time;
            out.push(
                (seen + rate.cross(seen).scale(delay))
                    .normalized()
                    .unwrap_or(seen),
            )?;
        }
        Ok(())
    }
}

/// Identifies detections with a known camera. `prior_pyramids` is the number
/// of pyramids already verified for the same frame with other cameras; the
/// search stops once the running total would exceed `pyramid_cap`.
#[cfg(feature = "alloc")]
pub fn identify_detections<'i, C: Stars>(
    detections: &[Detection],
    camera: &Camera,
    index: impl Into<IndexRef<'i>>,
    catalog: &C,
    config: &SolverConfig,
    prior_pyramids: u32,
    pyramid_cap: u32,
) -> LisOutput {
    let mut scratch = Scratch::growing();
    let (_, mut work) = scratch.split();
    let scene = Scene {
        camera,
        index: index.into(),
        catalog,
        config,
    };
    match identify(detections, &scene, prior_pyramids, pyramid_cap, &mut work) {
        Ok(found) => LisOutput {
            solution: found
                .fit
                .map(|fit| Solution::new(&fit, work.solve.matches.as_slice())),
            triads_tested: found.triads_tested,
            pyramids_tested: found.pyramids_tested,
        },
        // Memory that grows is never refused.
        Err(_) => LisOutput::default(),
    }
}

/// Camera, index, catalog and settings of one identification.
pub(crate) struct Scene<'a, C> {
    pub camera: &'a Camera,
    pub index: IndexRef<'a>,
    pub catalog: &'a C,
    pub config: &'a SolverConfig,
}

/// The pattern search and the weighted refit, in lent memory.
pub(crate) fn identify<C: Stars>(
    detections: &[Detection],
    scene: &Scene<C>,
    prior_pyramids: u32,
    pyramid_cap: u32,
    work: &mut Work,
) -> Result<LisFit, AsteropeError> {
    let Scene {
        camera,
        index,
        catalog,
        config,
    } = *scene;
    config.vectors_in(camera, detections, &mut work.frame.bodies)?;
    let bodies = work.frame.bodies.as_slice();
    let mut found = search(
        bodies,
        index,
        catalog,
        &config.lis_config(camera, catalog, prior_pyramids, pyramid_cap),
        work.search,
        work.solve,
    )?;
    if config.weighted {
        if let Some(fit) = &mut found.fit {
            centroid_weights_in(detections, &mut work.frame.weights)?;
            reweigh(
                fit,
                work.solve.matches.as_mut_slice(),
                bodies,
                catalog,
                work.frame.weights.as_slice(),
                work.fit,
            )?;
        }
    }
    Ok(found)
}

impl<C> Clone for Scene<'_, C> {
    fn clone(&self) -> Self {
        *self
    }
}

impl<C> Copy for Scene<'_, C> {}

/// Centroid error of a star that is not limited by noise, pixels: what
/// pixel sampling leaves at high signal (section 1 of `docs/validation.md`).
const CENTROID_FLOOR_PX: f64 = 0.03;
/// Centroid error assumed for a saturated star, pixels.
const SATURATED_CENTROID_PX: f64 = 0.3;

/// Inverse variance of each centroid, in pixels^-2. The noise part is the
/// width of the star image over its signal-to-noise ratio.
#[cfg(feature = "alloc")]
pub fn centroid_weights(detections: &[Detection]) -> Vec<f64> {
    detections.iter().map(centroid_weight).collect()
}

fn centroid_weight(d: &Detection) -> f64 {
    let noise = if d.snr > 0.0 {
        d.sigma.max(0.5) / d.snr
    } else {
        1.0
    };
    let floor = if d.saturated {
        SATURATED_CENTROID_PX
    } else {
        CENTROID_FLOOR_PX
    };
    1.0 / (floor * floor + noise * noise)
}

pub(crate) fn centroid_weights_in(
    detections: &[Detection],
    out: &mut Store<f64>,
) -> Result<(), AsteropeError> {
    out.clear();
    for d in detections {
        out.push(centroid_weight(d))?;
    }
    Ok(())
}

#[cfg(feature = "alloc")]
#[derive(Clone, Debug)]
pub struct FrameResult {
    pub detect: DetectOutput,
    pub lis: LisOutput,
}

#[cfg(feature = "alloc")]
pub fn solve_frame<'i, C: Stars>(
    frame: &Frame,
    camera: &Camera,
    index: impl Into<IndexRef<'i>>,
    catalog: &C,
    config: &SolverConfig,
) -> Result<FrameResult, AsteropeError> {
    if frame.width() != camera.width as usize || frame.height() != camera.height as usize {
        return Err(AsteropeError::InvalidFrame);
    }
    let detect = detect(frame, &config.detect)?;
    let lis = identify_detections(
        &detect.detections,
        camera,
        index,
        catalog,
        config,
        0,
        MAX_PYRAMIDS_PER_FRAME,
    );
    Ok(FrameResult { detect, lis })
}

/// What a frame solved in lent memory gave. The detections and the matched
/// stars are in the scratch (`Scratch::detections`, `Scratch::matches`).
#[derive(Clone, Copy, Debug)]
pub struct FrameFit {
    pub detect: DetectStats,
    pub lis: LisFit,
}

/// Solves one frame in the memory of `scratch` and nowhere else.
pub fn solve_frame_in<'i, C: Stars>(
    frame: &Frame,
    camera: &Camera,
    index: impl Into<IndexRef<'i>>,
    catalog: &C,
    config: &SolverConfig,
    scratch: &mut Scratch,
) -> Result<FrameFit, AsteropeError> {
    if frame.width() != camera.width as usize || frame.height() != camera.height as usize {
        return Err(AsteropeError::InvalidFrame);
    }
    let detect = detect_in(frame, &config.detect, scratch)?;
    let (detections, mut work) = scratch.split();
    let scene = Scene {
        camera,
        index: index.into(),
        catalog,
        config,
    };
    let lis = identify(detections, &scene, 0, MAX_PYRAMIDS_PER_FRAME, &mut work)?;
    Ok(FrameFit { detect, lis })
}

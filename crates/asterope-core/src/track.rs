//! Frame-to-frame tracking: once an attitude is known, the next frame is
//! solved from its prediction instead of a lost-in-space search.

use crate::camera::Camera;
use crate::catalog::Stars;
use crate::detect::Detection;
use crate::error::AsteropeError;
use crate::index::PairIndex;
#[cfg(feature = "alloc")]
use crate::lis::Solution;
use crate::lis::{prior_fit, reweigh, Fit, StarMatch};
use crate::math::{atan2, cos, sin, Quat, Vec3};
use crate::pipeline::{centroid_weights_in, identify, Scene, SolverConfig, MAX_PYRAMIDS_PER_FRAME};
use crate::scratch::Scratch;
use crate::scratch::Work;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TrackConfig {
    /// Radius around a predicted star position searched for its detection, pixels.
    pub window_px: f64,
    /// Consecutive frames without a solution tolerated before a new
    /// lost-in-space search.
    pub max_misses: u32,
    /// A solution from the prediction is checked by a pattern search when it
    /// keeps less than this fraction of the previous frame's matches.
    pub min_match_fraction: f64,
    /// A solution from the prediction is checked by a pattern search when it
    /// matches less than this fraction of the brightest detections (the
    /// `pattern_stars` a search would use). Leftovers of the previous frame
    /// (image lag, video compression) sit exactly where a stationary
    /// prediction expects stars; the true stars are then the brighter,
    /// unmatched ones.
    pub min_bright_fraction: f64,
}

impl Default for TrackConfig {
    fn default() -> Self {
        TrackConfig {
            window_px: 12.0,
            max_misses: 3,
            min_match_fraction: 0.5,
            min_bright_fraction: 0.5,
        }
    }
}

/// Everything a tracking step needs besides the detections.
pub struct TrackScene<'a, C> {
    pub camera: &'a Camera,
    pub index: &'a PairIndex<'a>,
    pub catalog: &'a C,
    pub config: &'a SolverConfig,
    pub track: &'a TrackConfig,
}

impl<C> Clone for TrackScene<'_, C> {
    fn clone(&self) -> Self {
        *self
    }
}

impl<C> Copy for TrackScene<'_, C> {}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TrackEvent {
    /// Solved by a lost-in-space search.
    Acquired,
    /// Solved from the predicted attitude.
    Tracked,
    /// No solution this frame; the prediction is carried forward.
    Coasting,
    /// No solution and no usable prediction.
    Lost,
}

#[cfg(feature = "alloc")]
#[derive(Clone, Debug)]
pub struct TrackUpdate {
    pub event: TrackEvent,
    pub solution: Option<Solution>,
    /// Pattern-search effort spent on this frame (zero while tracking).
    pub triads_tested: u32,
    pub pyramids_tested: u32,
}

/// A tracking step in lent memory; the matched stars of `fit` are in
/// `Scratch::matches`.
#[derive(Clone, Copy, Debug)]
pub struct TrackFit {
    pub event: TrackEvent,
    pub fit: Option<Fit>,
    /// Pattern-search effort spent on this frame (zero while tracking).
    pub triads_tested: u32,
    pub pyramids_tested: u32,
}

/// Rotation of the sensor frame by the rotation vector `theta` (radians,
/// sensor axes), as an attitude quaternion increment: `q_new = delta * q_old`.
pub fn rotation_increment(theta: Vec3) -> Quat {
    let angle = theta.norm();
    match theta.normalized() {
        Some(axis) => Quat::from_parts(axis.scale(sin(0.5 * angle)), cos(0.5 * angle)),
        None => Quat::IDENTITY,
    }
}

/// Attitude after rotating for `dt` seconds at a constant body rate (rad/s).
pub fn propagate(q: Quat, body_rate: Vec3, dt: f64) -> Quat {
    (rotation_increment(body_rate.scale(dt)) * q)
        .normalized()
        .unwrap_or(q)
        .canonical()
}

/// Mean body rate (rad/s) that carries attitude `from` to `to` in `dt` seconds.
pub fn rate_between(from: Quat, to: Quat, dt: f64) -> Vec3 {
    if !(dt > 0.0) {
        return Vec3::ZERO;
    }
    let delta = (to * from.conjugate()).canonical();
    let vector = delta.vector();
    let angle = 2.0 * atan2(vector.norm(), delta.w);
    vector
        .normalized()
        .map_or(Vec3::ZERO, |axis| axis.scale(angle / dt))
}

#[derive(Clone, Debug, Default)]
pub struct Tracker {
    attitude: Option<Quat>,
    rate: Vec3,
    /// The rate comes from two solved frames rather than the zero default.
    rate_known: bool,
    misses: u32,
    /// Stars matched in the last solved frame.
    matches: usize,
}

impl Tracker {
    pub fn new() -> Tracker {
        Tracker::default()
    }

    pub fn reset(&mut self) {
        *self = Tracker::default();
    }

    /// Estimated body rate in radians per second.
    pub fn rate(&self) -> Vec3 {
        self.rate
    }

    pub fn is_tracking(&self) -> bool {
        self.attitude.is_some()
    }

    /// Replaces the prediction for the next frame with an attitude and a
    /// rate known from elsewhere, such as a gyro. The next `update` should
    /// then be given a `dt` of zero.
    pub fn prime(&mut self, attitude: Quat, rate: Vec3) {
        self.attitude = Some(attitude);
        self.rate = rate;
        self.rate_known = true;
    }

    /// A solution from the prediction that should not be accepted without a
    /// second opinion from a pattern search.
    fn is_suspect(
        &self,
        matches: &[StarMatch],
        detections: &[Detection],
        config: &SolverConfig,
        track: &TrackConfig,
    ) -> bool {
        let matched = matches.len() as f64;
        let brightest = detections.len().min(config.pattern_stars);
        let bright_matched = matches
            .iter()
            .filter(|m| (m.detection as usize) < brightest)
            .count() as f64;
        matched < track.min_match_fraction * self.matches as f64
            || bright_matched < track.min_bright_fraction * brightest as f64
    }

    fn follow(&mut self, prior: Quat, fit: Fit, dt: f64) -> TrackFit {
        self.rate = rate_between(prior, fit.q, dt);
        self.rate_known = true;
        self.attitude = Some(fit.q);
        self.misses = 0;
        self.matches = fit.matches;
        TrackFit {
            event: TrackEvent::Tracked,
            fit: Some(fit),
            triads_tested: 0,
            pyramids_tested: 0,
        }
    }

    /// Processes the detections of the frame taken `dt` seconds after the
    /// previous one.
    #[cfg(feature = "alloc")]
    pub fn update<C: Stars>(
        &mut self,
        detections: &[Detection],
        scene: &TrackScene<C>,
        dt: f64,
    ) -> TrackUpdate {
        let mut scratch = Scratch::growing();
        let (_, mut work) = scratch.split();
        match self.step(detections, scene, dt, &mut work) {
            Ok(step) => TrackUpdate {
                event: step.event,
                solution: step
                    .fit
                    .map(|fit| Solution::new(&fit, work.solve.matches.as_slice())),
                triads_tested: step.triads_tested,
                pyramids_tested: step.pyramids_tested,
            },
            // Memory that grows is never refused.
            Err(_) => TrackUpdate {
                event: TrackEvent::Lost,
                solution: None,
                triads_tested: 0,
                pyramids_tested: 0,
            },
        }
    }

    /// `update` on the detections in `scratch`, in its memory: the matched
    /// stars of the result are in `Scratch::matches`.
    pub fn update_in<C: Stars>(
        &mut self,
        scene: &TrackScene<C>,
        dt: f64,
        scratch: &mut Scratch,
    ) -> Result<TrackFit, AsteropeError> {
        let (detections, mut work) = scratch.split();
        self.step(detections, scene, dt, &mut work)
    }

    pub(crate) fn step<C: Stars>(
        &mut self,
        detections: &[Detection],
        scene: &TrackScene<C>,
        dt: f64,
        work: &mut Work,
    ) -> Result<TrackFit, AsteropeError> {
        let TrackScene {
            camera,
            index,
            catalog,
            config,
            track,
        } = *scene;
        work.solve.matches.clear();
        let previous = self.attitude;
        let mut suspect = None;
        if let Some(prior) = previous {
            let predicted = propagate(prior, self.rate, dt);
            config.vectors_in(camera, detections, &mut work.frame.bodies)?;
            let bodies = work.frame.bodies.as_slice();
            let lis = config.lis_config(camera, catalog, 0, MAX_PYRAMIDS_PER_FRAME);
            let window = track.window_px * camera.pixel_scale();
            let fit = prior_fit(
                bodies,
                catalog,
                &predicted.to_matrix(),
                window,
                &lis,
                work.solve,
            )?;
            match fit {
                Some(fit)
                    if self.is_suspect(
                        work.solve.matches.as_slice(),
                        detections,
                        config,
                        track,
                    ) =>
                {
                    work.frame.kept.copy_from(work.solve.matches.as_slice())?;
                    suspect = Some((prior, fit));
                }
                Some(mut fit) => {
                    if config.weighted {
                        centroid_weights_in(detections, &mut work.frame.weights)?;
                        reweigh(
                            &mut fit,
                            work.solve.matches.as_mut_slice(),
                            bodies,
                            catalog,
                            work.frame.weights.as_slice(),
                            work.fit,
                        )?;
                    }
                    return Ok(self.follow(prior, fit, dt));
                }
                // With a measured rate a dropped frame is bridged by the
                // prediction. Without one, the window was centered on a
                // guess, so a fresh search is the only way to learn the motion.
                None if self.rate_known && self.misses < track.max_misses => {
                    self.misses += 1;
                    self.attitude = Some(predicted);
                    return Ok(TrackFit {
                        event: TrackEvent::Coasting,
                        fit: None,
                        triads_tested: 0,
                        pyramids_tested: 0,
                    });
                }
                None => {}
            }
        }

        let output = identify(
            detections,
            &Scene {
                camera,
                index,
                catalog,
                config,
            },
            0,
            MAX_PYRAMIDS_PER_FRAME,
            work,
        )?;
        self.misses = 0;
        match (&output.fit, suspect) {
            (Some(fit), second_opinion) => {
                match previous {
                    // Two consecutive solutions bracket the motion: after a
                    // search that overruled the prediction, and when two
                    // searches in a row had to stand in for tracking.
                    Some(prior) if second_opinion.is_some() || !self.rate_known => {
                        self.rate = rate_between(prior, fit.q, dt);
                        self.rate_known = true;
                    }
                    Some(_) => {}
                    None => {
                        self.rate = Vec3::ZERO;
                        self.rate_known = false;
                    }
                }
                self.attitude = Some(fit.q);
                self.matches = fit.matches;
            }
            // The search found nothing better, so the doubtful solution stands.
            (None, Some((prior, fit))) => {
                work.solve.matches.copy_from(work.frame.kept.as_slice())?;
                let mut update = self.follow(prior, fit, dt);
                update.triads_tested = output.triads_tested;
                update.pyramids_tested = output.pyramids_tested;
                return Ok(update);
            }
            (None, None) => self.reset(),
        }
        Ok(TrackFit {
            event: if output.fit.is_some() {
                TrackEvent::Acquired
            } else {
                TrackEvent::Lost
            },
            triads_tested: output.triads_tested,
            pyramids_tested: output.pyramids_tested,
            fit: output.fit,
        })
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::{ARCSEC, DEG};

    #[test]
    fn propagation_and_rate_are_inverse() {
        let q = Quat::new(0.2, -0.4, 0.1, 0.88).normalized().unwrap();
        let rate = Vec3::new(0.5, -1.2, 3.0).scale(DEG);
        let next = propagate(q, rate, 0.25);
        let recovered = rate_between(q, next, 0.25);
        assert!((recovered - rate).norm() < 1e-12);
        assert_eq!(rate_between(q, next, 0.0), Vec3::ZERO);
        assert!(propagate(q, Vec3::ZERO, 1.0).angle_to(q) < 1e-15);
    }

    #[test]
    fn rate_about_boresight_keeps_the_boresight_fixed() {
        let q = Quat::new(0.1, 0.3, -0.2, 0.9).normalized().unwrap();
        let next = propagate(q, Vec3::new(0.0, 0.0, 5.0 * DEG), 1.0);
        let moved = q.to_matrix().r2.angle_to(next.to_matrix().r2);
        assert!(moved < 1e-12);
        assert!((next.angle_to(q) - 5.0 * DEG).abs() < 1e-12);
        // Stars drift at -rate x body: a +Y rate moves a boresight star to -X.
        let star = q.to_matrix().r2;
        let after = propagate(q, Vec3::new(0.0, 100.0 * ARCSEC, 0.0), 1.0)
            .to_matrix()
            .mul_vec(star);
        assert!(after.x < 0.0 && after.y.abs() < 1e-12);
    }
}

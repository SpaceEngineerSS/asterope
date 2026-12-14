//! What crossed the field that is neither a star nor a planet.
//!
//! Once a frame is solved, everything in it has an address on the sky. A
//! streak ([`crate::detect::Streak`]) is then one of four things: a star or
//! a planet drawn out by the camera's own turning, which moves exactly as
//! the body rate says every star moves; a particle track, which is
//! narrower than a star image; or something that moved against the stars
//! during the exposure, a resident space object. [`extract`] tells them
//! apart and reports the last kind with the sky positions of its two
//! ends.
//!
//! One frame cannot say which end came first. Both orders are kept, and
//! [`link`] settles the order from the frame before: an object keeps to
//! its great circle and its rate over a few seconds, so the end it left by
//! in one frame points at the end it enters by in the next.

use crate::camera::Camera;
use crate::catalog::Stars;
use crate::detect::{Detection, Streak, StreakKind};
use crate::error::AsteropeError;
use crate::lis::StarMatch;
use crate::math::{atan2, hypot, log10, wrap_two_pi, Mat3, Quat, Vec3};
use crate::solar::{moon, planet, PLANETS};
use crate::track::rotation_increment;

/// What a streak was taken for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StreakClass {
    /// It moved against the stars.
    Object,
    /// It moved as the stars did: a star, or anything else at rest on the
    /// sky.
    Star,
    /// It moved as the stars did, where a planet or the Moon stands.
    Planet,
    ParticleTrack,
    /// One end at least lies outside the frame.
    CutByEdge,
}

/// The frame a list of streaks was measured in.
#[derive(Clone, Copy, Debug)]
pub struct RsoScene<'a> {
    pub camera: &'a Camera,
    /// Attitude at the middle of the exposure, ICRS to sensor.
    pub attitude: Quat,
    /// Body rate about the sensor axes, rad/s, when it is known. Without
    /// it the camera is taken to be at rest against the stars.
    pub body_rate: Option<Vec3>,
    /// Exposure, seconds.
    pub exposure: f64,
    /// Time of the middle of the exposure on the caller's clock, seconds.
    pub time: f64,
    /// Julian date (terrestrial time) of the frame, to place the planets
    /// and the Moon; `None` leaves them out.
    pub jd_tt: Option<f64>,
    /// Position of the observer from the Earth's center, km, for the
    /// Moon's parallax.
    pub observer_km: Vec3,
    /// Magnitude of a source of one digital number, from
    /// [`zero_point`]; `None` reports no magnitudes.
    pub zero_point: Option<f64>,
    /// Where the catalog's stars stand in the frame at the middle of the
    /// exposure, pixels, from [`star_positions`]. Two stars that stand
    /// close make one long blob; while the camera turns, part of a faint
    /// star's trail can be all that shows of it, and the trails of two
    /// stars can run into one streak that lies as no star's does. They
    /// are known by their ends, each on a star's trail. Empty leaves that
    /// test out.
    pub field: &'a [(f64, f64)],
}

/// Writes where the stars of `stars` stand in a frame of `camera` at
/// `attitude` to `out`, brightest first, and returns how many. Stars there
/// is no room for are left out.
pub fn star_positions<C: Stars>(
    stars: &C,
    camera: &Camera,
    attitude: Quat,
    out: &mut [(f64, f64)],
) -> Result<usize, AsteropeError> {
    let matrix = attitude.to_matrix();
    let mut count = 0;
    stars.gather(
        matrix.r2,
        camera.half_diagonal(),
        stars.mag_limit(),
        |_, star| {
            let Some((x, y)) = camera.project(matrix.mul_vec(star.dir)) else {
                return Ok(());
            };
            if camera.contains(x, y, 0.0) {
                if let Some(slot) = out.get_mut(count) {
                    *slot = (x, y);
                    count += 1;
                }
            }
            Ok(())
        },
    )?;
    Ok(count)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RsoConfig {
    /// A streak moves as the stars do when its ends are within this many
    /// pixels, and this fraction of its length, of a star's. A streak
    /// that touches a catalog star's trail and whose ends are this many
    /// pixels, and two widths of the star image, from the line of that
    /// trail is that star as well, however long it was measured.
    pub star_tolerance_px: f64,
    pub star_tolerance_fraction: f64,
    /// A star-like streak this close to a planet, pixels, is that planet.
    pub planet_radius_px: f64,
}

impl Default for RsoConfig {
    fn default() -> Self {
        RsoConfig {
            star_tolerance_px: 1.5,
            star_tolerance_fraction: 0.1,
            planet_radius_px: 8.0,
        }
    }
}

/// One object in one frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RsoObservation {
    /// Directions of the two ends in the ICRS axes, the earlier first. The
    /// order is the true one when `direction_known`; otherwise it is the
    /// order the streak's ends were listed in, taken as a guess.
    pub ends: [Vec3; 2],
    /// The same for the other order, which differs from `ends` swapped
    /// when the camera turned during the exposure.
    pub ends_if_reversed: [Vec3; 2],
    /// Direction at the middle of the streak, which is where the object
    /// was at the middle of the exposure whichever way it went.
    pub middle: Vec3,
    pub direction_known: bool,
    /// Angular rate against the stars for the order of `ends`, rad/s.
    pub rate: f64,
    /// Magnitude from the light of the whole streak on the scale of the
    /// frame's matched stars; `None` without a zero point.
    pub mag: Option<f64>,
    pub snr: f64,
    /// Middle of the exposure, seconds on the caller's clock.
    pub time: f64,
    pub exposure: f64,
    /// The ends in pixels, as measured.
    pub ends_px: [(f64, f64); 2],
}

/// Distance of `point` from the segment between `a` and `b`.
fn distance_to_segment(point: (f64, f64), a: (f64, f64), b: (f64, f64)) -> f64 {
    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
    let squared = dx * dx + dy * dy;
    let along = if squared > 0.0 {
        (((point.0 - a.0) * dx + (point.1 - a.1) * dy) / squared).clamp(0.0, 1.0)
    } else {
        0.0
    };
    hypot(point.0 - a.0 - along * dx, point.1 - a.1 - along * dy)
}

/// Distance of `point` from the line through `a` and `b`; `None` when they
/// are one point.
fn distance_to_line(point: (f64, f64), a: (f64, f64), b: (f64, f64)) -> Option<f64> {
    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
    let length = hypot(dx, dy);
    (length > 0.0).then(|| ((point.0 - a.0) * dy - (point.1 - a.1) * dx).abs() / length)
}

/// Right ascension and declination of a direction, radians.
pub fn radec(direction: Vec3) -> (f64, f64) {
    (
        wrap_two_pi(atan2(direction.y, direction.x)),
        atan2(direction.z, hypot(direction.x, direction.y)),
    )
}

impl RsoObservation {
    /// The ends with the other one first.
    fn reversed(&self) -> RsoObservation {
        let [a, b] = self.ends_px;
        RsoObservation {
            ends: self.ends_if_reversed,
            ends_if_reversed: self.ends,
            rate: rate_of(self.ends_if_reversed, self.exposure),
            ends_px: [b, a],
            ..*self
        }
    }
}

fn rate_of(ends: [Vec3; 2], exposure: f64) -> f64 {
    let [first, last] = ends;
    if exposure > 0.0 {
        first.angle_to(last) / exposure
    } else {
        0.0
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct RsoStats {
    pub objects: usize,
    pub stars: usize,
    pub planets: usize,
    pub particle_tracks: usize,
    pub cut_by_edge: usize,
    /// Objects there was no room for in the list.
    pub dropped: usize,
}

/// Magnitude of a source of one digital number in this frame: the median
/// over the matched stars (the first 64) of their catalog magnitude plus
/// 2.5 times the logarithm of their measured flux.
pub fn zero_point(matches: &[StarMatch], detections: &[Detection]) -> Option<f64> {
    let mut values = [0.0f64; 64];
    let mut count = 0;
    for m in matches {
        let Some(detection) = detections.get(m.detection as usize) else {
            continue;
        };
        if !(detection.flux > 0.0) || detection.saturated {
            continue;
        }
        let Some(slot) = values.get_mut(count) else {
            break;
        };
        *slot = m.mag + 2.5 * log10(detection.flux);
        count += 1;
    }
    let taken = values.get_mut(..count)?;
    if taken.len() < 3 {
        return None;
    }
    taken.sort_unstable_by(f64::total_cmp);
    taken.get(taken.len() / 2).copied()
}

impl RsoScene<'_> {
    /// Where a star at pixel `at` begins and ends its trail.
    fn star_trail(&self, at: (f64, f64)) -> Option<[(f64, f64); 2]> {
        let direction = self.camera.unproject(at.0, at.1);
        let rate = self.body_rate.unwrap_or(Vec3::ZERO);
        // In the sensor frame a star moves at -rate x direction.
        let drift = rate.cross(direction).scale(0.5 * self.exposure);
        let start = self.camera.project((direction + drift).normalized()?)?;
        let end = self.camera.project((direction - drift).normalized()?)?;
        Some([start, end])
    }

    /// Sky directions of a streak whose first listed end came first.
    fn on_the_sky(&self, ends: [(f64, f64); 2]) -> [Vec3; 2] {
        let rate = self.body_rate.unwrap_or(Vec3::ZERO);
        let attitude = self.attitude.to_matrix();
        let at = |pixel: (f64, f64), offset: f64| -> Vec3 {
            // The attitude half an exposure before or after the middle.
            let then: Mat3 = rotation_increment(rate.scale(offset))
                .to_matrix()
                .mul(&attitude);
            then.transpose()
                .mul_vec(self.camera.unproject(pixel.0, pixel.1))
        };
        let [first, last] = ends;
        [
            at(first, -0.5 * self.exposure),
            at(last, 0.5 * self.exposure),
        ]
    }

    /// Whether the streak is made of catalog stars. Either each end lies
    /// on a star's trail, as with two stars that stand close and with
    /// trails that ran together; or the streak touches one star's trail
    /// and lies along it, as a faint trail measured too long, or in part,
    /// does.
    fn made_of_stars(&self, streak: &Streak, tolerance: f64, config: &RsoConfig) -> bool {
        // The end of a segment fitted to points of light lies up to two
        // widths of the star image beyond the last of them.
        let beyond = 2.0 * streak.sigma;
        let reach = tolerance + beyond;
        let [first, last] = streak.ends;
        let middle = streak.middle();
        let (mut first_on, mut last_on) = (false, false);
        for star in self.field {
            let Some([a, b]) = self.star_trail(*star) else {
                continue;
            };
            let first_here = distance_to_segment(first, a, b) <= reach;
            let last_here = distance_to_segment(last, a, b) <= reach;
            first_on |= first_here;
            last_on |= last_here;
            if first_on && last_on {
                return true;
            }
            let touches = first_here || last_here || distance_to_segment(middle, a, b) <= reach;
            let aside = config.star_tolerance_px + beyond;
            if touches
                && distance_to_line(first, a, b).is_some_and(|d| d <= aside)
                && distance_to_line(last, a, b).is_some_and(|d| d <= aside)
            {
                return true;
            }
        }
        false
    }

    fn near_a_planet(&self, middle: (f64, f64), radius: f64) -> bool {
        let Some(jd) = self.jd_tt else { return false };
        let attitude = self.attitude.to_matrix();
        let near = |direction: Vec3| {
            self.camera
                .project(attitude.mul_vec(direction))
                .is_some_and(|(x, y)| hypot(x - middle.0, y - middle.1) <= radius)
        };
        PLANETS.iter().any(|body| near(planet(*body, jd).dir)) || near(moon(jd, self.observer_km).0)
    }

    /// What a streak is.
    pub fn classify(&self, streak: &Streak, config: &RsoConfig) -> StreakClass {
        if streak.kind == StreakKind::ParticleTrack {
            return StreakClass::ParticleTrack;
        }
        if streak.cut_by_edge {
            return StreakClass::CutByEdge;
        }
        let [(x0, y0), (x1, y1)] = streak.ends;
        let middle = streak.middle();
        let tolerance = config.star_tolerance_px + config.star_tolerance_fraction * streak.length();
        let like_a_star = self.star_trail(middle).is_some_and(|[start, end]| {
            let (sx, sy) = (end.0 - start.0, end.1 - start.1);
            let (vx, vy) = (x1 - x0, y1 - y0);
            // Either end may be the first.
            hypot(vx - sx, vy - sy).min(hypot(vx + sx, vy + sy)) <= tolerance
        });
        if !like_a_star && !self.made_of_stars(streak, tolerance, config) {
            StreakClass::Object
        } else if self.near_a_planet(middle, config.planet_radius_px + 0.5 * streak.length()) {
            StreakClass::Planet
        } else {
            StreakClass::Star
        }
    }
}

/// Sorts the streaks of a solved frame and writes those that moved against
/// the stars to `out`.
pub fn extract(
    streaks: &[Streak],
    scene: &RsoScene,
    config: &RsoConfig,
    out: &mut [RsoObservation],
) -> RsoStats {
    let mut stats = RsoStats::default();
    for streak in streaks {
        match scene.classify(streak, config) {
            StreakClass::ParticleTrack => stats.particle_tracks += 1,
            StreakClass::CutByEdge => stats.cut_by_edge += 1,
            StreakClass::Star => stats.stars += 1,
            StreakClass::Planet => stats.planets += 1,
            StreakClass::Object => {
                let Some(slot) = out.get_mut(stats.objects) else {
                    stats.dropped += 1;
                    continue;
                };
                let [a, b] = streak.ends;
                let ends = scene.on_the_sky([a, b]);
                let ends_if_reversed = scene.on_the_sky([b, a]);
                let attitude = scene.attitude.to_matrix();
                let middle = streak.middle();
                *slot = RsoObservation {
                    ends,
                    ends_if_reversed,
                    middle: attitude
                        .transpose()
                        .mul_vec(scene.camera.unproject(middle.0, middle.1)),
                    direction_known: false,
                    rate: rate_of(ends, scene.exposure),
                    mag: scene
                        .zero_point
                        .filter(|_| streak.flux > 0.0 && !streak.saturated)
                        .map(|zero| zero - 2.5 * log10(streak.flux)),
                    snr: streak.snr,
                    time: scene.time,
                    exposure: scene.exposure,
                    ends_px: streak.ends,
                };
                stats.objects += 1;
            }
        }
    }
    stats
}

/// How closely two frames must agree for a streak in each to be one object.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LinkConfig {
    /// Most the entering end may lie from where the leaving end of the
    /// frame before points, radians, beside `fraction` of the way between.
    pub tolerance: f64,
    pub fraction: f64,
    /// Most the two rates may differ, as a fraction of the larger.
    pub rate_fraction: f64,
    /// Most the two magnitudes may differ, when both are known.
    pub mag_difference: f64,
}

impl LinkConfig {
    /// Tolerances for a camera: three pixels and a tenth of the way, rates
    /// within a fifth, magnitudes within one and a half.
    pub fn for_camera(camera: &Camera) -> LinkConfig {
        LinkConfig {
            tolerance: 3.0 * camera.pixel_scale(),
            fraction: 0.1,
            rate_fraction: 0.2,
            mag_difference: 1.5,
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct LinkStats {
    /// Objects of the later frame whose direction is now known.
    pub linked: usize,
    /// Objects of the later frame that fit more than one streak or order.
    pub ambiguous: usize,
    pub unmatched: usize,
}

/// How far `current`, taken in the order of its `ends`, is from continuing
/// `previous` in the order of its `ends`: `None` when it does not.
fn continues(
    previous: &RsoObservation,
    current: &RsoObservation,
    config: &LinkConfig,
) -> Option<f64> {
    let gap = (current.time - 0.5 * current.exposure) - (previous.time + 0.5 * previous.exposure);
    if !(gap >= 0.0) {
        return None;
    }
    let [first, last] = previous.ends;
    let [enters, leaves] = current.ends;
    let larger = previous.rate.max(current.rate);
    if !(larger > 0.0) || (previous.rate - current.rate).abs() > config.rate_fraction * larger {
        return None;
    }
    if let (Some(a), Some(b)) = (previous.mag, current.mag) {
        if (a - b).abs() > config.mag_difference {
            return None;
        }
    }
    // Along the great circle of the earlier streak, at its rate.
    let axis = first.cross(last).normalized()?;
    let expected = rotation_increment(axis.scale(-previous.rate * gap))
        .to_matrix()
        .mul_vec(last);
    let off = expected.angle_to(enters);
    if off > config.tolerance + config.fraction * previous.rate * gap {
        return None;
    }
    // And it goes on the same way round that circle.
    (enters.cross(leaves).dot(axis) > 0.0).then_some(off)
}

/// Settles which end of each streak came first, where one streak of
/// `current` continues one streak of `previous` in exactly one way. Both
/// lists are put in the true order where they are linked, and
/// `direction_known` is set. A streak that fits two, or fits one in two
/// orders, is left as it was.
pub fn link(
    previous: &mut [RsoObservation],
    current: &mut [RsoObservation],
    config: &LinkConfig,
) -> LinkStats {
    let mut stats = LinkStats::default();
    // For each earlier streak, how many later ones chose it.
    for later in 0..current.len() {
        let Some(now) = current.get(later).copied() else {
            continue;
        };
        let mut found: Option<(usize, bool, bool)> = None;
        let mut ways = 0;
        for (earlier, before) in previous.iter().enumerate() {
            for (flip_before, flip_now) in
                [(false, false), (false, true), (true, false), (true, true)]
            {
                // An order already settled is not turned round again.
                if (flip_before && before.direction_known) || (flip_now && now.direction_known) {
                    continue;
                }
                let a = if flip_before {
                    before.reversed()
                } else {
                    *before
                };
                let b = if flip_now { now.reversed() } else { now };
                if continues(&a, &b, config).is_some() {
                    ways += 1;
                    found = Some((earlier, flip_before, flip_now));
                }
            }
        }
        match (ways, found) {
            (1, Some((earlier, flip_before, flip_now))) => {
                // The earlier streak must not continue into another one too.
                let Some(before) = previous.get(earlier).copied() else {
                    continue;
                };
                let a = if flip_before {
                    before.reversed()
                } else {
                    before
                };
                let rivals = current
                    .iter()
                    .enumerate()
                    .filter(|(index, other)| {
                        *index != later
                            && (continues(&a, other, config).is_some()
                                || continues(&a, &other.reversed(), config).is_some())
                    })
                    .count();
                if rivals > 0 {
                    stats.ambiguous += 1;
                    continue;
                }
                if let Some(slot) = previous.get_mut(earlier) {
                    *slot = RsoObservation {
                        direction_known: true,
                        ..a
                    };
                }
                if let Some(slot) = current.get_mut(later) {
                    let b = if flip_now { now.reversed() } else { now };
                    *slot = RsoObservation {
                        direction_known: true,
                        ..b
                    };
                }
                stats.linked += 1;
            }
            (0, _) => stats.unmatched += 1,
            _ => stats.ambiguous += 1,
        }
    }
    stats
}

//! Several cameras on one body, joined into one attitude.
//!
//! A single camera knows the rotation about its own boresight many times
//! worse than the direction of the boresight. A second camera looking
//! another way sees that rotation as a displacement of its stars, so the
//! two together know all three axes about equally well.
//!
//! The cameras are joined at the level of the star vectors, not of their
//! attitudes. Each head solves its own frame; the stars it matched are
//! turned into the body axes by its mounting and enter one Wahba problem
//! with weights of one over the variance of their directions. That
//! problem needs only the sum `B = sum(w b r^T)` of every star, so each
//! head hands over a 3 by 3 matrix, and the fused covariance is the
//! inverse of the summed `sum(w (I - b b^T))` (Shuster & Oh 1981). No list
//! of stars is kept and nothing is allocated.
//!
//! A head whose own solution disagrees with the others is left out: the
//! largest set of heads that agree with each other pair by pair is fused.

use crate::attitude::{quest_profile, Profile};
use crate::error::AsteropeError;
use crate::flight::StarTracker;
use crate::math::{sqrt, Mat3, Quat, Vec3, ARCSEC};
use crate::orbit::{Blinder, Exclusion, Surroundings};
use crate::scratch::Scratch;
use crate::track::{propagate, rate_between, rotation_increment};

/// Most heads one tracker joins.
pub const MAX_HEADS: usize = 4;

/// Residuals beyond this many sigma have their weight cut in proportion.
const ROBUST_LIMIT: f64 = 3.0;
/// Frames this close in time, seconds, count as taken together.
const SAME_INSTANT: f64 = 1.0e-6;
/// Floor under the direction error taken for a head's stars, radians.
const STAR_SIGMA_FLOOR: f64 = 0.1 * ARCSEC;

/// One camera and how it sits on the body.
pub struct Head<'a> {
    pub tracker: StarTracker<'a>,
    /// Rotation from the sensor axes to the body axes, as an attitude
    /// quaternion: `body = mount.to_matrix() * sensor`.
    pub mount: Quat,
    /// Angles from the bright bodies inside which this head is not used.
    pub exclusion: Exclusion,
}

/// What became of a head in one fused attitude.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum HeadStatus {
    /// Its stars are in the attitude.
    Used,
    /// The caller said a bright body stands in its field.
    Blinded,
    /// It gave a solution that disagrees with the other heads.
    Rejected,
    /// Its frame gave no solution.
    NoLock,
    /// Nothing of it is in the attitude and nothing is wrong with it: no
    /// frame came, or its frame was taken at another instant than the
    /// attitude before the body rate was known.
    Idle,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MultiHeadConfig {
    /// Largest normalized squared difference between the solutions of two
    /// heads that still counts as agreement. It follows a chi-square
    /// distribution with three degrees of freedom when both are right, so
    /// 30 turns away about one honest pair in a million.
    pub gate: f64,
    /// One-sigma uncertainty of each head's mounting, radians, added to
    /// both sides of that comparison. Zero trusts the mounting fully.
    pub mount_sigma: f64,
    /// A head's stars are not used in an attitude more than this many
    /// seconds away from its frame.
    pub max_age: f64,
    /// Without any head for this long, the attitude carried forward to
    /// help the heads find their stars is forgotten. Seconds.
    pub max_coast: f64,
}

impl Default for MultiHeadConfig {
    fn default() -> Self {
        MultiHeadConfig {
            gate: 30.0,
            mount_sigma: 0.0,
            max_age: 1.0,
            max_coast: 5.0,
        }
    }
}

/// The matched stars of one head's frame, summed in the body axes.
#[derive(Clone, Copy, Debug)]
struct Sight {
    /// `sum(w b r^T)` with `w` in inverse square radians.
    profile: Mat3,
    /// `sum(w (I - b b^T))`.
    information: Mat3,
    weight: f64,
    stars: usize,
    time: f64,
}

impl Sight {
    const NONE: Sight = Sight {
        profile: Mat3::ZERO,
        information: Mat3::ZERO,
        weight: 0.0,
        stars: 0,
        time: 0.0,
    };

    fn plus(&self, other: &Sight) -> Sight {
        Sight {
            profile: self.profile.add(&other.profile),
            information: self.information.add(&other.information),
            weight: self.weight + other.weight,
            stars: self.stars + other.stars,
            time: self.time,
        }
    }

    /// The same stars after the body has turned by `turn`.
    fn turned(&self, turn: &Mat3) -> Sight {
        Sight {
            profile: turn.mul(&self.profile),
            information: turn.mul(&self.information).mul(&turn.transpose()),
            ..*self
        }
    }

    /// Attitude, ICRS to body, and the covariance of its error rotation in
    /// the body axes.
    fn solve(&self) -> Option<(Quat, Mat3)> {
        if !(self.weight > 0.0) || !self.weight.is_finite() {
            return None;
        }
        let profile = Profile {
            b: self.profile.scale(1.0 / self.weight),
            weight_sum: self.weight,
        };
        let q = quest_profile(&profile).ok()?.q;
        let covariance = self.information.inverse()?;
        let finite = [covariance.r0, covariance.r1, covariance.r2]
            .iter()
            .all(|row| row.x.is_finite() && row.y.is_finite() && row.z.is_finite());
        (finite && covariance.r0.x > 0.0 && covariance.r1.y > 0.0 && covariance.r2.z > 0.0)
            .then_some((q, covariance))
    }
}

/// One attitude from all heads.
#[derive(Clone, Copy, Debug)]
pub struct MultiFix<const N: usize> {
    /// Attitude quaternion, ICRS to body, scalar last and not negative;
    /// `None` when no head could be used.
    pub attitude: Option<Quat>,
    /// Covariance of the error rotation about the body axes, square
    /// radians; zero without an attitude.
    pub covariance: Mat3,
    pub heads: [HeadStatus; N],
    /// Stars of the heads that were used.
    pub stars: usize,
    /// Body rate from this attitude and the one before, radians per
    /// second about the body axes; zero until two are known.
    pub body_rate: Vec3,
    /// The time the attitude refers to, seconds on the caller's clock.
    pub time: f64,
}

impl<const N: usize> MultiFix<N> {
    /// One-sigma uncertainty about each body axis, radians.
    pub fn sigma(&self) -> Vec3 {
        Vec3::new(
            sqrt(self.covariance.r0.x.max(0.0)),
            sqrt(self.covariance.r1.y.max(0.0)),
            sqrt(self.covariance.r2.z.max(0.0)),
        )
    }
}

/// Up to four star trackers on one body.
///
/// Frames are given head by head with [`MultiHeadTracker::observe_in`],
/// each with the time it was taken, and [`MultiHeadTracker::fuse`] then
/// joins what has come in. The heads need not expose together: stars are
/// carried to the time of the attitude at the body rate measured between
/// the last two attitudes, taken as constant in between.
pub struct MultiHeadTracker<'a, const N: usize> {
    heads: [Head<'a>; N],
    sights: [Option<Sight>; N],
    status: [HeadStatus; N],
    last_frame: [Option<f64>; N],
    config: MultiHeadConfig,
    /// What each head alone made of its frame in the latest attitude.
    alone: [Option<(Quat, Mat3)>; N],
    /// The latest attitude, ICRS to body, and its time.
    fused: Option<(Quat, f64)>,
    rate: Vec3,
    rate_known: bool,
}

impl<'a, const N: usize> MultiHeadTracker<'a, N> {
    /// Fails with `InvalidParameter` for no heads, for more than
    /// [`MAX_HEADS`], and for a mounting that is not a rotation.
    pub fn new(mut heads: [Head<'a>; N]) -> Result<MultiHeadTracker<'a, N>, AsteropeError> {
        if N == 0 || N > MAX_HEADS {
            return Err(AsteropeError::InvalidParameter);
        }
        for head in &mut heads {
            head.mount = head
                .mount
                .normalized()
                .ok_or(AsteropeError::InvalidParameter)?;
        }
        Ok(MultiHeadTracker {
            heads,
            sights: [None; N],
            status: [HeadStatus::Idle; N],
            last_frame: [None; N],
            config: MultiHeadConfig::default(),
            alone: [None; N],
            fused: None,
            rate: Vec3::ZERO,
            rate_known: false,
        })
    }

    pub fn config(&self) -> &MultiHeadConfig {
        &self.config
    }

    pub fn set_config(&mut self, config: MultiHeadConfig) {
        self.config = config;
    }

    pub fn head(&self, head: usize) -> Option<&Head<'a>> {
        self.heads.get(head)
    }

    /// The head itself, to change its tracker's settings or its mounting.
    pub fn head_mut(&mut self, head: usize) -> Option<&mut Head<'a>> {
        self.heads.get_mut(head)
    }

    /// The attitude head `head` alone gave in the latest call of
    /// [`MultiHeadTracker::fuse`], ICRS to body through its mounting and
    /// carried to the time of that attitude, with the covariance of its
    /// error rotation in the body axes: the star fix
    /// [`crate::filterx::AttitudeFilterX::update`] takes. `None` when the
    /// head had no solution then, whatever became of it in the fusion.
    pub fn head_fix(&self, head: usize) -> Option<(Quat, Mat3)> {
        self.alone.get(head).copied().flatten()
    }

    /// Forgets every attitude; each head starts again with a search.
    pub fn reset(&mut self) {
        for head in &mut self.heads {
            head.tracker.reset();
        }
        self.sights = [None; N];
        self.status = [HeadStatus::Idle; N];
        self.last_frame = [None; N];
        self.alone = [None; N];
        self.fused = None;
        self.rate = Vec3::ZERO;
        self.rate_known = false;
    }

    /// Solves the frame head `head` took at `time` (seconds on any clock
    /// common to the heads) in the memory of `scratch`, which must be as
    /// large as that head's own tracker asks for
    /// ([`StarTracker::scratch_layout`]). A head that is not following its
    /// stars looks first where the latest fused attitude puts them, and
    /// searches when they are not there.
    pub fn observe_in(
        &mut self,
        head: usize,
        pixels: &[u16],
        time: f64,
        scratch: &mut Scratch,
    ) -> Result<HeadStatus, AsteropeError> {
        let (Some(this), Some(sight), Some(status), Some(last)) = (
            self.heads.get_mut(head),
            self.sights.get_mut(head),
            self.status.get_mut(head),
            self.last_frame.get_mut(head),
        ) else {
            return Err(AsteropeError::InvalidParameter);
        };
        if !time.is_finite() {
            return Err(AsteropeError::InvalidParameter);
        }
        *sight = None;
        let mount = this.mount.to_matrix();
        let fix = match (this.tracker.is_tracking(), self.fused) {
            (false, Some((attitude, at))) => {
                let body = propagate(attitude, self.rate, time - at);
                this.tracker.update_from_in(
                    pixels,
                    (this.mount.conjugate() * body).canonical(),
                    mount.transpose().mul_vec(self.rate),
                    scratch,
                )?
            }
            _ => {
                let dt = last.map_or(0.0, |before| time - before);
                this.tracker.update_in(pixels, dt.max(0.0), scratch)?
            }
        };
        *last = Some(time);
        *status = HeadStatus::NoLock;
        if fix.fit.is_some() {
            *sight = sight_of(&this.tracker, &mount, time, scratch);
            if sight.is_some() {
                *status = HeadStatus::Used;
            }
        }
        Ok(*status)
    }

    /// Leaves head `head` out of the next attitude because a bright body
    /// stands in its field ([`MultiHeadTracker::blinders`]). Its tracker
    /// starts again from the fused attitude once it is given frames.
    pub fn blind(&mut self, head: usize) {
        if let (Some(this), Some(sight), Some(status)) = (
            self.heads.get_mut(head),
            self.sights.get_mut(head),
            self.status.get_mut(head),
        ) {
            this.tracker.reset();
            *sight = None;
            *status = HeadStatus::Blinded;
        }
    }

    /// Which body, if any, stands inside each head's exclusion angles when
    /// the body has attitude `attitude` (ICRS to body) at `position_km`
    /// from the Earth's center.
    pub fn blinders(&self, attitude: Quat, position_km: Vec3, jd_tt: f64) -> [Option<Blinder>; N] {
        let to_sky = attitude.to_matrix().transpose();
        let mut out = [None; N];
        for (slot, head) in out.iter_mut().zip(self.heads.iter()) {
            let boresight = to_sky.mul_vec(head.mount.to_matrix().mul_vec(Vec3::Z));
            *slot = Surroundings::of(boresight, position_km, jd_tt).blinder(&head.exclusion);
        }
        out
    }

    /// Joins the frames given since the last call into the attitude at
    /// `time`. Heads whose solutions disagree with the larger part are
    /// reported `Rejected` and start again with a search.
    pub fn fuse(&mut self, time: f64) -> MultiFix<N> {
        // Until two attitudes have given the body rate, stars cannot be
        // carried from one instant to another: only the frames nearest the
        // time asked for are joined.
        let nearest = self
            .sights
            .iter()
            .flatten()
            .map(|sight| (time - sight.time).abs())
            .fold(f64::INFINITY, f64::min);

        // Each head's stars at the time of the attitude, and its own answer.
        let mut sights = [None; N];
        let mut own = [None; N];
        let mut waiting = [false; N];
        for (((slot, answer), wait), sight) in sights
            .iter_mut()
            .zip(own.iter_mut())
            .zip(waiting.iter_mut())
            .zip(&self.sights)
        {
            let Some(sight) = sight else { continue };
            let age = time - sight.time;
            if !(age.abs() <= self.config.max_age) {
                continue;
            }
            let carried = if self.rate_known {
                sight.turned(&rotation_increment(self.rate.scale(age)).to_matrix())
            } else if age.abs() <= nearest + SAME_INSTANT {
                *sight
            } else {
                *wait = true;
                continue;
            };
            *answer = carried.solve();
            if answer.is_some() {
                *slot = Some(carried);
            }
        }

        self.alone = own;
        let predicted = self
            .fused
            .map(|(attitude, at)| propagate(attitude, self.rate, time - at));
        let chosen = self.agreeing(&sights, &own, predicted);

        let mut statuses = self.status;
        let mut total = Sight::NONE;
        for (index, (((status, sight), head), wait)) in statuses
            .iter_mut()
            .zip(sights.iter())
            .zip(self.heads.iter_mut())
            .zip(waiting)
            .enumerate()
        {
            match sight {
                None if wait => *status = HeadStatus::Idle,
                Some(sight) if chosen >> index & 1 == 1 => {
                    total = total.plus(sight);
                    *status = HeadStatus::Used;
                }
                // A solution nobody agrees with would be followed frame
                // after frame; the head has to find its stars again.
                Some(_) => {
                    head.tracker.reset();
                    *status = HeadStatus::Rejected;
                }
                None if *status == HeadStatus::Used => *status = HeadStatus::NoLock,
                None => {}
            }
        }
        self.sights = [None; N];
        self.status = [HeadStatus::Idle; N];

        let Some((attitude, covariance)) = total.solve() else {
            if let Some((_, at)) = self.fused {
                if !(time - at <= self.config.max_coast) {
                    self.fused = None;
                    self.rate = Vec3::ZERO;
                    self.rate_known = false;
                }
            }
            return MultiFix {
                attitude: None,
                covariance: Mat3::ZERO,
                heads: statuses,
                stars: 0,
                body_rate: self.rate,
                time,
            };
        };
        let attitude = attitude.canonical();
        if let Some((before, at)) = self.fused {
            if time > at {
                self.rate = rate_between(before, attitude, time - at);
                self.rate_known = true;
            }
        }
        self.fused = Some((attitude, time));
        MultiFix {
            attitude: Some(attitude),
            covariance,
            heads: statuses,
            stars: total.stars,
            body_rate: self.rate,
            time,
        }
    }

    /// The heads to fuse, as a set of bits: the most heads whose own
    /// answers agree pair by pair. Among sets of the same size the one
    /// nearest the predicted attitude wins, then the one with more stars.
    fn agreeing(
        &self,
        sights: &[Option<Sight>; N],
        own: &[Option<(Quat, Mat3)>; N],
        predicted: Option<Quat>,
    ) -> u32 {
        let mount = self.config.mount_sigma * self.config.mount_sigma;
        let agree = |a: usize, b: usize| -> bool {
            let (Some(Some((qa, pa))), Some(Some((qb, pb)))) = (own.get(a), own.get(b)) else {
                return false;
            };
            let difference = rate_between(*qb, *qa, 1.0);
            let spread = pa.add(pb).add(&Mat3::IDENTITY.scale(2.0 * mount));
            spread.inverse().is_some_and(|inverse| {
                difference.dot(inverse.mul_vec(difference)) <= self.config.gate
            })
        };

        let mut best: Option<(u32, u32, f64, usize)> = None;
        for set in 1u32..(1u32 << N) {
            let member = |index: usize| set >> index & 1 == 1;
            let present = (0..N).all(|i| !member(i) || matches!(sights.get(i), Some(Some(_))));
            let consistent =
                (0..N).all(|a| !member(a) || ((a + 1)..N).all(|b| !member(b) || agree(a, b)));
            if !present || !consistent {
                continue;
            }
            let mut total = Sight::NONE;
            for (index, sight) in sights.iter().enumerate() {
                if let (true, Some(sight)) = (member(index), sight) {
                    total = total.plus(sight);
                }
            }
            let Some((attitude, _)) = total.solve() else {
                continue;
            };
            let off = predicted.map_or(0.0, |p| p.angle_to(attitude));
            let size = set.count_ones();
            let better = best.is_none_or(|(_, most, nearest, stars)| {
                size > most
                    || (size == most && off < nearest)
                    || (size == most && off == nearest && total.stars > stars)
            });
            if better {
                best = Some((set, size, off, total.stars));
            }
        }
        best.map_or(0, |(set, ..)| set)
    }
}

/// The matched stars of the frame just solved in `scratch`, in the body
/// axes. Every star of a head is taken to be as good as the head's
/// residuals say, in proportion to its centroid weight when the solver
/// uses those, and a star far outside that has its weight cut.
fn sight_of(tracker: &StarTracker, mount: &Mat3, time: f64, scratch: &Scratch) -> Option<Sight> {
    use crate::catalog::Stars;

    let matches = scratch.matches();
    let bodies = scratch.frame.bodies.as_slice();
    let weights = scratch.frame.weights.as_slice();
    let weighted = tracker.solver().weighted && weights.len() == bodies.len();
    let weight_of = |detection: u32| -> f64 {
        if weighted {
            weights.get(detection as usize).copied().unwrap_or(0.0)
        } else {
            1.0
        }
    };
    let count = matches.len();
    if count < 2 {
        return None;
    }
    let mean = matches.iter().map(|m| weight_of(m.detection)).sum::<f64>() / count as f64;
    if !(mean > 0.0) || !mean.is_finite() {
        return None;
    }
    let squared = |residual_arcsec: f64| {
        let residual = residual_arcsec * ARCSEC;
        residual * residual
    };
    let degrees = (2 * count).saturating_sub(3).max(1) as f64;
    let variance = (matches
        .iter()
        .map(|m| weight_of(m.detection) / mean * squared(m.residual_arcsec))
        .sum::<f64>()
        / degrees)
        .max(STAR_SIGMA_FLOOR * STAR_SIGMA_FLOOR);

    let mut sight = Sight {
        time,
        ..Sight::NONE
    };
    for m in matches {
        let (Some(body), Some(star)) = (
            bodies.get(m.detection as usize),
            tracker.catalog().star(m.catalog_index as usize),
        ) else {
            return None;
        };
        let relative = weight_of(m.detection) / mean;
        let z = sqrt(relative * squared(m.residual_arcsec) / variance);
        let cut = if z > ROBUST_LIMIT {
            relative * ROBUST_LIMIT / z
        } else {
            relative
        };
        let weight = cut / variance;
        let body = mount.mul_vec(*body);
        sight.profile = sight
            .profile
            .add(&Mat3::outer(body, star.dir).scale(weight));
        sight.information = sight.information.add(
            &Mat3::IDENTITY
                .add(&Mat3::outer(body, body).scale(-1.0))
                .scale(weight),
        );
        sight.weight += weight;
        sight.stars += 1;
    }
    Some(sight)
}

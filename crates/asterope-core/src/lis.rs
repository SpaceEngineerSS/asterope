//! Lost-in-space star identification.
//!
//! Pattern search follows the Pyramid algorithm (Mortari, Samaan, Bruccoleri &
//! Junkins, "The Pyramid Star Identification Technique", Navigation 2004): a
//! triad of observed stars is matched against catalog triangles through
//! k-vector range searches on its three legs, and a fourth star must confirm
//! the triangle through its three additional legs. Every pyramid is then
//! verified against the whole field before a solution is reported.

#[cfg(feature = "alloc")]
use alloc::vec::Vec;

use crate::attitude::{
    attitude_covariance, attitude_sigma, q_method, quest, radec_roll_from_attitude, svd_method,
    AttitudeSigma, Observation, RaDecRoll,
};
use crate::catalog::Stars;
use crate::error::AsteropeError;
use crate::index::pattern::{ratio_bin, ratios, separations};
use crate::index::{IndexRef, IndexView, Pair, PairIndex, PairRange, PatternIndex};
use crate::math::{abs, cos, sqrt, Mat3, Quat, Vec3, ARCSEC, PI};
use crate::scratch::{Claim, FieldStar, FitScratch, Scratch, SearchScratch, SolveScratch, Store};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LisConfig {
    /// Tolerance on inter-star angles, radians.
    pub tolerance: f64,
    /// Radius for associating a detection with a predicted catalog star, radians.
    pub match_radius: f64,
    /// Number of brightest detections used to form patterns.
    pub pattern_stars: usize,
    pub max_triads: usize,
    pub min_matches: usize,
    /// Largest accepted probability that the matches beyond the pyramid are
    /// coincidences, after correcting for every pyramid verified so far.
    pub max_chance_probability: f64,
    /// Pyramids already verified for this frame by earlier calls (other
    /// candidate focal lengths); they count toward the correction.
    pub prior_pyramids: u32,
    /// The search gives up once this many pyramids have been verified for
    /// the frame. Each attempt tightens the acceptance test, so a long
    /// search could no longer accept anything but an overwhelming match.
    pub max_pyramids: u32,
    /// Angle from the boresight to the farthest sensor corner, radians.
    pub field_radius: f64,
    /// Sensor solid angle, steradians.
    pub field_solid_angle: f64,
    /// Faintest catalog magnitude considered during verification.
    pub verify_mag_limit: f64,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct StarMatch {
    pub detection: u32,
    pub catalog_index: u32,
    pub hip: u32,
    pub mag: f64,
    pub residual_arcsec: f64,
}

/// A solved attitude without its list of matched stars, which stays in
/// the working memory (`Scratch::matches`).
#[derive(Clone, Copy, Debug)]
pub struct Fit {
    /// Attitude quaternion, ICRS -> sensor, scalar-last.
    pub q: Quat,
    pub attitude: Mat3,
    pub pointing: RaDecRoll,
    /// Number of matched stars.
    pub matches: usize,
    /// Detection indices of the confirming pyramid; `None` when the solution
    /// came from a predicted attitude instead of a pattern search.
    pub pyramid: Option<[u32; 4]>,
    pub rms_arcsec: f64,
    pub lambda_max: f64,
    /// Rotation angle between the QUEST and q-method solutions, radians.
    pub quest_q_method_delta: f64,
    /// Rotation angle between the QUEST and SVD solutions, radians.
    pub quest_svd_delta: f64,
    pub sigma: Option<AttitudeSigma>,
    /// Covariance of the error rotation about the sensor axes, square
    /// radians; `sigma` is the square root of its diagonal.
    pub covariance: Option<Mat3>,
    /// Bound on the probability that this solution is a coincidence: the
    /// binomial tail for its extra matches times the number of pyramids
    /// verified before it was accepted (Bonferroni).
    pub chance_probability: f64,
}

#[cfg(feature = "alloc")]
#[derive(Clone, Debug)]
pub struct Solution {
    /// Attitude quaternion, ICRS -> sensor, scalar-last.
    pub q: Quat,
    pub attitude: Mat3,
    pub pointing: RaDecRoll,
    pub matches: Vec<StarMatch>,
    /// Detection indices of the confirming pyramid; `None` when the solution
    /// came from a predicted attitude instead of a pattern search.
    pub pyramid: Option<[u32; 4]>,
    pub rms_arcsec: f64,
    pub lambda_max: f64,
    /// Rotation angle between the QUEST and q-method solutions, radians.
    pub quest_q_method_delta: f64,
    /// Rotation angle between the QUEST and SVD solutions, radians.
    pub quest_svd_delta: f64,
    pub sigma: Option<AttitudeSigma>,
    /// Covariance of the error rotation about the sensor axes, square
    /// radians; `sigma` is the square root of its diagonal.
    pub covariance: Option<Mat3>,
    /// Bound on the probability that this solution is a coincidence: the
    /// binomial tail for its extra matches times the number of pyramids
    /// verified before it was accepted (Bonferroni).
    pub chance_probability: f64,
}

#[cfg(feature = "alloc")]
impl Solution {
    /// A fit together with a copy of its matched stars.
    pub fn new(fit: &Fit, matches: &[StarMatch]) -> Solution {
        Solution {
            q: fit.q,
            attitude: fit.attitude,
            pointing: fit.pointing,
            matches: matches.to_vec(),
            pyramid: fit.pyramid,
            rms_arcsec: fit.rms_arcsec,
            lambda_max: fit.lambda_max,
            quest_q_method_delta: fit.quest_q_method_delta,
            quest_svd_delta: fit.quest_svd_delta,
            sigma: fit.sigma,
            covariance: fit.covariance,
            chance_probability: fit.chance_probability,
        }
    }

    /// The solution without its list of matched stars.
    pub fn fit(&self) -> Fit {
        Fit {
            q: self.q,
            attitude: self.attitude,
            pointing: self.pointing,
            matches: self.matches.len(),
            pyramid: self.pyramid,
            rms_arcsec: self.rms_arcsec,
            lambda_max: self.lambda_max,
            quest_q_method_delta: self.quest_q_method_delta,
            quest_svd_delta: self.quest_svd_delta,
            sigma: self.sigma,
            covariance: self.covariance,
            chance_probability: self.chance_probability,
        }
    }

    /// Refits the attitude to the same matches with one weight per
    /// detection (`weights[detection]`, the inverse variance of its
    /// centroid in any common unit). Matches and the acceptance statistics
    /// are kept; the attitude, residuals and uncertainty are replaced.
    /// Returns `false`, leaving the solution as it was, when the refit fails.
    pub fn reweigh<C: Stars>(&mut self, bodies: &[Vec3], catalog: &C, weights: &[f64]) -> bool {
        let mut scratch = Scratch::growing();
        let mut fit = self.fit();
        let refitted = reweigh(
            &mut fit,
            &mut self.matches,
            bodies,
            catalog,
            weights,
            &mut scratch.fit,
        );
        if !matches!(refitted, Ok(true)) {
            return false;
        }
        self.q = fit.q;
        self.attitude = fit.attitude;
        self.pointing = fit.pointing;
        self.rms_arcsec = fit.rms_arcsec;
        self.lambda_max = fit.lambda_max;
        self.quest_q_method_delta = fit.quest_q_method_delta;
        self.quest_svd_delta = fit.quest_svd_delta;
        self.sigma = fit.sigma;
        self.covariance = fit.covariance;
        true
    }
}

/// Refits `fit` to its `matches` with one weight per detection; see
/// `Solution::reweigh`. `Ok(false)` leaves the attitude as it was.
pub(crate) fn reweigh<C: Stars>(
    fit: &mut Fit,
    matches: &mut [StarMatch],
    bodies: &[Vec3],
    catalog: &C,
    weights: &[f64],
    scratch: &mut FitScratch,
) -> Result<bool, AsteropeError> {
    let FitScratch {
        given,
        squared,
        sorted,
        observations,
    } = scratch;
    observations.clear();
    for m in matches.iter() {
        let (Some(body), Some(star), Some(weight)) = (
            bodies.get(m.detection as usize),
            catalog.star(m.catalog_index as usize),
            weights.get(m.detection as usize),
        ) else {
            return Ok(false);
        };
        observations.push(Observation {
            body: *body,
            reference: star.dir,
            weight: *weight,
        })?;
    }
    let mean = observations
        .as_slice()
        .iter()
        .map(|o| o.weight)
        .sum::<f64>()
        / observations.len().max(1) as f64;
    if !(mean > 0.0 && mean.is_finite()) {
        return Ok(false);
    }
    for o in observations.as_mut_slice() {
        o.weight /= mean;
    }
    // A centroid spoiled by a hot pixel or a particle track keeps the
    // weight its brightness earned it and would drag the fit. After
    // each fit, a star whose residual is more than three times what its
    // weight allows, on a scale taken from the median star so that the
    // spoiled ones do not set it, has its weight cut in proportion
    // (Huber's weights).
    given.clear();
    for o in observations.as_slice() {
        given.push(o.weight)?;
    }
    let mut solved = match quest(observations.as_slice()) {
        Ok(solved) => solved,
        Err(_) => return Ok(false),
    };
    for _ in 0..ROBUST_ROUNDS {
        let attitude = solved.q.to_matrix();
        squared.clear();
        for (o, w) in observations.as_slice().iter().zip(given.as_slice()) {
            let residual = o.body.angle_to(attitude.mul_vec(o.reference));
            squared.push(w * residual * residual)?;
        }
        // Equal values are the same bits, so their order is not seen and
        // the sort needs no memory of its own.
        sorted.copy_from(squared.as_slice())?;
        sorted.as_mut_slice().sort_unstable_by(f64::total_cmp);
        // The median of a squared two-dimensional normal error is
        // 2 ln 2 times its variance per axis.
        let scale = sorted
            .as_slice()
            .get(sorted.len() / 2)
            .copied()
            .unwrap_or(0.0)
            / (2.0 * LN_2);
        if !(scale > 0.0) {
            break;
        }
        for ((o, w), z2) in observations
            .as_mut_slice()
            .iter_mut()
            .zip(given.as_slice())
            .zip(squared.as_slice())
        {
            let z = sqrt(z2 / scale);
            o.weight = if z > ROBUST_LIMIT {
                w * ROBUST_LIMIT / z
            } else {
                *w
            };
        }
        solved = match quest(observations.as_slice()) {
            Ok(solved) => solved,
            Err(_) => return Ok(false),
        };
    }
    let observations = observations.as_slice();
    let attitude = solved.q.to_matrix();
    let (mut sum_sq, mut weighted_sq) = (0.0, 0.0);
    for (m, o) in matches.iter_mut().zip(observations.iter()) {
        let residual = o.body.angle_to(attitude.mul_vec(o.reference));
        sum_sq += residual * residual;
        weighted_sq += o.weight * residual * residual;
        m.residual_arcsec = residual / ARCSEC;
    }
    let dof = (2 * observations.len()).saturating_sub(3).max(1) as f64;
    let unit_sigma = sqrt(weighted_sq / dof).max(0.1 * ARCSEC);
    fit.quest_q_method_delta = q_method(observations)
        .map(|(q, _)| q.angle_to(solved.q))
        .unwrap_or(f64::NAN);
    fit.quest_svd_delta = svd_method(observations)
        .map(|q| q.angle_to(solved.q))
        .unwrap_or(f64::NAN);
    fit.q = solved.q;
    fit.attitude = attitude;
    fit.pointing = radec_roll_from_attitude(&attitude);
    fit.rms_arcsec = sqrt(sum_sq / observations.len().max(1) as f64) / ARCSEC;
    fit.lambda_max = solved.lambda_max;
    fit.sigma = attitude_sigma(observations, unit_sigma);
    fit.covariance = attitude_covariance(observations, unit_sigma);
    Ok(true)
}

#[cfg(feature = "alloc")]
#[derive(Clone, Debug, Default)]
pub struct LisOutput {
    pub solution: Option<Solution>,
    pub triads_tested: u32,
    pub pyramids_tested: u32,
}

/// Result of a pattern search in lent memory; the matched stars of `fit`
/// are in `Scratch::matches`.
#[derive(Clone, Copy, Debug, Default)]
pub struct LisFit {
    pub fit: Option<Fit>,
    pub triads_tested: u32,
    pub pyramids_tested: u32,
}

const NO_LINK: u32 = u32::MAX;
/// Radius, in match radii, in which stars are gathered again around an
/// accepted attitude that matched few of them.
const REGATHER_RADII: f64 = 4.0;
/// Rounds of cutting the weight of stars that do not fit, and the
/// residual, in units of what a star's weight allows, beyond which it is cut.
const ROBUST_ROUNDS: usize = 3;
const ROBUST_LIMIT: f64 = 3.0;
const LN_2: f64 = core::f64::consts::LN_2;
/// Most rounds of fitting and associating again in the verification.
const MAX_REFINEMENT_ROUNDS: usize = 10;

fn other_end(pair: &Pair, star: u32) -> Option<u32> {
    if pair.a == star {
        Some(pair.b)
    } else if pair.b == star {
        Some(pair.a)
    } else {
        None
    }
}

struct Search<'s, 'a, C> {
    bodies: &'s [Vec3],
    index: IndexView<'s>,
    catalog: &'s C,
    config: &'s LisConfig,
    /// Head of each index star's partner list, valid when its stamp matches.
    head: &'s mut Store<'a, u32>,
    stamp: &'s mut Store<'a, u32>,
    generation: u32,
    /// `(partner, next link)` arena for the partner lists.
    links: &'s mut Store<'a, (u32, u32)>,
    triangles: [[u32; 3]; MAX_TRIANGLES],
    triangle_count: usize,
}

const MAX_TRIANGLES: usize = 48;

impl<C: Stars> Search<'_, '_, C> {
    fn leg(&self, a: usize, b: usize) -> Option<f64> {
        Some(self.bodies.get(a)?.angle_to(*self.bodies.get(b)?))
    }

    fn range(&self, angle: f64) -> PairRange<'_> {
        self.index
            .range(angle - self.config.tolerance, angle + self.config.tolerance)
    }

    fn dir(&self, star: u32) -> Option<Vec3> {
        self.index.star(star).map(|s| s.dir)
    }

    /// Catalog triangles whose three legs match the observed triad `(i, j, k)`.
    /// Returns false when the triad is too ambiguous to be useful.
    fn match_triangles(&mut self, i: usize, j: usize, k: usize) -> Result<bool, AsteropeError> {
        self.triangle_count = 0;
        let (Some(ij), Some(ik), Some(jk)) = (self.leg(i, j), self.leg(i, k), self.leg(j, k))
        else {
            return Ok(false);
        };
        let tolerance = self.config.tolerance;
        let index = self.index;
        let candidates = |angle: f64| index.range(angle - tolerance, angle + tolerance).len();

        // The leg with the most candidate pairs is tested directly; the other
        // two meet at the "hub" vertex and are searched through the index.
        // `slots` records where hub, a and b sit in the caller's (i, j, k).
        let (n_ij, n_ik, n_jk) = (candidates(ij), candidates(ik), candidates(jk));
        let (hub, a, b, hub_a, hub_b, a_b, slots) = if n_jk >= n_ij && n_jk >= n_ik {
            (i, j, k, ij, ik, jk, [0usize, 1, 2])
        } else if n_ik >= n_ij {
            (j, i, k, ij, jk, ik, [1, 0, 2])
        } else {
            (k, i, j, ik, jk, ij, [2, 0, 1])
        };
        let (Some(b_hub), Some(b_a), Some(b_b)) =
            (self.bodies.get(hub), self.bodies.get(a), self.bodies.get(b))
        else {
            return Ok(false);
        };
        let observed_handedness = b_hub.triple(*b_a, *b_b);
        let (ij, ik, jk) = (hub_a, hub_b, a_b);

        self.build_partners(ik)?;

        // The third leg is tested directly on the catalog directions.
        let cos_far = cos((jk + tolerance).min(PI));
        let cos_near = cos((jk - tolerance).max(0.0));
        let (head, stamp, links) = (
            self.head.as_slice(),
            self.stamp.as_slice(),
            self.links.as_slice(),
        );

        for pair in index.range(ij - tolerance, ij + tolerance) {
            for (star_i, star_j) in [(pair.a, pair.b), (pair.b, pair.a)] {
                let slot = star_i as usize;
                if stamp.get(slot) != Some(&self.generation) {
                    continue;
                }
                let (Some(ri), Some(rj)) = (index.star(star_i), index.star(star_j)) else {
                    continue;
                };
                let mut cursor = head.get(slot).copied().unwrap_or(NO_LINK);
                while let Some((star_k, next)) = links.get(cursor as usize).copied() {
                    cursor = next;
                    if star_k == star_j {
                        continue;
                    }
                    let Some(rk) = index.star(star_k) else {
                        continue;
                    };
                    let alignment = rj.dir.dot(rk.dir);
                    if alignment < cos_far || alignment > cos_near {
                        continue;
                    }
                    // Mirror-image triangles share all three legs; the sign of
                    // the triple product separates them.
                    let handedness = ri.dir.triple(rj.dir, rk.dir);
                    if abs(observed_handedness) > 1e-7 && handedness * observed_handedness < 0.0 {
                        continue;
                    }
                    let Some(entry) = self.triangles.get_mut(self.triangle_count) else {
                        return Ok(false);
                    };
                    let mut triangle = [0u32; 3];
                    for (slot, star) in slots.iter().zip([star_i, star_j, star_k]) {
                        if let Some(corner) = triangle.get_mut(*slot) {
                            *corner = star;
                        }
                    }
                    *entry = triangle;
                    self.triangle_count += 1;
                }
            }
        }
        Ok(true)
    }

    /// Builds, for every index star, the list of partners whose separation
    /// from it matches `angle`. A generation stamp makes clearing the list
    /// heads free between calls.
    fn build_partners(&mut self, angle: f64) -> Result<(), AsteropeError> {
        let tolerance = self.config.tolerance;
        self.generation = self.generation.wrapping_add(1);
        if self.generation == 0 {
            self.stamp.as_mut_slice().fill(0);
            self.generation = 1;
        }
        self.links.clear();
        for pair in self.index.range(angle - tolerance, angle + tolerance) {
            for (from, to) in [(pair.a, pair.b), (pair.b, pair.a)] {
                let slot = from as usize;
                let (Some(stamp), Some(head)) = (
                    self.stamp.as_mut_slice().get_mut(slot),
                    self.head.as_mut_slice().get_mut(slot),
                ) else {
                    continue;
                };
                let previous = if *stamp == self.generation {
                    *head
                } else {
                    NO_LINK
                };
                *stamp = self.generation;
                *head = self.links.len() as u32;
                self.links.push((to, previous))?;
            }
        }
        Ok(())
    }

    /// Fourth catalog star consistent with observed star `r` for a matched triangle.
    fn confirm(&self, triad: [usize; 3], triangle: [u32; 3], r: usize) -> Option<u32> {
        let [i, j, k] = triad;
        let [star_i, star_j, star_k] = triangle;
        let (ir, jr, kr) = (self.leg(i, r)?, self.leg(j, r)?, self.leg(k, r)?);
        let (dir_j, dir_k) = (self.dir(star_j)?, self.dir(star_k)?);
        let tolerance = self.config.tolerance;
        self.range(ir).iter().find_map(|pair| {
            let candidate = other_end(&pair, star_i)?;
            if candidate == star_j || candidate == star_k {
                return None;
            }
            let dir = self.dir(candidate)?;
            (abs(dir.angle_to(dir_j) - jr) <= tolerance
                && abs(dir.angle_to(dir_k) - kr) <= tolerance)
                .then_some(candidate)
        })
    }
}

/// Detections, catalog and tolerances shared by every attitude solve.
struct Scene<'a, C> {
    bodies: &'a [Vec3],
    catalog: &'a C,
    config: &'a LisConfig,
}

/// One observation for every `(detection, place in the field)` pair.
fn observations(
    bodies: &[Vec3],
    field: &[FieldStar],
    pairs: &[(u32, u32)],
    out: &mut Store<Observation>,
) -> Result<(), AsteropeError> {
    out.clear();
    for (detection, slot) in pairs {
        if let (Some(body), Some(star)) =
            (bodies.get(*detection as usize), field.get(*slot as usize))
        {
            out.push(Observation {
                body: *body,
                reference: star.dir,
                weight: 1.0,
            })?;
        }
    }
    Ok(())
}

/// Associates every detection with the nearest predicted field star within
/// `radius` radians, as `(detection, place in the field)`.
fn associate(
    bodies: &[Vec3],
    attitude: &Mat3,
    field: &[FieldStar],
    radius: f64,
    predicted: &mut Store<Vec3>,
    claims: &mut Store<Claim>,
    out: &mut Store<(u32, u32)>,
) -> Result<(), AsteropeError> {
    let cos_radius = cos(radius);
    predicted.clear();
    predicted.reserve(field.len());
    claims.reserve(bodies.len());
    for star in field {
        predicted.push(attitude.mul_vec(star.dir))?;
    }
    claims.clear();
    for (detection, body) in bodies.iter().enumerate() {
        let mut best: Option<(u32, f64)> = None;
        for (slot, direction) in predicted.as_slice().iter().enumerate() {
            let alignment = direction.dot(*body);
            if alignment >= cos_radius && best.is_none_or(|(_, a)| alignment > a) {
                best = Some((slot as u32, alignment));
            }
        }
        let Some((slot, alignment)) = best else {
            continue;
        };
        match claims
            .as_mut_slice()
            .iter_mut()
            .find(|(_, s, _)| *s == slot)
        {
            Some(existing) if alignment > existing.2 => {
                *existing = (detection as u32, slot, alignment);
            }
            Some(_) => {}
            None => claims.push((detection as u32, slot, alignment))?,
        }
    }
    out.clear();
    for (detection, slot, _) in claims.as_slice() {
        out.push((*detection, *slot))?;
    }
    Ok(())
}

/// How one attitude solve starts.
struct Start<'a> {
    initial: &'a Mat3,
    /// Matches that must survive, as `(detection, catalog index)`: the
    /// pyramid, or nothing when starting from a predicted attitude.
    seed: &'a [(u32, u32)],
    pyramid: Option<[u32; 4]>,
    attempts: u32,
    /// Association radius of the first pass, radians.
    first_radius: f64,
    /// The matched stars go to the scratch's `wider` list instead of its
    /// `matches`, so that an earlier result is kept beside this one.
    second_attempt: bool,
}

impl<C: Stars> Scene<'_, C> {
    /// Solves the attitude starting from `start.initial`: associates every
    /// detection with the catalog, refits, and applies the acceptance test.
    fn solve_from(
        &self,
        start: &Start,
        scratch: &mut SolveScratch,
    ) -> Result<Option<Fit>, AsteropeError> {
        let SolveScratch {
            field,
            predicted,
            claims,
            matched,
            again,
            observations: fitted,
            matches,
            wider,
        } = scratch;
        let out = if start.second_attempt { wider } else { matches };
        out.clear();

        let first_radius = start.first_radius;
        let boresight = start.initial.r2;
        let margin = 2.0 * first_radius.max(self.config.match_radius);
        let reach = (self.config.field_radius + margin).min(PI);
        let cos_field = cos(reach);
        let cos_inside = cos(self.config.field_radius);
        let mut inside = 0usize;
        field.clear();
        self.catalog.gather(
            boresight,
            reach,
            self.config.verify_mag_limit,
            |catalog_index, star| {
                let alignment = star.dir.dot(boresight);
                if alignment >= cos_inside {
                    inside += 1;
                }
                if alignment >= cos_field {
                    field.push(FieldStar::new(catalog_index, star))?;
                }
                Ok(())
            },
        )?;
        let field = field.as_slice();

        // The pyramid by its places in the field. A pyramid star outside
        // the field can not be matched, and the solution would be turned
        // away for it in the end.
        let mut seeded = [(0u32, 0u32); 4];
        let Some(seeded) = seeded.get_mut(..start.seed.len()) else {
            return Ok(None);
        };
        for (target, (detection, catalog_index)) in seeded.iter_mut().zip(start.seed) {
            let Some(slot) = field
                .iter()
                .position(|star| star.catalog_index == *catalog_index)
            else {
                return Ok(None);
            };
            *target = (*detection, slot as u32);
        }
        let seed: &[(u32, u32)] = seeded;

        associate(
            self.bodies,
            start.initial,
            field,
            first_radius,
            predicted,
            claims,
            matched,
        )?;
        if matched.len() < 4 {
            return Ok(None);
        }
        // With nothing but the pyramid matched, refining would reproduce the
        // same attitude and the same four matches.
        if !seed.is_empty()
            && matched.len() == seed.len()
            && seed.iter().all(|pair| matched.as_slice().contains(pair))
        {
            return Ok(None);
        }
        observations(self.bodies, field, matched.as_slice(), fitted)?;
        let Ok(mut solution) = quest(fitted.as_slice()) else {
            return Ok(None);
        };
        // Fit, associate again, and repeat while that brings more stars in.
        // A first fit to stars that lie close together leaves the roll loose
        // and the far stars out of reach; each round pulls in the nearest
        // of them and tightens it. Two rounds are always made.
        for round in 0..MAX_REFINEMENT_ROUNDS {
            associate(
                self.bodies,
                &solution.q.to_matrix(),
                field,
                self.config.match_radius,
                predicted,
                claims,
                again,
            )?;
            if again.len() < 4 {
                return Ok(None);
            }
            let grew = again.len() > matched.len();
            matched.copy_from(again.as_slice())?;
            observations(self.bodies, field, matched.as_slice(), fitted)?;
            solution = match quest(fitted.as_slice()) {
                Ok(solution) => solution,
                Err(_) => return Ok(None),
            };
            if round >= 1 && !grew {
                break;
            }
        }
        let matched = matched.as_slice();
        if seed.iter().any(|pair| !matched.contains(pair)) {
            return Ok(None);
        }

        // Stars per steradian near the boresight times the association disc
        // gives the chance that an unrelated detection lands on a catalog star.
        let cap_solid_angle = 2.0 * PI * (1.0 - cos_inside);
        let density = inside as f64 / cap_solid_angle.max(1e-12);
        let disc = PI * self.config.match_radius * self.config.match_radius;
        let single = (density * disc).min(1.0);
        let extra = matched.len().saturating_sub(seed.len());
        let trials = self.bodies.len().saturating_sub(seed.len());
        // Every verified pyramid is another chance for a coincidence, so the
        // tail probability is scaled by the number of attempts (Bonferroni).
        let chance_probability =
            (binomial_tail(trials, extra, single) * f64::from(start.attempts.max(1))).min(1.0);
        if matched.len() < self.config.min_matches
            || chance_probability > self.config.max_chance_probability
        {
            return Ok(None);
        }

        observations(self.bodies, field, matched, fitted)?;
        let fitted = fitted.as_slice();
        let attitude = solution.q.to_matrix();
        let mut sum_sq = 0.0;
        for ((detection, slot), o) in matched.iter().zip(fitted.iter()) {
            let Some(star) = field.get(*slot as usize) else {
                continue;
            };
            let residual = o.body.angle_to(attitude.mul_vec(o.reference));
            sum_sq += residual * residual;
            out.push(StarMatch {
                detection: *detection,
                catalog_index: star.catalog_index,
                hip: star.hip,
                mag: star.mag,
                residual_arcsec: residual / ARCSEC,
            })?;
        }
        let rms = sqrt(sum_sq / out.len().max(1) as f64);
        // Per-star direction error from the fit, floored so a perfect fit of
        // few stars does not claim zero uncertainty.
        let dof = (2 * out.len()).saturating_sub(3).max(1) as f64;
        let star_sigma = sqrt(sum_sq / dof).max(0.1 * ARCSEC);
        let quest_q_method_delta = q_method(fitted)
            .map(|(q, _)| q.angle_to(solution.q))
            .unwrap_or(f64::NAN);
        let quest_svd_delta = svd_method(fitted)
            .map(|q| q.angle_to(solution.q))
            .unwrap_or(f64::NAN);

        Ok(Some(Fit {
            q: solution.q,
            attitude,
            pointing: radec_roll_from_attitude(&attitude),
            matches: out.len(),
            pyramid: start.pyramid,
            rms_arcsec: rms / ARCSEC,
            lambda_max: solution.lambda_max,
            quest_q_method_delta,
            quest_svd_delta,
            sigma: attitude_sigma(fitted, star_sigma),
            covariance: attitude_covariance(fitted, star_sigma),
            chance_probability,
        }))
    }
}

impl<C: Stars> Scene<'_, C> {
    /// Tests four detections taken for four catalog stars against the
    /// whole field. `attempts` counts this candidate and those before it.
    fn verify(
        &self,
        pyramid: [usize; 4],
        stars: [u32; 4],
        attempts: u32,
        scratch: &mut SolveScratch,
    ) -> Result<Option<Fit>, AsteropeError> {
        let mut seed = [(0u32, 0u32); 4];
        for (target, (d, s)) in seed.iter_mut().zip(pyramid.iter().zip(stars.iter())) {
            *target = (*d as u32, *s);
        }
        let scene = self;
        let mut first_fit = [Observation {
            body: Vec3::ZERO,
            reference: Vec3::ZERO,
            weight: 1.0,
        }; 4];
        let mut known = 0;
        for (detection, catalog_index) in seed {
            if let (Some(body), Some(star), Some(slot)) = (
                self.bodies.get(detection as usize),
                self.catalog.star(catalog_index as usize),
                first_fit.get_mut(known),
            ) {
                slot.body = *body;
                slot.reference = star.dir;
                known += 1;
            }
        }
        let Ok(initial) = quest(first_fit.get(..known).unwrap_or(&[])) else {
            return Ok(None);
        };
        let initial = initial.q.to_matrix();
        let [a, b, c, d] = pyramid;
        let pyramid = Some([a as u32, b as u32, c as u32, d as u32]);
        let first = scene.solve_from(
            &Start {
                initial: &initial,
                seed: &seed,
                pyramid,
                attempts,
                first_radius: self.config.match_radius,
                second_attempt: false,
            },
            scratch,
        )?;
        let Some(first) = first else {
            return Ok(None);
        };
        // A fit that rests on a few stars close together, one of them
        // perhaps mismatched, can be off about the boresight by more than
        // the match radius reaches at the far side of the field. When under
        // half the detections were matched, the stars are gathered again in
        // a wider ring around the attitude found, and the result is kept if
        // it explains more of them.
        if 2 * first.matches < self.bodies.len() {
            let wider = scene.solve_from(
                &Start {
                    initial: &first.attitude,
                    seed: &[],
                    pyramid,
                    attempts,
                    first_radius: REGATHER_RADII * self.config.match_radius,
                    second_attempt: true,
                },
                scratch,
            )?;
            if let Some(wider) = wider {
                if wider.matches > first.matches {
                    scratch.matches.copy_from(scratch.wider.as_slice())?;
                    return Ok(Some(wider));
                }
            }
        }
        Ok(Some(first))
    }
}

impl<C: Stars> Search<'_, '_, C> {
    fn verify(
        &self,
        pyramid: [usize; 4],
        stars: [u32; 4],
        attempts: u32,
        scratch: &mut SolveScratch,
    ) -> Result<Option<Fit>, AsteropeError> {
        let mut places = [0u32; 4];
        for (target, s) in places.iter_mut().zip(stars.iter()) {
            let Some(star) = self.index.star(*s) else {
                return Ok(None);
            };
            *target = star.catalog_index;
        }
        self.scene().verify(pyramid, places, attempts, scratch)
    }

    fn scene(&self) -> Scene<'_, C> {
        Scene {
            bodies: self.bodies,
            catalog: self.catalog,
            config: self.config,
        }
    }
}

/// Solves the attitude from a predicted one, without a pattern search: the
/// tracking step of a star tracker. Detections are associated with catalog
/// stars within `window` radians of their predicted positions, then refined
/// and accepted exactly like a pattern-search solution. `bodies` are
/// sensor-frame unit vectors of the detections.
#[cfg(feature = "alloc")]
pub fn solve_from_prior<C: Stars>(
    bodies: &[Vec3],
    catalog: &C,
    prior: &Mat3,
    window: f64,
    config: &LisConfig,
) -> Option<Solution> {
    let mut scratch = Scratch::growing();
    let fit = prior_fit(bodies, catalog, prior, window, config, &mut scratch.solve).ok()??;
    Some(Solution::new(&fit, scratch.matches()))
}

/// `solve_from_prior` in lent memory.
pub(crate) fn prior_fit<C: Stars>(
    bodies: &[Vec3],
    catalog: &C,
    prior: &Mat3,
    window: f64,
    config: &LisConfig,
    scratch: &mut SolveScratch,
) -> Result<Option<Fit>, AsteropeError> {
    scratch.matches.clear();
    if !(window > 0.0) || !(config.match_radius > 0.0) {
        return Ok(None);
    }
    Scene {
        bodies,
        catalog,
        config,
    }
    .solve_from(
        &Start {
            initial: prior,
            seed: &[],
            pyramid: None,
            attempts: 1,
            first_radius: window,
            second_attempt: false,
        },
        scratch,
    )
}

/// `P(X >= k)` for `X ~ Binomial(n, p)`.
pub fn binomial_tail(n: usize, k: usize, p: f64) -> f64 {
    if k == 0 {
        return 1.0;
    }
    if k > n || p <= 0.0 {
        return 0.0;
    }
    if p >= 1.0 {
        return 1.0;
    }
    let mut term = crate::math::pow(1.0 - p, n as f64);
    let mut below = 0.0;
    for i in 0..k {
        below += term;
        term *= (n - i) as f64 / (i + 1) as f64 * p / (1.0 - p);
    }
    (1.0 - below).clamp(0.0, 1.0)
}

/// Identifies the stars behind `bodies` (sensor-frame unit vectors, brightest
/// first) and solves for the attitude.
#[cfg(feature = "alloc")]
pub fn identify<C: Stars>(
    bodies: &[Vec3],
    index: &PairIndex,
    catalog: &C,
    config: &LisConfig,
) -> LisOutput {
    let mut scratch = Scratch::growing();
    let found = search(
        bodies,
        index.into(),
        catalog,
        config,
        &mut scratch.search,
        &mut scratch.solve,
    );
    match found {
        Ok(found) => LisOutput {
            solution: found.fit.map(|fit| Solution::new(&fit, scratch.matches())),
            triads_tested: found.triads_tested,
            pyramids_tested: found.pyramids_tested,
        },
        // Memory that grows is never refused.
        Err(_) => LisOutput::default(),
    }
}

/// The pattern search in lent memory: the matched stars of the result are
/// in `Scratch::matches`. Fails with `OutOfScratch` when the memory is
/// smaller than the search needs.
pub fn identify_in<C: Stars>(
    bodies: &[Vec3],
    index: &PairIndex,
    catalog: &C,
    config: &LisConfig,
    scratch: &mut Scratch,
) -> Result<LisFit, AsteropeError> {
    search(
        bodies,
        index.into(),
        catalog,
        config,
        &mut scratch.search,
        &mut scratch.solve,
    )
}

/// [`identify`] with either kind of index.
#[cfg(feature = "alloc")]
pub fn identify_with<'i, C: Stars>(
    bodies: &[Vec3],
    index: impl Into<IndexRef<'i>>,
    catalog: &C,
    config: &LisConfig,
) -> LisOutput {
    let mut scratch = Scratch::growing();
    let found = search(
        bodies,
        index.into(),
        catalog,
        config,
        &mut scratch.search,
        &mut scratch.solve,
    );
    match found {
        Ok(found) => LisOutput {
            solution: found.fit.map(|fit| Solution::new(&fit, scratch.matches())),
            triads_tested: found.triads_tested,
            pyramids_tested: found.pyramids_tested,
        },
        Err(_) => LisOutput::default(),
    }
}

/// [`identify_in`] with either kind of index. A pattern table built from
/// another catalog is refused with `IndexCatalogMismatch`.
pub fn identify_with_in<'i, C: Stars>(
    bodies: &[Vec3],
    index: impl Into<IndexRef<'i>>,
    catalog: &C,
    config: &LisConfig,
    scratch: &mut Scratch,
) -> Result<LisFit, AsteropeError> {
    search(
        bodies,
        index.into(),
        catalog,
        config,
        &mut scratch.search,
        &mut scratch.solve,
    )
}

pub(crate) fn search<C: Stars>(
    bodies: &[Vec3],
    index: IndexRef,
    catalog: &C,
    config: &LisConfig,
    memory: &mut SearchScratch,
    solve: &mut SolveScratch,
) -> Result<LisFit, AsteropeError> {
    match index {
        IndexRef::Pairs(index) => search_pairs(bodies, index, catalog, config, memory, solve),
        IndexRef::Patterns(index) => search_patterns(bodies, index, catalog, config, solve),
    }
}

/// Most detections that patterns are formed from.
const MAX_PICKS: usize = 16;
/// Most sets of ratio bins looked up for one pattern of detections.
const MAX_KEYS: usize = 243;
/// Allowance, in radians, for the single precision of the table's star
/// directions when a stored pattern is first compared with an observed one.
const TABLE_SLACK: f64 = 1e-5;
/// Stored patterns remembered while one observed pattern is looked up, so
/// that one reached from two sets of bins is tested once.
const SEEN: usize = 8;
/// Which of the six separations (01, 02, 03, 12, 13, 23) joins two corners.
const EDGE: [[usize; 4]; 4] = [[0, 0, 1, 2], [0, 0, 3, 4], [1, 3, 0, 5], [2, 4, 5, 0]];
const ORDERS: [[usize; 4]; 24] = [
    [0, 1, 2, 3],
    [0, 1, 3, 2],
    [0, 2, 1, 3],
    [0, 2, 3, 1],
    [0, 3, 1, 2],
    [0, 3, 2, 1],
    [1, 0, 2, 3],
    [1, 0, 3, 2],
    [1, 2, 0, 3],
    [1, 2, 3, 0],
    [1, 3, 0, 2],
    [1, 3, 2, 0],
    [2, 0, 1, 3],
    [2, 0, 3, 1],
    [2, 1, 0, 3],
    [2, 1, 3, 0],
    [2, 3, 0, 1],
    [2, 3, 1, 0],
    [3, 0, 1, 2],
    [3, 0, 2, 1],
    [3, 1, 0, 2],
    [3, 1, 2, 0],
    [3, 2, 0, 1],
    [3, 2, 1, 0],
];

fn edge(separations: &[f64; 6], a: usize, b: usize) -> Option<f64> {
    separations.get(*EDGE.get(a)?.get(b)?).copied()
}

/// One observed pattern being looked up in the table.
struct Quad<'s> {
    /// Detection indices of its four stars.
    detections: [usize; 4],
    dirs: [Vec3; 4],
    separations: [f64; 6],
    /// Cosines between which the smallest product of two directions of a
    /// stored pattern must lie for its largest separation to agree.
    cos_low: f64,
    cos_high: f64,
    seen: [[u32; 4]; SEEN],
    seen_count: usize,
    tolerance: f64,
    config: &'s LisConfig,
}

/// The pattern search over a table of four-star patterns. It takes no
/// working memory beyond what the verification of a candidate uses.
fn search_patterns<C: Stars>(
    bodies: &[Vec3],
    index: &PatternIndex,
    catalog: &C,
    config: &LisConfig,
    solve: &mut SolveScratch,
) -> Result<LisFit, AsteropeError> {
    let mut output = LisFit::default();
    solve.matches.clear();
    if bodies.len() < 4 || !(config.tolerance > 0.0) || !(config.match_radius > 0.0) {
        return Ok(output);
    }
    if catalog.records_crc() != index.catalog_crc() {
        return Err(AsteropeError::IndexCatalogMismatch);
    }
    let view = index.view();
    let table = index.config();
    let tolerance = config.tolerance;
    let bins = view.bins();

    // The table holds no star that has a brighter one within its
    // separation; the detections are thinned the same way.
    let cos_close = cos((table.separation - 2.0 * tolerance).max(0.0));
    let mut picks = [0usize; MAX_PICKS];
    let mut count = 0;
    let most = config.pattern_stars.min(MAX_PICKS);
    for (detection, body) in bodies.iter().enumerate() {
        if count >= most {
            break;
        }
        let crowded = picks.iter().take(count).any(|pick| {
            bodies
                .get(*pick)
                .is_some_and(|other| other.dot(*body) > cos_close)
        });
        if crowded {
            continue;
        }
        if let Some(slot) = picks.get_mut(count) {
            *slot = detection;
            count += 1;
        }
    }

    let scene = Scene {
        bodies,
        catalog,
        config,
    };
    // Patterns of the brightest detections first.
    for d in 3..count {
        for c in 2..d {
            for b in 1..c {
                for a in 0..b {
                    if output.triads_tested as usize >= config.max_triads {
                        solve.matches.clear();
                        return Ok(output);
                    }
                    output.triads_tested += 1;
                    let mut detections = [0usize; 4];
                    let mut dirs = [Vec3::ZERO; 4];
                    for ((detection, dir), pick) in
                        detections.iter_mut().zip(dirs.iter_mut()).zip([a, b, c, d])
                    {
                        let (Some(at), Some(body)) = (
                            picks.get(pick),
                            picks.get(pick).and_then(|at| bodies.get(*at)),
                        ) else {
                            continue;
                        };
                        *detection = *at;
                        *dir = *body;
                    }
                    let six = separations(&dirs);
                    let (largest, five) = ratios(&six);
                    if !(largest <= table.max_angle + tolerance)
                        || !(largest >= table.min_angle - tolerance)
                        || !(largest > 0.0)
                    {
                        continue;
                    }
                    let spread = 2.0 * tolerance / largest + 1e-9;
                    let low = five.map(|ratio| ratio_bin((ratio - spread).max(0.0), bins));
                    let high = five.map(|ratio| ratio_bin((ratio + spread).min(1.0), bins));
                    let keys = low
                        .iter()
                        .zip(high.iter())
                        .fold(1usize, |n, (l, h)| n.saturating_mul((h - l) as usize + 1));
                    if keys > MAX_KEYS {
                        continue;
                    }
                    let mut quad = Quad {
                        detections,
                        dirs,
                        separations: six,
                        cos_low: cos((largest + tolerance + TABLE_SLACK).min(PI)),
                        cos_high: cos((largest - tolerance - TABLE_SLACK).max(0.0)),
                        seen: [[u32::MAX; 4]; SEEN],
                        seen_count: 0,
                        tolerance,
                        config,
                    };
                    let mut key = low;
                    loop {
                        let stop = view.probe(&key, |stars| {
                            quad.test(stars, &view, &scene, &mut output, solve)
                        })?;
                        if stop {
                            if output.fit.is_none() {
                                solve.matches.clear();
                            }
                            return Ok(output);
                        }
                        if !advance(&mut key, &low, &high) {
                            break;
                        }
                    }
                }
            }
        }
    }
    solve.matches.clear();
    Ok(output)
}

/// Steps `key` to the next set of bins between `low` and `high`, the last
/// ratio running fastest; `false` once every set has been given.
fn advance(key: &mut [u32; 5], low: &[u32; 5], high: &[u32; 5]) -> bool {
    for ((value, first), last) in key.iter_mut().zip(low).zip(high).rev() {
        if *value < *last {
            *value += 1;
            return true;
        }
        *value = *first;
    }
    false
}

impl Quad<'_> {
    /// Compares a stored pattern with the observed one and, when its
    /// separations agree in some order of its stars, verifies it against
    /// the field. `true` ends the search: a solution, or a spent budget.
    fn test<C: Stars>(
        &mut self,
        stars: [u32; 4],
        view: &crate::index::PatternView,
        scene: &Scene<C>,
        output: &mut LisFit,
        solve: &mut SolveScratch,
    ) -> Result<bool, AsteropeError> {
        let mut places = [0u32; 4];
        let mut stored = [Vec3::ZERO; 4];
        for ((place, dir), star) in places.iter_mut().zip(stored.iter_mut()).zip(stars) {
            let Some(entry) = view.star(star) else {
                return Ok(false);
            };
            *place = entry.catalog_index;
            *dir = entry.dir;
        }
        let [p, q, r, s] = stored;
        let smallest = [p.dot(q), p.dot(r), p.dot(s), q.dot(r), q.dot(s), r.dot(s)]
            .into_iter()
            .fold(f64::INFINITY, f64::min);
        if !(smallest >= self.cos_low && smallest <= self.cos_high) {
            return Ok(false);
        }
        if self.seen.iter().take(self.seen_count).any(|s| *s == stars) {
            return Ok(false);
        }
        if let Some(slot) = self.seen.get_mut(self.seen_count) {
            *slot = stars;
            self.seen_count += 1;
        }

        // From here on the stars are the catalog's own, where it has them
        // for the epoch and the observer.
        let mut exact = [Vec3::ZERO; 4];
        for (dir, place) in exact.iter_mut().zip(places) {
            let Some(star) = scene.catalog.star(place as usize) else {
                return Ok(false);
            };
            *dir = star.dir;
        }
        let six = separations(&exact);
        let [o0, o1, o2, _] = self.dirs;
        let observed_handedness = o0.triple(o1, o2);
        for order in &ORDERS {
            let mut agree = true;
            for i in 0..4 {
                for j in (i + 1)..4 {
                    let (Some(oi), Some(oj)) = (order.get(i), order.get(j)) else {
                        continue;
                    };
                    let (Some(seen), Some(known)) =
                        (edge(&self.separations, i, j), edge(&six, *oi, *oj))
                    else {
                        continue;
                    };
                    agree &= abs(seen - known) <= self.tolerance;
                }
            }
            if !agree {
                continue;
            }
            let [c0, c1, c2, c3] = order.map(|at| exact.get(at).copied().unwrap_or(Vec3::ZERO));
            let _ = c3;
            // A pattern and its mirror image share every separation.
            let handedness = c0.triple(c1, c2);
            if abs(observed_handedness) > 1e-12 && handedness * observed_handedness < 0.0 {
                continue;
            }
            let attempts = self
                .config
                .prior_pyramids
                .saturating_add(output.pyramids_tested)
                .saturating_add(1);
            if attempts > self.config.max_pyramids {
                return Ok(true);
            }
            output.pyramids_tested += 1;
            let ordered = order.map(|at| places.get(at).copied().unwrap_or(u32::MAX));
            if let Some(fit) = scene.verify(self.detections, ordered, attempts, solve)? {
                output.fit = Some(fit);
                return Ok(true);
            }
        }
        Ok(false)
    }
}

fn search_pairs<C: Stars>(
    bodies: &[Vec3],
    index: &PairIndex,
    catalog: &C,
    config: &LisConfig,
    memory: &mut SearchScratch,
    solve: &mut SolveScratch,
) -> Result<LisFit, AsteropeError> {
    let mut output = LisFit::default();
    solve.matches.clear();
    let n = bodies.len().min(config.pattern_stars);
    if n < 4 || !(config.tolerance > 0.0) || !(config.match_radius > 0.0) {
        return Ok(output);
    }
    memory.head.fill(index.star_count(), NO_LINK)?;
    memory.stamp.fill(index.star_count(), 0)?;
    memory.links.clear();
    let mut search = Search {
        bodies,
        index: index.view(),
        catalog,
        config,
        head: &mut memory.head,
        stamp: &mut memory.stamp,
        generation: 0,
        links: &mut memory.links,
        triangles: [[0; 3]; MAX_TRIANGLES],
        triangle_count: 0,
    };

    // Mortari's triad ordering: stepping by index offsets keeps a single
    // spurious star from occupying a long run of consecutive triads.
    for dj in 1..=(n - 2) {
        for dk in 1..=(n - dj - 1) {
            for i in 0..(n - dj - dk) {
                let j = i + dj;
                let k = j + dk;
                if output.triads_tested as usize >= config.max_triads {
                    solve.matches.clear();
                    return Ok(output);
                }
                output.triads_tested += 1;
                if !search.match_triangles(i, j, k)? {
                    continue;
                }
                for t in 0..search.triangle_count {
                    let Some(triangle) = search.triangles.get(t).copied() else {
                        continue;
                    };
                    for r in (0..n).filter(|r| *r != i && *r != j && *r != k) {
                        let Some(fourth) = search.confirm([i, j, k], triangle, r) else {
                            continue;
                        };
                        let attempts = config
                            .prior_pyramids
                            .saturating_add(output.pyramids_tested)
                            .saturating_add(1);
                        if attempts > config.max_pyramids {
                            solve.matches.clear();
                            return Ok(output);
                        }
                        output.pyramids_tested += 1;
                        let [a, b, c] = triangle;
                        if let Some(fit) =
                            search.verify([i, j, k, r], [a, b, c, fourth], attempts, solve)?
                        {
                            output.fit = Some(fit);
                            return Ok(output);
                        }
                    }
                }
            }
        }
    }
    solve.matches.clear();
    Ok(output)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn binomial_tail_matches_direct_sums() {
        assert_eq!(binomial_tail(10, 0, 0.3), 1.0);
        assert_eq!(binomial_tail(3, 4, 0.3), 0.0);
        assert!((binomial_tail(1, 1, 0.25) - 0.25).abs() < 1e-15);
        let exact = 1.0 - 0.9f64.powi(5) - 5.0 * 0.1 * 0.9f64.powi(4);
        assert!((binomial_tail(5, 2, 0.1) - exact).abs() < 1e-12);
    }
}

//! The attitude filter with more to estimate: gyro scale factors and the
//! mounting of further star tracker heads.
//!
//! [`crate::filter::AttitudeFilter`] is left as it is and gives the bits
//! it always gave. This one has the same attitude and gyro bias and adds,
//! each only when asked for,
//!
//! - a scale factor for each gyro axis, the gyro being modelled as
//!   `measured = (1 + scale) * rate + bias + white noise`;
//! - for each head after the first, a small rotation between where it is
//!   said to be mounted and where it is. The first head defines the body
//!   axes, without which a common rotation of every head could not be told
//!   from a rotation of the body.
//!
//! The state is an eighteen-vector of errors (attitude, bias, scale, three
//! mountings) with a fixed covariance of that size; states that are not
//! asked for stay exactly zero in it. A star fix is one head's attitude,
//! turned into the body axes by its nominal mounting, with the full
//! covariance of its error rotation. Nothing is allocated.
//!
//! A scale factor shows only while the body turns, and a mounting only
//! when that head and the first both report. Until then their variances
//! stay where they started, which `tests/filter_consistency.rs` checks.

use crate::filter::{GyroNoise, Innovation};
use crate::math::{cos, sin, sqrt, Mat3, Quat, Vec3};
use crate::track::rotation_increment;

/// Error states: attitude, gyro bias, gyro scale, and the mounting of
/// heads 1, 2 and 3.
pub const STATES: usize = 18;
/// Heads the filter takes fixes from; the first is the reference.
pub const MAX_HEADS: usize = 4;

const ATTITUDE: usize = 0;
const BIAS: usize = 3;
const SCALE: usize = 6;
const MOUNTING: usize = 9;

type Square = [[f64; STATES]; STATES];
type Tall = [[f64; 3]; STATES];

/// How fast the states wander, as spectral densities.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FilterNoise {
    pub gyro: GyroNoise,
    /// Random walk of each scale factor, 1 / sqrt(s).
    pub scale_walk: f64,
    /// Random walk of each mounting, rad / sqrt(s): how fast heat bends
    /// the structure between the heads.
    pub mounting_walk: f64,
}

/// What the filter starts from. The bias, the scale factors and the
/// mounting errors start at zero.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FilterStart {
    /// One-sigma attitude uncertainty about each axis, radians.
    pub attitude_sigma: f64,
    /// One-sigma gyro bias, rad/s.
    pub bias_sigma: f64,
    /// One-sigma scale factor error; `None` leaves the scale factors out.
    pub scale_sigma: Option<f64>,
    /// One-sigma mounting error of each head after the first, radians
    /// about each axis; `None` leaves the mountings out.
    pub mounting_sigma: Option<f64>,
    /// Heads that will report, 1 to [`MAX_HEADS`].
    pub heads: usize,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AttitudeFilterX {
    q: Quat,
    bias: Vec3,
    scale: Vec3,
    mounting: [Vec3; MAX_HEADS - 1],
    p: Square,
    scale_active: bool,
    /// Heads after the first whose mounting is estimated.
    mounted: usize,
    noise: FilterNoise,
}

fn skew(v: Vec3) -> Mat3 {
    Mat3::from_rows(
        Vec3::new(0.0, -v.z, v.y),
        Vec3::new(v.z, 0.0, -v.x),
        Vec3::new(-v.y, v.x, 0.0),
    )
}

fn rows(m: &Mat3) -> [[f64; 3]; 3] {
    [m.r0, m.r1, m.r2].map(|row| [row.x, row.y, row.z])
}

fn triple(values: [f64; 3]) -> Vec3 {
    let [x, y, z] = values;
    Vec3::new(x, y, z)
}

fn identity() -> Square {
    let mut out = [[0.0; STATES]; STATES];
    for (i, row) in out.iter_mut().enumerate() {
        if let Some(cell) = row.get_mut(i) {
            *cell = 1.0;
        }
    }
    out
}

fn put(m: &mut Square, row: usize, column: usize, block: &Mat3) {
    for (target, source) in m.iter_mut().skip(row).zip(rows(block)) {
        for (cell, value) in target.iter_mut().skip(column).zip(source) {
            *cell = value;
        }
    }
}

fn add_diagonal(m: &mut Square, from: usize, value: f64) {
    for (i, row) in m.iter_mut().enumerate().skip(from).take(3) {
        if let Some(cell) = row.get_mut(i) {
            *cell += value;
        }
    }
}

fn add_cross(m: &mut Square, a: usize, b: usize, value: f64) {
    for k in 0..3 {
        if let Some(cell) = m.get_mut(a + k).and_then(|row| row.get_mut(b + k)) {
            *cell += value;
        }
        if let Some(cell) = m.get_mut(b + k).and_then(|row| row.get_mut(a + k)) {
            *cell += value;
        }
    }
}

fn product(a: &Square, b: &Square) -> Square {
    let mut out = [[0.0; STATES]; STATES];
    for (target, left) in out.iter_mut().zip(a.iter()) {
        for (weight, right) in left.iter().zip(b.iter()) {
            if *weight != 0.0 {
                for (cell, value) in target.iter_mut().zip(right.iter()) {
                    *cell += weight * value;
                }
            }
        }
    }
    out
}

fn transposed(a: &Square) -> Square {
    let mut out = [[0.0; STATES]; STATES];
    for (i, row) in a.iter().enumerate() {
        for (target, value) in out.iter_mut().zip(row.iter()) {
            if let Some(cell) = target.get_mut(i) {
                *cell = *value;
            }
        }
    }
    out
}

fn symmetric(a: &Square) -> Square {
    let flipped = transposed(a);
    let mut out = *a;
    for (target, other) in out.iter_mut().zip(flipped.iter()) {
        for (cell, value) in target.iter_mut().zip(other.iter()) {
            *cell = 0.5 * (*cell + value);
        }
    }
    out
}

fn block_diagonal(m: &Square, from: usize) -> Vec3 {
    let at = |k: usize| {
        m.get(from + k)
            .and_then(|row| row.get(from + k))
            .copied()
            .unwrap_or(0.0)
            .max(0.0)
    };
    Vec3::new(sqrt(at(0)), sqrt(at(1)), sqrt(at(2)))
}

impl AttitudeFilterX {
    /// Starts from the attitude `q`, ICRS to body. `None` when `start`
    /// names no head or more than [`MAX_HEADS`].
    pub fn new(q: Quat, start: &FilterStart, noise: FilterNoise) -> Option<AttitudeFilterX> {
        if start.heads == 0 || start.heads > MAX_HEADS {
            return None;
        }
        let mut p = [[0.0; STATES]; STATES];
        add_diagonal(
            &mut p,
            ATTITUDE,
            start.attitude_sigma * start.attitude_sigma,
        );
        add_diagonal(&mut p, BIAS, start.bias_sigma * start.bias_sigma);
        if let Some(sigma) = start.scale_sigma {
            add_diagonal(&mut p, SCALE, sigma * sigma);
        }
        let mounted = match start.mounting_sigma {
            Some(sigma) => {
                for head in 1..start.heads {
                    add_diagonal(&mut p, MOUNTING + 3 * (head - 1), sigma * sigma);
                }
                start.heads - 1
            }
            None => 0,
        };
        Some(AttitudeFilterX {
            q,
            bias: Vec3::ZERO,
            scale: Vec3::ZERO,
            mounting: [Vec3::ZERO; MAX_HEADS - 1],
            p,
            scale_active: start.scale_sigma.is_some(),
            mounted,
            noise,
        })
    }

    /// Attitude, ICRS to body.
    pub fn attitude(&self) -> Quat {
        self.q
    }

    pub fn bias(&self) -> Vec3 {
        self.bias
    }

    /// Scale factor error of each gyro axis; zero when it is not estimated.
    pub fn scale(&self) -> Vec3 {
        self.scale
    }

    /// Rotation, body axes, from where head `head` is said to be mounted
    /// to where the filter finds it; zero for the first head and for
    /// mountings that are not estimated.
    pub fn mounting(&self, head: usize) -> Vec3 {
        head.checked_sub(1)
            .and_then(|slot| self.mounting.get(slot))
            .copied()
            .unwrap_or(Vec3::ZERO)
    }

    /// Body rate from a gyro reading, with the estimated bias and scale
    /// factors taken out.
    pub fn rate(&self, gyro: Vec3) -> Vec3 {
        let raw = gyro - self.bias;
        Vec3::new(
            raw.x / (1.0 + self.scale.x),
            raw.y / (1.0 + self.scale.y),
            raw.z / (1.0 + self.scale.z),
        )
    }

    /// One-sigma attitude uncertainty about the body axes, radians.
    pub fn attitude_sigma(&self) -> Vec3 {
        block_diagonal(&self.p, ATTITUDE)
    }

    pub fn bias_sigma(&self) -> Vec3 {
        block_diagonal(&self.p, BIAS)
    }

    pub fn scale_sigma(&self) -> Vec3 {
        block_diagonal(&self.p, SCALE)
    }

    pub fn mounting_sigma(&self, head: usize) -> Vec3 {
        match head.checked_sub(1) {
            Some(slot) if slot < MAX_HEADS - 1 => block_diagonal(&self.p, MOUNTING + 3 * slot),
            _ => Vec3::ZERO,
        }
    }

    /// The covariance of the eighteen error states: attitude (0..3), bias
    /// (3..6), scale (6..9) and the mountings of heads 1 to 3 (9..18).
    /// Rows and columns of states that are not estimated are zero.
    pub fn covariance(&self) -> &[[f64; STATES]; STATES] {
        &self.p
    }

    /// Carries the state across `dt` seconds during which the gyro read
    /// `gyro` (rad/s, body axes, taken as constant over the step).
    ///
    /// The attitude error obeys
    /// `d(dtheta)/dt = -rate x dtheta - dbias - rate * dscale - noise`,
    /// the last product taken axis by axis; the transition is that of
    /// [`crate::filter::AttitudeFilter::propagate`] with a column for the
    /// scale factors.
    pub fn propagate(&mut self, gyro: Vec3, dt: f64) {
        if !(dt > 0.0) || !dt.is_finite() {
            return;
        }
        let rate = self.rate(gyro);
        self.q = (rotation_increment(rate.scale(dt)) * self.q)
            .normalized()
            .unwrap_or(self.q)
            .canonical();

        let speed = rate.norm();
        let angle = speed * dt;
        let cross = skew(rate);
        let cross_squared = cross.mul(&cross);
        let (f, g) = if angle > 1e-6 {
            let (s, c) = (sin(angle), cos(angle));
            (
                Mat3::IDENTITY
                    .add(&cross.scale(-s / speed))
                    .add(&cross_squared.scale((1.0 - c) / (speed * speed))),
                Mat3::IDENTITY
                    .scale(-dt)
                    .add(&cross.scale((1.0 - c) / (speed * speed)))
                    .add(&cross_squared.scale(-(angle - s) / (speed * speed * speed))),
            )
        } else {
            (
                Mat3::IDENTITY
                    .add(&cross.scale(-dt))
                    .add(&cross_squared.scale(0.5 * dt * dt)),
                Mat3::IDENTITY.scale(-dt).add(&cross.scale(0.5 * dt * dt)),
            )
        };

        let mut transition = identity();
        put(&mut transition, ATTITUDE, ATTITUDE, &f);
        put(&mut transition, ATTITUDE, BIAS, &g);
        if self.scale_active {
            put(
                &mut transition,
                ATTITUDE,
                SCALE,
                &g.mul(&Mat3::diagonal(rate)),
            );
        }
        let mut p = product(&product(&transition, &self.p), &transposed(&transition));

        let v = self.noise.gyro.angle_random_walk * self.noise.gyro.angle_random_walk;
        let u = self.noise.gyro.rate_random_walk * self.noise.gyro.rate_random_walk;
        add_diagonal(&mut p, ATTITUDE, v * dt + u * dt * dt * dt / 3.0);
        add_cross(&mut p, ATTITUDE, BIAS, -0.5 * u * dt * dt);
        add_diagonal(&mut p, BIAS, u * dt);
        if self.scale_active {
            add_diagonal(
                &mut p,
                SCALE,
                self.noise.scale_walk * self.noise.scale_walk * dt,
            );
        }
        for slot in 0..self.mounted {
            add_diagonal(
                &mut p,
                MOUNTING + 3 * slot,
                self.noise.mounting_walk * self.noise.mounting_walk * dt,
            );
        }
        self.p = symmetric(&p);
    }

    /// Takes in the attitude head `head` measured, ICRS to body through
    /// its nominal mounting, with the covariance of its error rotation in
    /// the body axes (rad^2). `gate` is the largest normalized squared
    /// residual accepted; a fix beyond it is reported and ignored. `None`
    /// when the head is not one of the filter's or the covariances cannot
    /// be inverted.
    pub fn update(
        &mut self,
        head: usize,
        measured: Quat,
        covariance: &Mat3,
        gate: f64,
    ) -> Option<Innovation> {
        if head >= MAX_HEADS {
            return None;
        }
        // The mounting state of this head, when it has one.
        let slot = head.checked_sub(1).filter(|slot| *slot < self.mounted);
        let offset = slot.and_then(|slot| self.mounting.get(slot)).copied();
        let predicted = match offset {
            Some(offset) => rotation_increment(offset) * self.q,
            None => self.q,
        };
        let delta = (measured * predicted.conjugate()).canonical();
        let residual = delta.vector().scale(2.0 / delta.w.max(1e-12));

        // The residual is the attitude error plus this head's mounting
        // error, so P H^T is the sum of those columns of P.
        let column = slot.map(|slot| MOUNTING + 3 * slot);
        let mut pht: Tall = [[0.0; 3]; STATES];
        for (target, row) in pht.iter_mut().zip(self.p.iter()) {
            for (k, cell) in target.iter_mut().enumerate() {
                *cell = row.get(ATTITUDE + k).copied().unwrap_or(0.0)
                    + column.and_then(|c| row.get(c + k)).copied().unwrap_or(0.0);
            }
        }
        let part = |from: usize| -> Mat3 {
            let row = |k: usize| triple(pht.get(from + k).copied().unwrap_or([0.0; 3]));
            Mat3::from_rows(row(0), row(1), row(2))
        };
        let mut innovation = part(ATTITUDE).add(covariance);
        if let Some(c) = column {
            innovation = innovation.add(&part(c));
        }
        let s_inverse = innovation.inverse()?;
        let normalized_squared = residual.dot(s_inverse.mul_vec(residual));
        if !(normalized_squared <= gate) {
            return Some(Innovation {
                residual,
                normalized_squared,
                accepted: false,
            });
        }

        let inverse_rows = rows(&s_inverse);
        let mut gain: Tall = [[0.0; 3]; STATES];
        for (target, source) in gain.iter_mut().zip(pht.iter()) {
            for (k, cell) in target.iter_mut().enumerate() {
                *cell = source
                    .iter()
                    .zip(inverse_rows.iter())
                    .map(|(value, row)| value * row.get(k).copied().unwrap_or(0.0))
                    .sum();
            }
        }
        let correction = |from: usize| -> Vec3 {
            let row = |k: usize| triple(gain.get(from + k).copied().unwrap_or([0.0; 3]));
            Vec3::new(
                row(0).dot(residual),
                row(1).dot(residual),
                row(2).dot(residual),
            )
        };
        self.q = (rotation_increment(correction(ATTITUDE)) * self.q)
            .normalized()
            .unwrap_or(self.q)
            .canonical();
        self.bias = self.bias + correction(BIAS);
        if self.scale_active {
            self.scale = self.scale + correction(SCALE);
        }
        for (index, mounting) in self.mounting.iter_mut().enumerate().take(self.mounted) {
            *mounting = *mounting + correction(MOUNTING + 3 * index);
        }

        // Joseph form: (I - K H) P (I - K H)^T + K R K^T.
        let mut left = identity();
        for (target, source) in left.iter_mut().zip(gain.iter()) {
            for (k, value) in source.iter().enumerate() {
                if let Some(cell) = target.get_mut(ATTITUDE + k) {
                    *cell -= value;
                }
                if let Some(cell) = column.and_then(|c| target.get_mut(c + k)) {
                    *cell -= value;
                }
            }
        }
        let mut p = product(&product(&left, &self.p), &transposed(&left));
        let noise_rows = rows(covariance);
        let mut weighed: Tall = [[0.0; 3]; STATES];
        for (target, source) in weighed.iter_mut().zip(gain.iter()) {
            for (k, cell) in target.iter_mut().enumerate() {
                *cell = source
                    .iter()
                    .zip(noise_rows.iter())
                    .map(|(value, row)| value * row.get(k).copied().unwrap_or(0.0))
                    .sum();
            }
        }
        for (target, left_row) in p.iter_mut().zip(weighed.iter()) {
            for (cell, right_row) in target.iter_mut().zip(gain.iter()) {
                *cell += left_row
                    .iter()
                    .zip(right_row.iter())
                    .map(|(a, b)| a * b)
                    .sum::<f64>();
            }
        }
        self.p = symmetric(&p);
        Some(Innovation {
            residual,
            normalized_squared,
            accepted: true,
        })
    }
}

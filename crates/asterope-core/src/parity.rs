//! Computations whose bits every build must reproduce.
//!
//! The same source gives the same floating-point results on a desktop, in
//! WebAssembly and on a microcontroller only as long as nothing in it
//! depends on the machine. Each function here runs one part of the crate
//! on fixed inputs and folds the bits of what comes out into one number
//! (FNV-1a). The numbers are recorded under `data/parity/` and compared in
//! the native tests, in the browser build and under the processor
//! emulator.

use crate::camera::Camera;
use crate::detect::Frame;
use crate::error::AsteropeError;
use crate::filter::GyroNoise;
use crate::filterx::{AttitudeFilterX, FilterNoise, FilterStart};
use crate::flight::StarTracker;
use crate::math::{Mat3, Quat, Vec3, DEG};
use crate::multihead::{Head, HeadStatus, MultiHeadTracker};
use crate::orbit::Exclusion;
use crate::scratch::Scratch;
use crate::sgp4::{teme_to_j2000, Sgp4};
use crate::streak::matched_filter;
use crate::tle::Tle;
use crate::track::rotation_increment;

/// FNV-1a over 64-bit values, low byte first.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Digest(u64);

impl Default for Digest {
    fn default() -> Self {
        Digest::new()
    }
}

impl Digest {
    pub fn new() -> Digest {
        Digest(0xCBF2_9CE4_8422_2325)
    }

    pub fn feed(&mut self, value: u64) {
        for byte in value.to_le_bytes() {
            self.0 ^= u64::from(byte);
            self.0 = self.0.wrapping_mul(0x0000_0100_0000_01B3);
        }
    }

    pub fn number(&mut self, value: f64) {
        self.feed(value.to_bits());
    }

    pub fn vector(&mut self, value: Vec3) {
        for part in [value.x, value.y, value.z] {
            self.number(part);
        }
    }

    pub fn quaternion(&mut self, value: Quat) {
        for part in [value.x, value.y, value.z, value.w] {
            self.number(part);
        }
    }

    pub fn matrix(&mut self, value: &Mat3) {
        for row in [value.r0, value.r1, value.r2] {
            self.vector(row);
        }
    }

    pub fn value(&self) -> u64 {
        self.0
    }
}

const LINE1: &str = "1 00005U 58002B   00179.78495062  .00000023  00000-0  28098-4 0  4753";
const LINE2: &str = "2 00005  34.2682 348.7242 1859667 331.7664  19.3264 10.82419157413667";

/// An element set read, propagated over a day in steps of six hours, and
/// the rotation of its frame to J2000 (`data/parity/sgp4.txt`).
pub fn sgp4_digest() -> Result<u64, AsteropeError> {
    let tle = Tle::parse(LINE1, LINE2)?;
    let model = Sgp4::new(&tle)?;
    let mut digest = Digest::new();
    digest.number(tle.epoch_jd);
    digest.number(tle.mean_motion);
    for step in 0..5 {
        let state = model.propagate(360.0 * f64::from(step))?;
        digest.vector(state.position);
        digest.vector(state.velocity);
    }
    digest.matrix(&teme_to_j2000(tle.epoch_jd));
    Ok(digest.value())
}

/// Side of the corner of the first frame the trail filter is run on.
const CORNER: usize = 64;

/// Two frames joined as two heads, the extended filter fed with what each
/// head found, and the trail filter on a corner of the first frame
/// (`data/parity/multihead.txt`).
///
/// The frames are those of one camera `dt` seconds apart while the body
/// turns at `rate` (rad/s): the second is taken for a second head mounted
/// where that turn carries the first. `scratch` must be large enough for a
/// frame of the camera.
pub fn fusion_digest(
    camera: Camera,
    catalog: &[u8],
    index: &[u8],
    frames: [&[u16]; 2],
    rate: Vec3,
    dt: f64,
    scratch: &mut Scratch,
) -> Result<u64, AsteropeError> {
    let turn = rotation_increment(rate.scale(dt));
    let exclusion = Exclusion {
        sun: 30.0 * DEG,
        earth_limb: 20.0 * DEG,
        moon: 10.0 * DEG,
    };
    let head = |mount: Quat| -> Result<Head, AsteropeError> {
        Ok(Head {
            tracker: StarTracker::in_place(camera, catalog, index)?,
            mount,
            exclusion,
        })
    };
    let mut multi = MultiHeadTracker::<2>::new([head(Quat::IDENTITY)?, head(turn.conjugate())?])?;
    let [first, second] = frames;
    multi.observe_in(0, first, 0.0, scratch)?;
    multi.observe_in(1, second, 0.0, scratch)?;
    let fix = multi.fuse(0.0);

    let mut digest = Digest::new();
    for status in fix.heads {
        digest.feed(match status {
            HeadStatus::Used => 1,
            HeadStatus::Blinded => 2,
            HeadStatus::Rejected => 3,
            HeadStatus::NoLock => 4,
            HeadStatus::Idle => 5,
        });
    }
    digest.feed(fix.stars as u64);
    let attitude = fix.attitude.ok_or(AsteropeError::DegenerateGeometry)?;
    digest.quaternion(attitude);
    digest.matrix(&fix.covariance);

    let start = FilterStart {
        attitude_sigma: 1.0e-4,
        bias_sigma: 1.0e-5,
        scale_sigma: Some(1.0e-3),
        mounting_sigma: Some(1.0e-4),
        heads: 2,
    };
    let noise = FilterNoise {
        gyro: GyroNoise {
            angle_random_walk: 2.9e-6,
            rate_random_walk: 8.0e-9,
        },
        scale_walk: 8.3e-7,
        mounting_walk: 1.6e-6,
    };
    let mut filter =
        AttitudeFilterX::new(attitude, &start, noise).ok_or(AsteropeError::InvalidParameter)?;
    for step in 0..4 {
        // The body is taken to turn back and forth about where it was.
        let reading = rate.scale(if step % 2 == 0 { 1.0 } else { -1.0 });
        filter.propagate(reading, 0.05);
        filter.propagate(reading.scale(-1.0), 0.05);
        for head in 0..2 {
            if let Some((measured, covariance)) = multi.head_fix(head) {
                if let Some(innovation) = filter.update(head, measured, &covariance, 1.0e6) {
                    digest.number(innovation.normalized_squared);
                }
            }
        }
    }
    digest.quaternion(filter.attitude());
    digest.vector(filter.bias());
    digest.vector(filter.scale());
    digest.vector(filter.mounting(1));
    digest.vector(filter.attitude_sigma());
    digest.vector(filter.mounting_sigma(1));

    let mut corner = [0u16; CORNER * CORNER];
    let width = camera.width as usize;
    for (target, source) in corner.chunks_mut(CORNER).zip(first.chunks(width.max(1))) {
        for (cell, value) in target.iter_mut().zip(source) {
            *cell = *value;
        }
    }
    let mut gathered = [0u16; CORNER * CORNER];
    let gain = matched_filter(
        &Frame::new(CORNER as u32, CORNER as u32, &corner)?,
        (9.0, 4.0),
        &mut gathered,
    )?;
    digest.feed(u64::from(gain));
    for value in gathered {
        digest.feed(u64::from(value));
    }
    Ok(digest.value())
}

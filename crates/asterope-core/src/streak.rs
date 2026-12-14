//! Stars drawn out by a turning camera, gathered back before detection.
//!
//! At three degrees per second and a tenth of a second of exposure a star
//! of the reference camera is a line 22 pixels long. Its light is all
//! there, but spread so thin that the faint stars no longer rise above the
//! noise pixel by pixel. Adding up the pixels along the direction of the
//! motion brings a trail's light back into one place while the noise of as
//! many pixels adds only as its square root: the matched filter for a
//! line. The filtered star is a trail of twice the length whose profile is
//! a triangle with its peak where the middle of the trail was, which is
//! the instant in the middle of the exposure.
//!
//! The direction and length come from the body rate when a gyro or the
//! tracker knows it ([`trail_at_boresight`]), and otherwise from the
//! bright trails of the frame itself ([`common_trail`]). One vector is
//! used for the whole frame, so this is for rates across the boresight; a
//! turn about the boresight draws trails that differ over the field.

use crate::camera::Camera;
use crate::detect::{Detection, Frame};
use crate::error::AsteropeError;
use crate::math::{atan2, cos, hypot, round, sin, Vec3};

/// Longest trail the filter gathers, pixels.
pub const MAX_TRAIL: f64 = 64.0;
/// Trails shorter than this are left to ordinary detection.
pub const MIN_TRAIL: f64 = 3.0;

const SAMPLES: usize = MAX_TRAIL as usize + 1;

/// The trail of a star at the boresight, pixels from one end to the
/// other, for a body rate (rad/s, sensor axes) held through an exposure
/// (seconds).
pub fn trail_at_boresight(camera: &Camera, rate: Vec3, exposure: f64) -> (f64, f64) {
    // A star moves at -rate x direction.
    let moved = Vec3::Z.cross(rate).scale(exposure);
    (moved.x * camera.fx, moved.y * camera.fy)
}

/// The trail the brighter drawn-out detections of a frame agree on, from
/// one end to the other, or `None` when fewer than three are drawn out or
/// they point different ways. A trail has no first end, so directions are
/// averaged as doubled angles.
pub fn common_trail(detections: &[Detection]) -> Option<(f64, f64)> {
    let (mut c, mut s, mut length, mut weight, mut count) = (0.0, 0.0, 0.0, 0.0, 0usize);
    for d in detections {
        let (dx, dy) = d.shape.trail;
        let long = hypot(dx, dy);
        if !(long >= MIN_TRAIL) || !(d.flux > 0.0) {
            continue;
        }
        let angle = 2.0 * atan2(dy, dx);
        c += d.flux * cos(angle);
        s += d.flux * sin(angle);
        length += d.flux * long;
        weight += d.flux;
        count += 1;
    }
    if count < 3 || !(weight > 0.0) {
        return None;
    }
    // One for trails that all point the same way, zero for any which way.
    if hypot(c, s) / weight < 0.8 {
        return None;
    }
    let angle = 0.5 * atan2(s, c);
    let long = (length / weight).min(MAX_TRAIL);
    Some((long * cos(angle), long * sin(angle)))
}

/// Writes to `out` the mean of each pixel and its neighbours along
/// `trail` (pixels from one end to the other), multiplied by the returned
/// gain so that the finer steps of a mean are not lost in whole numbers.
/// The gain is the largest of 8, 4, 2 and 1 that keeps the brightest pixel
/// in range; a saturation level given to detection has to be multiplied by
/// it. Near the edges the mean is over the neighbours that exist.
///
/// Fails with `InvalidFrame` when `out` is not the size of the frame and
/// with `InvalidParameter` for a trail that is not finite, shorter than
/// [`MIN_TRAIL`] or longer than [`MAX_TRAIL`].
pub fn matched_filter(
    frame: &Frame,
    trail: (f64, f64),
    out: &mut [u16],
) -> Result<u16, AsteropeError> {
    let pixels = frame.pixels();
    if out.len() != pixels.len() {
        return Err(AsteropeError::InvalidFrame);
    }
    let length = hypot(trail.0, trail.1);
    if !(MIN_TRAIL..=MAX_TRAIL).contains(&length) {
        return Err(AsteropeError::InvalidParameter);
    }
    let (ux, uy) = (trail.0 / length, trail.1 / length);
    let count = (round(length) as usize + 1).min(SAMPLES);
    let mut steps = [(0isize, 0isize); SAMPLES];
    for (k, step) in steps.iter_mut().take(count).enumerate() {
        let along = k as f64 - 0.5 * (count as f64 - 1.0);
        *step = (round(along * ux) as isize, round(along * uy) as isize);
    }
    let steps = steps.get(..count).unwrap_or(&[]);

    let brightest = pixels.iter().copied().max().unwrap_or(0);
    let gain = [8u32, 4, 2]
        .into_iter()
        .find(|gain| u32::from(brightest) * gain <= u32::from(u16::MAX))
        .unwrap_or(1);

    let (width, height) = (frame.width() as isize, frame.height() as isize);
    let reach_x = steps.iter().map(|s| s.0.abs()).max().unwrap_or(0);
    let reach_y = steps.iter().map(|s| s.1.abs()).max().unwrap_or(0);
    for (y, row) in out.chunks_mut(frame.width()).enumerate() {
        let y = y as isize;
        let inside_y = y >= reach_y && y < height - reach_y;
        for (x, cell) in row.iter_mut().enumerate() {
            let x = x as isize;
            let (mut sum, mut used) = (0u32, 0u32);
            if inside_y && x >= reach_x && x < width - reach_x {
                let here = y * width + x;
                for (dx, dy) in steps {
                    let at = (here + dy * width + dx) as usize;
                    sum += u32::from(pixels.get(at).copied().unwrap_or(0));
                }
                used = steps.len() as u32;
            } else {
                for (dx, dy) in steps {
                    let (sx, sy) = (x + dx, y + dy);
                    if sx >= 0 && sx < width && sy >= 0 && sy < height {
                        let at = (sy * width + sx) as usize;
                        sum += u32::from(pixels.get(at).copied().unwrap_or(0));
                        used += 1;
                    }
                }
            }
            let used = used.max(1);
            *cell = ((sum * gain + used / 2) / used).min(u32::from(u16::MAX)) as u16;
        }
    }
    Ok(gain as u16)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::detect::BlobShape;
    use crate::math::DEG;

    #[test]
    fn a_line_is_gathered_at_its_middle() {
        let (width, height) = (64usize, 48usize);
        let mut pixels = vec![100u16; width * height];
        // A horizontal trail of 11 pixels centered on (30, 20).
        for x in 25..=35 {
            pixels[20 * width + x] += 110;
        }
        let frame = Frame::new(width as u32, height as u32, &pixels).unwrap();
        let mut out = vec![0u16; pixels.len()];
        let gain = matched_filter(&frame, (10.0, 0.0), &mut out).unwrap();
        assert_eq!(gain, 8);
        // All eleven pixels of the trail are under the filter at its middle.
        assert_eq!(out[20 * width + 30], (100 + 110) * 8);
        assert_eq!(out[20 * width + 31], ((100 * 11 + 110 * 10) * 8 + 5) / 11);
        assert_eq!(out[19 * width + 30], 800);
        // The level is kept up to the edges.
        assert_eq!(out[0], 800);
        assert_eq!(out[width * height - 1], 800);
        let peak = out.iter().copied().max().unwrap();
        assert_eq!(out.iter().filter(|v| **v == peak).count(), 1);
    }

    #[test]
    fn sizes_and_lengths_are_checked() {
        let pixels = vec![0u16; 32 * 32];
        let frame = Frame::new(32, 32, &pixels).unwrap();
        let mut out = vec![0u16; 32 * 32];
        assert!(matched_filter(&frame, (2.0, 0.0), &mut out).is_err());
        assert!(matched_filter(&frame, (65.0, 0.0), &mut out).is_err());
        assert!(matched_filter(&frame, (f64::NAN, 0.0), &mut out).is_err());
        assert!(matched_filter(&frame, (10.0, 0.0), &mut out[..100]).is_err());
        let bright = vec![60_000u16; 32 * 32];
        let frame = Frame::new(32, 32, &bright).unwrap();
        assert_eq!(matched_filter(&frame, (0.0, 5.0), &mut out), Ok(1));
        assert!(out.iter().all(|v| *v == 60_000));
    }

    #[test]
    fn the_boresight_trail_follows_the_rate() {
        let camera = Camera::from_fov(1024, 1024, 14.0 * DEG).unwrap();
        let (dx, dy) = trail_at_boresight(&camera, Vec3::new(0.0, 3.0 * DEG, 0.0), 0.1);
        assert!((dx.abs() - 0.3 * DEG / camera.pixel_scale()).abs() < 1e-9);
        assert!(dy.abs() < 1e-12);
        let (dx, dy) = trail_at_boresight(&camera, Vec3::new(0.0, 0.0, 1.0), 0.1);
        assert_eq!((dx, dy), (0.0, 0.0));
    }

    #[test]
    fn trails_that_agree_give_one_direction() {
        let trail = |dx: f64, dy: f64, flux: f64| Detection {
            flux,
            shape: BlobShape {
                trail: (dx, dy),
                ..BlobShape::default()
            },
            ..Detection::default()
        };
        // Either end may be the first: opposite vectors are the same trail.
        let same = [
            trail(12.0, 5.0, 100.0),
            trail(-12.0, -5.0, 80.0),
            trail(11.9, 5.1, 60.0),
            trail(0.0, 0.0, 500.0),
        ];
        let (dx, dy) = common_trail(&same).unwrap();
        assert!((hypot(dx, dy) - 13.0).abs() < 0.1);
        assert!((dy / dx - 5.0 / 12.0).abs() < 0.01);
        let scattered = [
            trail(12.0, 0.0, 100.0),
            trail(0.0, 12.0, 100.0),
            trail(8.0, 8.0, 100.0),
            trail(8.0, -8.0, 100.0),
        ];
        assert!(common_trail(&scattered).is_none());
        assert!(common_trail(&same[..2]).is_none());
    }
}

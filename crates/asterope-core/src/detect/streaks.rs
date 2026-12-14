//! Long thin blobs measured instead of thrown away.
//!
//! Detection rejects whatever is drawn out, because a star is round and a
//! particle track is not a star. A satellite crossing the field during the
//! exposure is drawn out as well, and its two ends are what an orbit is
//! determined from. [`streaks_in`] goes over the blobs of the frame just
//! detected a second time and measures the long ones: where each begins
//! and ends, how wide it is, how much light it holds.
//!
//! A streak is taken to be a straight segment blurred by the star image: a
//! Gaussian of width `sigma` across, and along it a box of the segment's
//! length convolved with the same Gaussian. The six numbers of that model
//! (middle, direction, length, width, flux) are fitted to the pixels by
//! least squares, which finds the ends to a fraction of a pixel where the
//! lit footprint alone is cut short by the threshold. A streak narrower
//! than a star image can be is a particle track.
//!
//! This is a second pass over what [`super::detect_in`] left in the
//! working memory. It changes nothing in detection itself.

use super::{BlobStats, DetectConfig, Frame, Mesh, TRAIL_MIN_WIDTH_SQUARED};
use crate::error::AsteropeError;
use crate::math::{atan2, ceil, cos, erf, exp, floor, hypot, sin, sqrt, PI};
use crate::scratch::Scratch;

/// Which drawn-out blobs are measured.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StreakConfig {
    /// Shortest streak, pixels from end to end.
    pub min_length: f64,
    /// Smallest ratio of length to width of the lit footprint.
    pub min_axis_ratio: f64,
    /// Smallest peak in background sigmas.
    pub peak_sigma: f64,
    /// Fit the blurred-segment model. Without it the ends are those of the
    /// lit footprint, which stop short of the true ones.
    pub fit: bool,
}

impl Default for StreakConfig {
    fn default() -> Self {
        StreakConfig {
            min_length: 8.0,
            min_axis_ratio: 3.0,
            peak_sigma: 5.0,
            fit: true,
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum StreakKind {
    /// As wide as a star image: something that moved against the camera.
    #[default]
    Trail,
    /// Narrower than a star image can be: a particle through the detector.
    ParticleTrack,
}

/// One streak. Positions are pixels as detections give them.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Streak {
    /// The two ends. Which was first cannot be told from one frame.
    pub ends: [(f64, f64); 2],
    /// Width across the streak, as the standard deviation of a Gaussian,
    /// pixels.
    pub sigma: f64,
    /// Light of the whole streak above the background, digital numbers.
    pub flux: f64,
    /// Brightest pixel above the background.
    pub peak: f64,
    /// Pixels above the threshold.
    pub area: u32,
    /// Flux over the noise of the pixels it lies on.
    pub snr: f64,
    pub kind: StreakKind,
    /// The model fit converged; otherwise the ends are those of the lit
    /// footprint.
    pub fitted: bool,
    /// The lit footprint reaches the edge of the frame, so one end at
    /// least is not in it.
    pub cut_by_edge: bool,
    pub saturated: bool,
}

impl Streak {
    pub fn length(&self) -> f64 {
        let [(x0, y0), (x1, y1)] = self.ends;
        hypot(x1 - x0, y1 - y0)
    }

    pub fn middle(&self) -> (f64, f64) {
        let [(x0, y0), (x1, y1)] = self.ends;
        (0.5 * (x0 + x1), 0.5 * (y0 + y1))
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct StreakStats {
    /// Streaks written to the list, trails and particle tracks.
    pub found: usize,
    pub particle_tracks: usize,
    /// Streaks there was no room for in the list.
    pub dropped: usize,
}

/// Middle, direction, length, width and flux of a blurred segment.
#[derive(Clone, Copy)]
struct Model {
    cx: f64,
    cy: f64,
    angle: f64,
    length: f64,
    sigma: f64,
    flux: f64,
}

const PARAMETERS: usize = 6;

impl Model {
    fn values(&self) -> [f64; PARAMETERS] {
        [
            self.cx,
            self.cy,
            self.angle,
            self.length,
            self.sigma,
            self.flux,
        ]
    }

    fn from(values: [f64; PARAMETERS]) -> Model {
        let [cx, cy, angle, length, sigma, flux] = values;
        Model {
            cx,
            cy,
            angle,
            length,
            sigma,
            flux,
        }
    }

    /// Expected signal of the pixel centered on (x, y).
    fn at(&self, x: f64, y: f64) -> f64 {
        let (c, s) = (cos(self.angle), sin(self.angle));
        let (dx, dy) = (x - self.cx, y - self.cy);
        let along = dx * c + dy * s;
        let across = dy * c - dx * s;
        let scale = 1.0 / (sqrt(2.0) * self.sigma);
        let half = 0.5 * self.length;
        let profile = 0.5 * (erf((along + half) * scale) - erf((along - half) * scale));
        let cross =
            exp(-0.5 * across * across / (self.sigma * self.sigma)) / (sqrt(2.0 * PI) * self.sigma);
        self.flux / self.length * profile * cross
    }

    fn usable(&self) -> bool {
        self.values().iter().all(|v| v.is_finite())
            && self.length > 1.0
            && self.sigma > 0.2
            && self.sigma < 20.0
            && self.flux > 0.0
    }
}

/// Solves the six normal equations in place; `None` when they are singular.
fn solve(
    mut a: [[f64; PARAMETERS]; PARAMETERS],
    mut b: [f64; PARAMETERS],
) -> Option<[f64; PARAMETERS]> {
    for pivot in 0..PARAMETERS {
        let mut best = pivot;
        let mut largest = 0.0;
        for (row, values) in a.iter().enumerate().skip(pivot) {
            let size = values.get(pivot).copied().unwrap_or(0.0).abs();
            if size > largest {
                (best, largest) = (row, size);
            }
        }
        if !(largest > 1.0e-300) {
            return None;
        }
        a.swap(pivot, best);
        b.swap(pivot, best);
        let lead = *a.get(pivot)?;
        let lead_b = *b.get(pivot)?;
        let diagonal = *lead.get(pivot)?;
        for (row, values) in a.iter_mut().enumerate() {
            if row == pivot {
                continue;
            }
            let factor = values.get(pivot).copied().unwrap_or(0.0) / diagonal;
            if factor != 0.0 {
                for (value, from) in values.iter_mut().zip(lead.iter()) {
                    *value -= factor * from;
                }
                if let Some(target) = b.get_mut(row) {
                    *target -= factor * lead_b;
                }
            }
        }
    }
    let mut out = [0.0; PARAMETERS];
    for (index, value) in out.iter_mut().enumerate() {
        *value = b.get(index)? / a.get(index)?.get(index)?;
    }
    out.iter().all(|v| v.is_finite()).then_some(out)
}

/// The pixels the model is compared with: a band around the segment.
struct Window {
    x_lo: usize,
    x_hi: usize,
    y_lo: usize,
    y_hi: usize,
}

impl Window {
    fn around(model: &Model, frame: &Frame) -> Window {
        let reach = 0.5 * model.length + 4.0 * model.sigma + 2.0;
        let (c, s) = (cos(model.angle).abs(), sin(model.angle).abs());
        let margin = 4.0 * model.sigma + 2.0;
        let (half_x, half_y) = (reach * c + margin * s, reach * s + margin * c);
        Window {
            x_lo: floor(model.cx - half_x).max(0.0) as usize,
            y_lo: floor(model.cy - half_y).max(0.0) as usize,
            x_hi: (ceil(model.cx + half_x).max(0.0) as usize).min(frame.width.saturating_sub(1)),
            y_hi: (ceil(model.cy + half_y).max(0.0) as usize).min(frame.height.saturating_sub(1)),
        }
    }

    /// Whether (x, y) lies in the band four widths around the segment.
    fn holds(model: &Model, x: f64, y: f64) -> bool {
        let (c, s) = (cos(model.angle), sin(model.angle));
        let (dx, dy) = (x - model.cx, y - model.cy);
        let along = (dx * c + dy * s).abs();
        let across = (dy * c - dx * s).abs();
        along <= 0.5 * model.length + 4.0 * model.sigma + 2.0 && across <= 4.0 * model.sigma + 2.0
    }
}

/// A first fit and how far a pixel may lie from it and still be counted:
/// what stands out more is something else lying on the streak.
#[derive(Clone, Copy)]
struct Clip {
    reference: Model,
    limit: f64,
}

impl Clip {
    /// Whether a pixel `signal` above the background at (x, y) is part of
    /// the streak.
    fn keeps(clip: &Option<Clip>, x: f64, y: f64, signal: f64) -> bool {
        clip.as_ref()
            .is_none_or(|clip| (signal - clip.reference.at(x, y)).abs() <= clip.limit)
    }
}

/// Sum of squared differences between the model and the pixels of its
/// band, and the number of pixels.
fn misfit(
    frame: &Frame,
    mesh: &Mesh,
    band: &Model,
    model: &Model,
    clip: &Option<Clip>,
) -> (f64, usize) {
    let window = Window::around(band, frame);
    let mut total = 0.0;
    let mut pixels = 0;
    for y in window.y_lo..=window.y_hi {
        let row = mesh.knot_position(y as f64, mesh.rows);
        for x in window.x_lo..=window.x_hi {
            if !Window::holds(band, x as f64, y as f64) {
                continue;
            }
            let Some(value) = frame.at(x, y) else {
                continue;
            };
            let signal = f64::from(value) - mesh.level_at(x, row);
            if !Clip::keeps(clip, x as f64, y as f64, signal) {
                continue;
            }
            let difference = signal - model.at(x as f64, y as f64);
            total += difference * difference;
            pixels += 1;
        }
    }
    (total, pixels)
}

/// Gauss-Newton with a step that is halved until the misfit falls. The
/// band of pixels is fixed at the start so that every step is judged on
/// the same pixels.
fn fit(frame: &Frame, mesh: &Mesh, start: Model, clip: &Option<Clip>) -> Option<Model> {
    const STEPS: [f64; PARAMETERS] = [1.0e-3, 1.0e-3, 1.0e-5, 1.0e-3, 1.0e-3, 1.0e-4];
    let band = start;
    let mut model = start;
    let (mut error, _) = misfit(frame, mesh, &band, &model, clip);
    for _ in 0..25 {
        let window = Window::around(&band, frame);
        let mut normal = [[0.0; PARAMETERS]; PARAMETERS];
        let mut right = [0.0; PARAMETERS];
        let values = model.values();
        let mut shifted = [model; PARAMETERS];
        let mut widths = [0.0; PARAMETERS];
        for (index, ((target, width), step)) in shifted
            .iter_mut()
            .zip(widths.iter_mut())
            .zip(STEPS)
            .enumerate()
        {
            let mut moved = values;
            // The flux is stepped in proportion; the rest by a set amount.
            *width = if index == PARAMETERS - 1 {
                step * values.get(index).copied().unwrap_or(1.0).abs().max(1.0)
            } else {
                step
            };
            if let Some(value) = moved.get_mut(index) {
                *value += *width;
            }
            *target = Model::from(moved);
        }
        for y in window.y_lo..=window.y_hi {
            let row = mesh.knot_position(y as f64, mesh.rows);
            for x in window.x_lo..=window.x_hi {
                let (px, py) = (x as f64, y as f64);
                if !Window::holds(&band, px, py) {
                    continue;
                }
                let Some(value) = frame.at(x, y) else {
                    continue;
                };
                let signal = f64::from(value) - mesh.level_at(x, row);
                if !Clip::keeps(clip, px, py, signal) {
                    continue;
                }
                let expected = model.at(px, py);
                let residual = signal - expected;
                let mut slope = [0.0; PARAMETERS];
                for ((target, other), width) in slope.iter_mut().zip(shifted.iter()).zip(widths) {
                    *target = (other.at(px, py) - expected) / width;
                }
                for (row_values, (a, r)) in
                    normal.iter_mut().zip(slope.iter().zip(right.iter_mut()))
                {
                    *r += a * residual;
                    for (cell, b) in row_values.iter_mut().zip(slope.iter()) {
                        *cell += a * b;
                    }
                }
            }
        }
        let step = solve(normal, right)?;
        let mut scale = 1.0;
        let mut improved = false;
        for _ in 0..8 {
            let mut moved = values;
            for (value, change) in moved.iter_mut().zip(step.iter()) {
                *value += scale * change;
            }
            let candidate = Model::from(moved);
            if candidate.usable() {
                let (candidate_error, _) = misfit(frame, mesh, &band, &candidate, clip);
                if candidate_error < error {
                    let gain = error - candidate_error;
                    model = candidate;
                    error = candidate_error;
                    improved = true;
                    if gain <= 1.0e-10 * error.max(1.0e-300) {
                        return Some(model);
                    }
                    break;
                }
            }
            scale *= 0.5;
        }
        if !improved {
            // No smaller step helps: this is the minimum.
            return Some(model);
        }
    }
    Some(model)
}

/// The fit, and once more without the pixels that stand far off it: a star
/// or a particle track lying on the streak would otherwise pull its ends.
fn fit_twice(frame: &Frame, mesh: &Mesh, start: Model, noise: f64) -> Option<Model> {
    let first = fit(frame, mesh, start, &None)?;
    let (error, pixels) = misfit(frame, mesh, &first, &first, &None);
    if pixels == 0 {
        return Some(first);
    }
    let scatter = sqrt(error / pixels as f64);
    let clip = Some(Clip {
        reference: first,
        limit: 4.0 * scatter.max(noise),
    });
    Some(fit(frame, mesh, first, &clip).unwrap_or(first))
}

fn measure(
    frame: &Frame,
    mesh: &Mesh,
    stats: &BlobStats,
    config: &StreakConfig,
    edge: (u32, u32),
) -> Option<Streak> {
    if stats.peak_snr < config.peak_sigma || stats.area < 5 {
        return None;
    }
    let (major, minor) = stats.moments();
    let across = minor + 1.0 / 12.0;
    let length = sqrt(12.0 * (major - minor).max(0.0));
    if !(length >= config.min_length)
        || !(sqrt((major + 1.0 / 12.0) / across) >= config.min_axis_ratio)
    {
        return None;
    }
    let (cx, cy) = stats.centroid();
    let (ax, ay) = stats.major_axis();
    let cut_by_edge =
        stats.min_x == 0 || stats.min_y == 0 || stats.max_x >= edge.0 || stats.max_y >= edge.1;
    let (_, noise) = mesh.eval(cx, cy);
    let footprint = Model {
        cx,
        cy,
        angle: atan2(ay, ax),
        length,
        sigma: sqrt(across),
        // The lit pixels hold most of the light; the fit finds the rest.
        flux: stats.sum.max(1.0),
    };
    let kind = if across < TRAIL_MIN_WIDTH_SQUARED {
        StreakKind::ParticleTrack
    } else {
        StreakKind::Trail
    };
    // A particle track is not a blurred segment, and a streak that leaves
    // the frame has an end the pixels do not show.
    let fitted = (config.fit && kind == StreakKind::Trail && !cut_by_edge)
        .then(|| fit_twice(frame, mesh, footprint, noise))
        .flatten()
        .filter(|model| {
            // A fit that wandered off the blob, or spread far wider than
            // its lit footprint, is not of this streak.
            hypot(model.cx - cx, model.cy - cy) <= 0.5 * length + 2.0
                && model.length <= 3.0 * length + 10.0
                && model.sigma <= 3.0 * footprint.sigma + 1.0
        });
    // The lit footprint of a particle track that crosses pixel corners is
    // wider than the track; the fitted width is not.
    let (kind, fitted) = match fitted {
        Some(model) if model.sigma * model.sigma + 1.0 / 12.0 < TRAIL_MIN_WIDTH_SQUARED => {
            (StreakKind::ParticleTrack, None)
        }
        _ => (kind, fitted),
    };
    let model = fitted.unwrap_or(footprint);
    let (c, s) = (cos(model.angle), sin(model.angle));
    let half = 0.5 * model.length;
    let pixels = (model.length + 4.0 * model.sigma) * 4.0 * model.sigma;
    Some(Streak {
        ends: [
            (model.cx - half * c, model.cy - half * s),
            (model.cx + half * c, model.cy + half * s),
        ],
        sigma: model.sigma,
        flux: model.flux,
        peak: stats.peak,
        area: stats.area,
        snr: if noise > 0.0 {
            model.flux / (noise * sqrt(pixels.max(1.0)))
        } else {
            0.0
        },
        kind,
        fitted: fitted.is_some(),
        cut_by_edge,
        saturated: stats.saturated,
    })
}

/// Measures the streaks of the frame that [`super::detect_in`] was just
/// run on with `detect` and the same `scratch`, into `out`, longest first
/// when there are more than it holds. Fails with `InvalidFrame` when the
/// working memory is not that of this frame.
pub fn streaks_in(
    frame: &Frame,
    detect: &DetectConfig,
    config: &StreakConfig,
    scratch: &Scratch,
    out: &mut [Streak],
) -> Result<StreakStats, AsteropeError> {
    let memory = &scratch.detect;
    let cell = detect.cell_size as usize;
    if cell < 4 {
        return Err(AsteropeError::InvalidParameter);
    }
    let cols = frame.width.div_ceil(cell).max(1);
    let rows = frame.height.div_ceil(cell).max(1);
    if memory.mesh_level.len() != cols * rows || memory.column_t.len() != frame.width {
        return Err(AsteropeError::InvalidFrame);
    }
    let mesh = Mesh {
        cols,
        rows,
        cell,
        level: memory.mesh_level.as_slice(),
        sigma: memory.mesh_sigma.as_slice(),
        lower: memory.column_lower.as_slice(),
        upper: memory.column_upper.as_slice(),
        t: memory.column_t.as_slice(),
    };
    let edge = ((frame.width - 1) as u32, (frame.height - 1) as u32);
    let mut stats = StreakStats::default();
    for (index, run) in memory.runs.as_slice().iter().enumerate() {
        if run.parent as usize != index {
            continue;
        }
        let Some(streak) = measure(frame, &mesh, &run.stats, config, edge) else {
            continue;
        };
        if streak.kind == StreakKind::ParticleTrack {
            stats.particle_tracks += 1;
        }
        // Kept in order of length; the shortest gives way when full.
        let length = streak.length();
        let held = stats.found.min(out.len());
        let place = out.get(..held).map_or(0, |kept| {
            kept.iter().filter(|s| s.length() >= length).count()
        });
        if place >= out.len() {
            stats.dropped += 1;
            continue;
        }
        if held == out.len() {
            stats.dropped += 1;
        } else {
            stats.found += 1;
        }
        let last = stats.found.min(out.len());
        if let Some(tail) = out.get_mut(place..last) {
            tail.rotate_right(1);
        }
        if let Some(slot) = out.get_mut(place) {
            *slot = streak;
        }
    }
    Ok(stats)
}

//! Star detection: local background mesh, run-based connected components,
//! false-star rejection and sub-pixel centroiding.

#[cfg(feature = "alloc")]
use alloc::vec::Vec;

use crate::error::AsteropeError;
use crate::math::{ceil, exp, floor, ln, sqrt};
use crate::scratch::{DetectScratch, Scratch, Store};

#[derive(Clone, Copy, Debug)]
pub struct Frame<'a> {
    width: usize,
    height: usize,
    pixels: &'a [u16],
}

impl<'a> Frame<'a> {
    pub fn new(width: u32, height: u32, pixels: &'a [u16]) -> Result<Self, AsteropeError> {
        let (w, h) = (width as usize, height as usize);
        if w < 16 || h < 16 || w.checked_mul(h) != Some(pixels.len()) {
            return Err(AsteropeError::InvalidFrame);
        }
        Ok(Frame {
            width: w,
            height: h,
            pixels,
        })
    }

    pub fn width(&self) -> usize {
        self.width
    }

    pub fn height(&self) -> usize {
        self.height
    }

    /// The pixels, row by row from the top.
    pub fn pixels(&self) -> &'a [u16] {
        self.pixels
    }

    fn at(&self, x: usize, y: usize) -> Option<u16> {
        if x < self.width {
            self.pixels.get(y * self.width + x).copied()
        } else {
            None
        }
    }
}

#[cfg(feature = "ssa")]
mod streaks;
#[cfg(feature = "ssa")]
pub use streaks::{streaks_in, Streak, StreakConfig, StreakKind, StreakStats};

/// A frame flipped left to right. Optics with an odd number of mirrors
/// show the sky reversed, and a reversed sky matches no catalog: every
/// triangle in it is the mirror image of a real one, which the handedness
/// check of the search turns away. Flip such a frame before solving it; the
/// attitude found is then that of the flipped image.
#[cfg(feature = "alloc")]
pub fn mirrored(width: usize, pixels: &[u16]) -> Vec<u16> {
    let mut flipped = Vec::with_capacity(pixels.len());
    for row in pixels.chunks(width.max(1)) {
        flipped.extend(row.iter().rev());
    }
    flipped
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CentroidMethod {
    /// Intensity-weighted center of gravity over a hard circular window.
    CenterOfGravity,
    /// Center of gravity with an iteratively re-centered Gaussian window.
    IterativeWeighted,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DetectConfig {
    /// Background mesh cell size in pixels.
    pub cell_size: u32,
    /// Segmentation threshold in background sigmas.
    pub segment_sigma: f64,
    /// Minimum peak height in background sigmas.
    pub peak_sigma: f64,
    pub min_area: u32,
    pub max_area: u32,
    /// Largest accepted ratio of peak pixel to summed blob flux.
    pub max_sharpness: f64,
    /// Largest accepted major/minor axis ratio.
    pub max_elongation: f64,
    /// Pixel value treated as saturated.
    pub saturation: u16,
    pub method: CentroidMethod,
    pub max_detections: usize,
    /// Keep stars drawn out into trails by the camera's rotation instead of
    /// rejecting everything elongated. A trail is told from a cosmic-ray
    /// track by its width, which is that of a star image.
    pub trails: bool,
    /// Most runs of bright pixels a frame may hold; one with more is
    /// refused as `InvalidFrame`. Detection keeps a record of about 100
    /// bytes for every run, so this is what bounds its memory: a sky frame
    /// of a megapixel has a few thousand runs, one with 2 % of hot pixels
    /// twenty thousand.
    pub max_runs: usize,
}

impl Default for DetectConfig {
    fn default() -> Self {
        DetectConfig {
            cell_size: 32,
            segment_sigma: 3.0,
            peak_sigma: 5.0,
            min_area: 3,
            max_area: 600,
            max_sharpness: 0.7,
            max_elongation: 2.5,
            saturation: 4095,
            method: CentroidMethod::IterativeWeighted,
            max_detections: 64,
            trails: false,
            max_runs: 400_000,
        }
    }
}

impl DetectConfig {
    /// Settings for a tracker that works in lent memory: the defaults, with
    /// the runs of bright pixels limited to one for every 128 pixels and no
    /// fewer than 8192, a few times what a sky frame holds. That bounds the
    /// memory of detection at about a megabyte for a megapixel, where the
    /// default allows forty.
    pub fn flight(width: u32, height: u32) -> DetectConfig {
        let pixels = (width as usize).saturating_mul(height as usize);
        DetectConfig {
            max_runs: (pixels / 128).max(8192),
            ..DetectConfig::default()
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum RejectReason {
    #[default]
    HotPixel,
    CosmicRay,
    TooLarge,
    Edge,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Detection {
    pub x: f64,
    pub y: f64,
    /// Background-subtracted aperture sum in digital numbers.
    pub flux: f64,
    pub peak: f64,
    pub snr: f64,
    pub area: u32,
    pub saturated: bool,
    /// Estimated PSF standard deviation in pixels.
    pub sigma: f64,
    pub shape: BlobShape,
}

impl Detection {
    /// How star-like the blob is, from 0 to 1. A star peaks at its centroid;
    /// nebula knots, lettering and merged pairs do not. Measured on real
    /// photographs, stars give a core ratio of 0.94-1.00, watermark letters
    /// mostly 0.5-0.9 and nebulosity 0.2-0.55; the eighth power turns that
    /// into a steep penalty.
    pub fn stellarity(&self) -> f64 {
        let core = self.shape.core.clamp(0.0, 1.0);
        let squared = core * core;
        let fourth = squared * squared;
        fourth * fourth
    }

    /// Ordering key for pattern matching: bright and star-like first.
    pub fn rank(&self) -> f64 {
        self.flux * self.stellarity()
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct BlobShape {
    /// Major over minor axis of the intensity distribution.
    pub axis_ratio: f64,
    /// Brightest pixel within one pixel of the centroid over the blob peak.
    pub core: f64,
    /// From one end of a star trail to the other, pixels, as the lit
    /// footprint shows it; zero for a blob that is not drawn out. Either
    /// end may be the first.
    pub trail: (f64, f64),
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Rejected {
    pub x: f64,
    pub y: f64,
    pub area: u32,
    pub reason: RejectReason,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct DetectStats {
    pub background: f64,
    pub noise: f64,
    pub blobs: u32,
    pub noise_blobs: u32,
    pub hot_pixels: u32,
    pub cosmic_rays: u32,
    pub too_large: u32,
    pub edge: u32,
    pub stars: u32,
}

#[cfg(feature = "alloc")]
#[derive(Clone, Debug, Default)]
pub struct DetectOutput {
    /// Accepted blobs ordered by `Detection::rank`, best pattern stars first.
    pub detections: Vec<Detection>,
    pub rejected: Vec<Rejected>,
    pub stats: DetectStats,
}

struct Mesh<'m> {
    cols: usize,
    rows: usize,
    cell: usize,
    level: &'m [f32],
    sigma: &'m [f32],
    /// For every column of the frame, the two knots it lies between and
    /// how far it is from the first to the second.
    lower: &'m [u32],
    upper: &'m [u32],
    t: &'m [f32],
}

/// Sigma-clipped mean and standard deviation of sorted samples.
fn clipped_stats(sorted: &[u16]) -> (f32, f32) {
    let n = sorted.len();
    let pick = |fraction: f64| -> f64 {
        let index = ((n as f64 - 1.0) * fraction) as usize;
        sorted.get(index).map_or(0.0, |v| f64::from(*v))
    };
    let mut center = pick(0.5);
    let mut spread = (0.5 * (pick(0.84) - pick(0.16))).max(0.5);
    for _ in 0..3 {
        let lo = center - 3.0 * spread;
        let hi = center + 3.0 * spread;
        let start = sorted.partition_point(|v| f64::from(*v) < lo);
        let end = sorted.partition_point(|v| f64::from(*v) <= hi);
        let Some(kept) = sorted.get(start..end) else {
            break;
        };
        if kept.is_empty() {
            break;
        }
        let count = kept.len() as f64;
        let mean = kept.iter().map(|v| f64::from(*v)).sum::<f64>() / count;
        let variance = kept
            .iter()
            .map(|v| {
                let d = f64::from(*v) - mean;
                d * d
            })
            .sum::<f64>()
            / count;
        center = mean;
        // 1/12 accounts for quantization so a constant cell keeps a non-zero sigma.
        spread = sqrt(variance + 1.0 / 12.0);
    }
    (center as f32, spread as f32)
}

/// Values a cell's samples may span and still be counted instead of sorted.
const COUNT_BINS: usize = 512;

/// `clipped_stats` of samples that were counted and not sorted:
/// `counts[i]` of them have the value `low + i`. The same numbers come out,
/// bit for bit: every sum runs over the samples in rising order, as it does
/// over the sorted list, and a value that occurs several times is added
/// that many times.
fn counted_stats(counts: &[u16], low: u16, n: usize) -> (f32, f32) {
    let value = |offset: usize| f64::from(low) + offset as f64;
    let pick = |fraction: f64| -> f64 {
        let index = ((n as f64 - 1.0) * fraction) as usize;
        let mut below = 0usize;
        for (offset, count) in counts.iter().enumerate() {
            below += usize::from(*count);
            if below > index {
                return value(offset);
            }
        }
        0.0
    };
    let mut center = pick(0.5);
    let mut spread = (0.5 * (pick(0.84) - pick(0.16))).max(0.5);
    for _ in 0..3 {
        let lo = center - 3.0 * spread;
        let hi = center + 3.0 * spread;
        // The values rise with the offset, so those kept, neither below
        // `lo` nor above `hi`, are one stretch: found from both ends.
        let mut start = 0;
        while start < counts.len() && value(start) < lo {
            start += 1;
        }
        let mut end = counts.len();
        while end > start && !(value(end - 1) <= hi) {
            end -= 1;
        }
        let kept = counts.get(start..end).unwrap_or(&[]);
        let first = u32::from(low) + start as u32;
        let (mut total, mut samples) = (0u64, 0u32);
        for (count, sample) in kept.iter().zip(first..) {
            total += u64::from(u32::from(*count) * sample);
            samples += u32::from(*count);
        }
        if samples == 0 {
            break;
        }
        let count = f64::from(samples);
        // Whole numbers add up without rounding, in any order.
        let mean = total as f64 / count;
        let mut squares = 0.0;
        for (count, sample) in kept.iter().zip(first..) {
            if *count != 0 {
                let d = f64::from(sample) - mean;
                let square = d * d;
                for _ in 0..*count {
                    squares += square;
                }
            }
        }
        center = mean;
        // 1/12 accounts for quantization so a constant cell keeps a non-zero sigma.
        spread = sqrt(squares / count + 1.0 / 12.0);
    }
    (center as f32, spread as f32)
}

/// Background level and noise of one cell from its samples. A cell of sky
/// spans a few dozen values, and counting how often each occurs gives the
/// statistics without putting the samples in order; a cell with a bright
/// star in it is sorted.
fn cell_stats(
    samples: &mut [u16],
    (low, high): (u16, u16),
    counts: &mut [u16; COUNT_BINS],
) -> (f32, f32) {
    let span = usize::from(high.saturating_sub(low));
    let Some(used) = counts.get_mut(..=span) else {
        samples.sort_unstable();
        return clipped_stats(samples);
    };
    if samples.len() > usize::from(u16::MAX) {
        samples.sort_unstable();
        return clipped_stats(samples);
    }
    for value in samples.iter() {
        if let Some(count) = used.get_mut(usize::from(*value - low)) {
            *count += 1;
        }
    }
    let stats = counted_stats(used, low, samples.len());
    used.fill(0);
    stats
}

/// Median of each knot and its neighbors, from `values` into `out`.
fn median3x3(
    values: &[f32],
    cols: usize,
    rows: usize,
    out: &mut Store<f32>,
) -> Result<(), AsteropeError> {
    out.clear();
    if cols < 3 || rows < 3 {
        return out.copy_from(values);
    }
    for r in 0..rows {
        for c in 0..cols {
            let mut window = [0.0f32; 9];
            let mut count = 0;
            for rr in r.saturating_sub(1)..=(r + 1).min(rows - 1) {
                for cc in c.saturating_sub(1)..=(c + 1).min(cols - 1) {
                    if let (Some(slot), Some(v)) =
                        (window.get_mut(count), values.get(rr * cols + cc))
                    {
                        *slot = *v;
                        count += 1;
                    }
                }
            }
            let used = window.get_mut(..count).unwrap_or(&mut []);
            used.sort_unstable_by(f32::total_cmp);
            out.push(used.get(count / 2).copied().unwrap_or(0.0))?;
        }
    }
    Ok(())
}

/// Background level and noise of every cell, smoothed, into the scratch.
fn build_mesh(
    frame: &Frame,
    cell: usize,
    scratch: &mut DetectScratch,
) -> Result<(usize, usize), AsteropeError> {
    let cols = frame.width.div_ceil(cell).max(1);
    let rows = frame.height.div_ceil(cell).max(1);
    let stride = if cell >= 16 { 2 } else { 1 };
    let DetectScratch {
        mesh_level,
        mesh_sigma,
        mesh_work,
        samples,
        ..
    } = scratch;
    mesh_level.clear();
    mesh_sigma.clear();
    mesh_level.reserve(cols * rows);
    mesh_sigma.reserve(cols * rows);
    mesh_work.reserve(cols * rows);
    let mut counts = [0u16; COUNT_BINS];
    for r in 0..rows {
        for c in 0..cols {
            let x0 = c * cell;
            let x1 = (x0 + cell).min(frame.width);
            let (y0, y1) = (r * cell, ((r + 1) * cell).min(frame.height));
            let wanted = (x1 - x0).div_ceil(stride) * (y1 - y0).div_ceil(stride);
            samples.fill(wanted, 0)?;
            let mut places = samples.as_mut_slice().iter_mut();
            let (mut low, mut high) = (u16::MAX, 0u16);
            for y in (y0..y1).step_by(stride) {
                if let Some(row) = frame.pixels.get(y * frame.width + x0..y * frame.width + x1) {
                    // The row comes first: a zip asks its first half first,
                    // and a place asked for at the end of a row would be lost.
                    for (value, place) in row.iter().step_by(stride).zip(places.by_ref()) {
                        *place = *value;
                        low = low.min(*value);
                        high = high.max(*value);
                    }
                }
            }
            let (l, s) = cell_stats(samples.as_mut_slice(), (low, high), &mut counts);
            mesh_level.push(l)?;
            mesh_sigma.push(s)?;
        }
    }
    mesh_work.copy_from(mesh_level.as_slice())?;
    median3x3(mesh_work.as_slice(), cols, rows, mesh_level)?;
    mesh_work.copy_from(mesh_sigma.as_slice())?;
    median3x3(mesh_work.as_slice(), cols, rows, mesh_sigma)?;
    Ok((cols, rows))
}

/// The two mesh knots a pixel coordinate lies between, of `count` along its
/// axis, and how far it is from the first to the second.
fn knot(cell: usize, pixel: f64, count: usize) -> (usize, usize, f32) {
    let offset = 0.5 * (cell as f64 - 1.0);
    let position = ((pixel - offset) / cell as f64).clamp(0.0, (count - 1) as f64);
    let lower = floor(position) as usize;
    let upper = (lower + 1).min(count - 1);
    (lower, upper, (position - lower as f64) as f32)
}

impl Mesh<'_> {
    fn knot_position(&self, pixel: f64, count: usize) -> (usize, usize, f32) {
        knot(self.cell, pixel, count)
    }

    /// Background level at the whole pixel `x` of a row whose knots are
    /// `row`: what `eval` gives there, with the column's knots looked up
    /// instead of worked out.
    fn level_at(&self, x: usize, row: (usize, usize, f32)) -> f64 {
        let (r0, r1, ty) = row;
        let (c0, c1, tx) = match (self.lower.get(x), self.upper.get(x), self.t.get(x)) {
            (Some(c0), Some(c1), Some(tx)) => (*c0 as usize, *c1 as usize, *tx),
            _ => self.knot_position(x as f64, self.cols),
        };
        let get = |r: usize, c: usize| self.level.get(r * self.cols + c).copied().unwrap_or(0.0);
        let top = get(r0, c0) + (get(r0, c1) - get(r0, c0)) * tx;
        let bottom = get(r1, c0) + (get(r1, c1) - get(r1, c0)) * tx;
        f64::from(top + (bottom - top) * ty)
    }

    fn eval(&self, x: f64, y: f64) -> (f64, f64) {
        let (c0, c1, tx) = self.knot_position(x, self.cols);
        let (r0, r1, ty) = self.knot_position(y, self.rows);
        let sample = |values: &[f32]| -> f64 {
            let get = |r: usize, c: usize| values.get(r * self.cols + c).copied().unwrap_or(0.0);
            let top = get(r0, c0) + (get(r0, c1) - get(r0, c0)) * tx;
            let bottom = get(r1, c0) + (get(r1, c1) - get(r1, c0)) * tx;
            f64::from(top + (bottom - top) * ty)
        };
        (sample(self.level), sample(self.sigma))
    }

    fn mean(values: &[f32]) -> f64 {
        if values.is_empty() {
            0.0
        } else {
            values.iter().map(|v| f64::from(*v)).sum::<f64>() / values.len() as f64
        }
    }
}

#[derive(Clone, Copy, Debug)]
struct BlobStats {
    area: u32,
    sum: f64,
    sum_x: f64,
    sum_y: f64,
    sum_xx: f64,
    sum_yy: f64,
    sum_xy: f64,
    peak: f64,
    peak_snr: f64,
    min_x: u32,
    max_x: u32,
    min_y: u32,
    max_y: u32,
    saturated: bool,
}

impl BlobStats {
    fn empty() -> Self {
        BlobStats {
            area: 0,
            sum: 0.0,
            sum_x: 0.0,
            sum_y: 0.0,
            sum_xx: 0.0,
            sum_yy: 0.0,
            sum_xy: 0.0,
            peak: 0.0,
            peak_snr: 0.0,
            min_x: u32::MAX,
            max_x: 0,
            min_y: u32::MAX,
            max_y: 0,
            saturated: false,
        }
    }

    fn add_pixel(&mut self, x: usize, y: usize, value: f64, snr: f64, saturated: bool) {
        let (fx, fy) = (x as f64, y as f64);
        self.area += 1;
        self.sum += value;
        self.sum_x += value * fx;
        self.sum_y += value * fy;
        self.sum_xx += value * fx * fx;
        self.sum_yy += value * fy * fy;
        self.sum_xy += value * fx * fy;
        if value > self.peak {
            self.peak = value;
        }
        if snr > self.peak_snr {
            self.peak_snr = snr;
        }
        self.min_x = self.min_x.min(x as u32);
        self.max_x = self.max_x.max(x as u32);
        self.min_y = self.min_y.min(y as u32);
        self.max_y = self.max_y.max(y as u32);
        self.saturated |= saturated;
    }

    fn merge(&mut self, o: &BlobStats) {
        self.area += o.area;
        self.sum += o.sum;
        self.sum_x += o.sum_x;
        self.sum_y += o.sum_y;
        self.sum_xx += o.sum_xx;
        self.sum_yy += o.sum_yy;
        self.sum_xy += o.sum_xy;
        self.peak = self.peak.max(o.peak);
        self.peak_snr = self.peak_snr.max(o.peak_snr);
        self.min_x = self.min_x.min(o.min_x);
        self.max_x = self.max_x.max(o.max_x);
        self.min_y = self.min_y.min(o.min_y);
        self.max_y = self.max_y.max(o.max_y);
        self.saturated |= o.saturated;
    }

    fn centroid(&self) -> (f64, f64) {
        if self.sum > 0.0 {
            (self.sum_x / self.sum, self.sum_y / self.sum)
        } else {
            (
                0.5 * (f64::from(self.min_x) + f64::from(self.max_x)),
                0.5 * (f64::from(self.min_y) + f64::from(self.max_y)),
            )
        }
    }

    /// Unit vector along the major axis of the second-moment matrix.
    fn major_axis(&self) -> (f64, f64) {
        if self.sum <= 0.0 {
            return (1.0, 0.0);
        }
        let (cx, cy) = self.centroid();
        let mxx = self.sum_xx / self.sum - cx * cx;
        let myy = self.sum_yy / self.sum - cy * cy;
        let mxy = self.sum_xy / self.sum - cx * cy;
        let angle = 0.5 * crate::math::atan2(2.0 * mxy, mxx - myy);
        (crate::math::cos(angle), crate::math::sin(angle))
    }

    /// Eigenvalues (major, minor) of the intensity-weighted second-moment matrix.
    fn moments(&self) -> (f64, f64) {
        if self.sum <= 0.0 {
            return (0.0, 0.0);
        }
        let (cx, cy) = self.centroid();
        let mxx = (self.sum_xx / self.sum - cx * cx).max(0.0);
        let myy = (self.sum_yy / self.sum - cy * cy).max(0.0);
        let mxy = self.sum_xy / self.sum - cx * cy;
        let mean = 0.5 * (mxx + myy);
        let diff = 0.5 * (mxx - myy);
        let root = sqrt(diff * diff + mxy * mxy);
        (mean + root, (mean - root).max(0.0))
    }
}

/// A stretch of bright pixels in one row, and while the frame is being
/// segmented the sums of the blob it belongs to.
#[derive(Clone, Copy, Debug)]
pub struct Run {
    x0: u32,
    x1: u32,
    parent: u32,
    stats: BlobStats,
}

impl Default for Run {
    fn default() -> Self {
        Run {
            x0: 0,
            x1: 0,
            parent: 0,
            stats: BlobStats::empty(),
        }
    }
}

fn find_root(runs: &mut [Run], mut index: u32) -> u32 {
    loop {
        let Some(parent) = runs.get(index as usize).map(|r| r.parent) else {
            return index;
        };
        if parent == index {
            return index;
        }
        let grandparent = runs.get(parent as usize).map_or(parent, |r| r.parent);
        if let Some(run) = runs.get_mut(index as usize) {
            run.parent = grandparent;
        }
        index = grandparent;
    }
}

fn union(runs: &mut [Run], a: u32, b: u32) {
    let ra = find_root(runs, a);
    let rb = find_root(runs, b);
    if ra == rb {
        return;
    }
    let (keep, drop) = if ra < rb { (ra, rb) } else { (rb, ra) };
    if let Some(run) = runs.get_mut(drop as usize) {
        run.parent = keep;
    }
}

/// Memory of the segmentation beside the runs.
struct SegmentRows<'r, 's> {
    /// The mesh between the two rows of knots around the row at hand.
    level: &'r mut Store<'s, f32>,
    sigma: &'r mut Store<'s, f32>,
    /// Columns at which the pair of knots changes, and the frame width.
    spans: &'r [u32],
}

/// The brightest pixel value that is certain to lie below the threshold
/// everywhere on a stretch between two mesh knots, where the background is
/// `level.0 + level.1 * t` and its noise `sigma.0 + sigma.1 * t` for `t`
/// from `t.0` to `t.1`. `None` when no value is.
///
/// A straight line is lowest at one of its ends, rounding included, so the
/// lowest threshold of the stretch is known from the two ends; one count is
/// taken off for the rounding of the comparison itself.
fn darkest(level: (f32, f32), sigma: (f32, f32), t: (f32, f32), threshold: f32) -> Option<u16> {
    let lowest = (level.0 + level.1 * t.0).min(level.0 + level.1 * t.1)
        + threshold * (sigma.0 + sigma.1 * t.0).min(sigma.0 + sigma.1 * t.1)
        - 1.0;
    // As a pixel value: none is dark below zero, all are from 65535.
    (lowest >= 0.0).then(|| u16::try_from(lowest as u32).unwrap_or(u16::MAX))
}

fn close_run(
    runs: &mut Store<Run>,
    x0: usize,
    x1: usize,
    stats: BlobStats,
    most: usize,
) -> Result<(), AsteropeError> {
    let run = Run {
        x0: x0 as u32,
        x1: x1 as u32,
        parent: runs.len() as u32,
        stats,
    };
    runs.push_within(run, most)
        .map_err(|_| AsteropeError::InvalidFrame)
}

fn segment(
    frame: &Frame,
    mesh: &Mesh,
    config: &DetectConfig,
    rows: &mut SegmentRows,
    runs: &mut Store<Run>,
) -> Result<(), AsteropeError> {
    let width = frame.width;
    runs.clear();
    let mut previous = 0..0;
    let threshold = config.segment_sigma as f32;
    // A row can add half its width in runs before the limit is looked at.
    let most = config.max_runs.saturating_add(width / 2 + 1);

    for (y, row) in frame.pixels.chunks_exact(width).enumerate() {
        let (r0, r1, ty) = mesh.knot_position(y as f64, mesh.rows);
        let between = |values: &[f32], out: &mut Store<f32>| -> Result<(), AsteropeError> {
            out.clear();
            let a = values
                .get(r0 * mesh.cols..(r0 + 1) * mesh.cols)
                .unwrap_or(&[]);
            let b = values
                .get(r1 * mesh.cols..(r1 + 1) * mesh.cols)
                .unwrap_or(&[]);
            for (p, q) in a.iter().zip(b.iter()) {
                out.push(p + (q - p) * ty)?;
            }
            Ok(())
        };
        between(mesh.level, rows.level)?;
        between(mesh.sigma, rows.sigma)?;
        let (level_knots, sigma_knots) = (rows.level.as_slice(), rows.sigma.as_slice());

        let row_start = runs.len();
        let mut open: Option<(usize, BlobStats)> = None;
        for bounds in rows.spans.windows(2) {
            let (start, end) = match bounds {
                [start, end] => (*start as usize, *end as usize),
                _ => continue,
            };
            let (Some(pixels), Some(ts)) = (row.get(start..end), mesh.t.get(start..end)) else {
                continue;
            };
            let (Some(c0), Some(c1), Some(t_first), Some(t_last)) = (
                mesh.lower.get(start),
                mesh.upper.get(start),
                ts.first(),
                ts.last(),
            ) else {
                continue;
            };
            // Between two knots the level and the noise run straight:
            // `a + (b - a) * t`, with `t` rising along the row.
            let level_a = level_knots.get(*c0 as usize).copied().unwrap_or(0.0);
            let level_b = level_knots.get(*c1 as usize).copied().unwrap_or(level_a);
            let level_step = level_b - level_a;
            let sigma_a = sigma_knots.get(*c0 as usize).copied().unwrap_or(0.0);
            let sigma_b = sigma_knots.get(*c1 as usize).copied().unwrap_or(sigma_a);
            let sigma_step = sigma_b - sigma_a;
            // A straight line is lowest at one of its ends, so a pixel no
            // brighter than the lowest threshold of the stretch, less one
            // count for rounding, is below its own threshold as well and
            // needs no arithmetic. Nearly every pixel of sky is one.
            let dark = darkest(
                (level_a, level_step),
                (sigma_a, sigma_step),
                (*t_first, *t_last),
                threshold,
            );
            let is_dark = |value: u16| dark.is_some_and(|dark| value <= dark);

            let mut offset = 0;
            loop {
                if open.is_none() {
                    // Nothing to close: step over the dark pixels at once.
                    let rest = pixels.get(offset..).unwrap_or(&[]);
                    let skipped = match dark {
                        Some(dark) => rest.iter().position(|value| *value > dark),
                        None => Some(0),
                    };
                    match skipped {
                        Some(skipped) => offset += skipped,
                        None => break,
                    }
                }
                let (Some(value), Some(tx)) = (pixels.get(offset), ts.get(offset)) else {
                    break;
                };
                let level = level_a + level_step * tx;
                let sigma = sigma_a + sigma_step * tx;
                let excess = f32::from(*value) - level;
                if !is_dark(*value) && excess > threshold * sigma {
                    let x = start + offset;
                    let (_, stats) = open.get_or_insert_with(|| (x, BlobStats::empty()));
                    stats.add_pixel(
                        x,
                        y,
                        f64::from(excess),
                        f64::from(excess / sigma),
                        *value >= config.saturation,
                    );
                } else if let Some((x0, stats)) = open.take() {
                    close_run(runs, x0, start + offset, stats, most)?;
                }
                offset += 1;
            }
        }
        if let Some((x0, stats)) = open.take() {
            close_run(runs, x0, width, stats, most)?;
        }
        if runs.len() > config.max_runs {
            return Err(AsteropeError::InvalidFrame);
        }

        // 8-connectivity: runs touch when their column ranges overlap or abut diagonally.
        let runs = runs.as_mut_slice();
        let mut cursor = previous.start;
        for current in row_start..runs.len() {
            let Some((x0, x1)) = runs.get(current).map(|r| (r.x0, r.x1)) else {
                continue;
            };
            while runs
                .get(cursor)
                .is_some_and(|p| cursor < previous.end && p.x1 < x0)
            {
                cursor += 1;
            }
            let mut probe = cursor;
            while probe < previous.end && runs.get(probe).is_some_and(|p| p.x0 <= x1) {
                union(runs, current as u32, probe as u32);
                probe += 1;
            }
        }
        previous = row_start..runs.len();
    }
    Ok(())
}

fn window_sums(
    frame: &Frame,
    mesh: &Mesh,
    cx: f64,
    cy: f64,
    radius: f64,
    weight: impl Fn(f64) -> f64,
) -> (f64, f64, f64) {
    let x_lo = floor(cx - radius).max(0.0) as usize;
    let y_lo = floor(cy - radius).max(0.0) as usize;
    let x_hi = (ceil(cx + radius).max(0.0) as usize).min(frame.width.saturating_sub(1));
    let y_hi = (ceil(cy + radius).max(0.0) as usize).min(frame.height.saturating_sub(1));
    let (mut sum, mut sum_x, mut sum_y) = (0.0, 0.0, 0.0);
    for y in y_lo..=y_hi {
        let row = mesh.knot_position(y as f64, mesh.rows);
        for x in x_lo..=x_hi {
            let dx = x as f64 - cx;
            let dy = y as f64 - cy;
            let r2 = dx * dx + dy * dy;
            if r2 > radius * radius {
                continue;
            }
            let Some(value) = frame.at(x, y) else {
                continue;
            };
            let level = mesh.level_at(x, row);
            let w = weight(r2) * (f64::from(value) - level);
            sum += w;
            sum_x += w * dx;
            sum_y += w * dy;
        }
    }
    (sum, sum_x, sum_y)
}

/// Narrowest trail taken for a star, as the variance across it in square
/// pixels (the pixel's own 1/12 included). A cosmic-ray track is one pixel
/// wide and measures 0.08 to 0.2; a star image narrower than 0.55 px RMS is
/// not one this detector is meant for.
const TRAIL_MIN_WIDTH_SQUARED: f64 = 0.3;

/// Center of gravity and flux of a trail: the light inside an ellipse laid
/// along it, re-centered a few times. A hard-edged window weighs every part
/// of the trail the same, so the result is the middle of the trail, which
/// is where the star stood at the middle of the exposure.
fn trail_centroid(
    frame: &Frame,
    mesh: &Mesh,
    start: (f64, f64),
    axis: (f64, f64),
    half_length: f64,
    half_width: f64,
) -> (f64, f64, f64, f64) {
    let (mut cx, mut cy) = start;
    let reach = half_length.max(half_width);
    let (mut flux, mut pixels) = (0.0, 0.0);
    for _ in 0..4 {
        let x_lo = floor(cx - reach).max(0.0) as usize;
        let y_lo = floor(cy - reach).max(0.0) as usize;
        let x_hi = (ceil(cx + reach).max(0.0) as usize).min(frame.width.saturating_sub(1));
        let y_hi = (ceil(cy + reach).max(0.0) as usize).min(frame.height.saturating_sub(1));
        let (mut sum, mut sum_x, mut sum_y, mut count) = (0.0, 0.0, 0.0, 0.0);
        for y in y_lo..=y_hi {
            let row = mesh.knot_position(y as f64, mesh.rows);
            for x in x_lo..=x_hi {
                let (dx, dy) = (x as f64 - cx, y as f64 - cy);
                let along = (dx * axis.0 + dy * axis.1) / half_length;
                let across = (dy * axis.0 - dx * axis.1) / half_width;
                if along * along + across * across > 1.0 {
                    continue;
                }
                let Some(value) = frame.at(x, y) else {
                    continue;
                };
                let signal = f64::from(value) - mesh.level_at(x, row);
                sum += signal;
                sum_x += signal * dx;
                sum_y += signal * dy;
                count += 1.0;
            }
        }
        (flux, pixels) = (sum, count);
        if sum <= 0.0 {
            break;
        }
        cx += sum_x / sum;
        cy += sum_y / sum;
    }
    let moved = crate::math::hypot(cx - start.0, cy - start.1);
    if moved.is_finite() && moved <= reach {
        (cx, cy, flux, pixels)
    } else {
        (start.0, start.1, flux, pixels)
    }
}

/// Largest background-subtracted value in the 3x3 pixels around a position.
fn core_brightness(frame: &Frame, mesh: &Mesh, x: f64, y: f64) -> f64 {
    let (cx, cy) = (crate::math::round(x), crate::math::round(y));
    let mut best = 0.0f64;
    for dy in -1..=1 {
        for dx in -1..=1 {
            let (px, py) = (cx + f64::from(dx), cy + f64::from(dy));
            if px < 0.0 || py < 0.0 {
                continue;
            }
            if let Some(value) = frame.at(px as usize, py as usize) {
                let level = mesh.level_at(px as usize, mesh.knot_position(py, mesh.rows));
                best = best.max(f64::from(value) - level);
            }
        }
    }
    best
}

/// Gaussian width from the footprint above threshold: for a Gaussian of peak
/// `P`, the area above level `T` is `2 pi sigma^2 ln(P / T)`.
fn estimate_sigma(stats: &BlobStats, segment_sigma: f64) -> f64 {
    let ratio = stats.peak_snr / segment_sigma;
    let estimate = if ratio > 1.3 {
        sqrt(f64::from(stats.area) / (core::f64::consts::TAU * ln(ratio)))
    } else {
        1.0
    };
    estimate.clamp(0.7, 6.0)
}

fn refine_centroid(
    frame: &Frame,
    mesh: &Mesh,
    start: (f64, f64),
    sigma: f64,
    method: CentroidMethod,
) -> (f64, f64) {
    let (mut cx, mut cy) = start;
    let limit = 3.0 * sigma + 2.0;
    match method {
        CentroidMethod::CenterOfGravity => {
            let radius = 2.5 * sigma + 0.5;
            for _ in 0..4 {
                let (sum, sum_x, sum_y) = window_sums(frame, mesh, cx, cy, radius, |_| 1.0);
                if sum <= 0.0 {
                    break;
                }
                cx += sum_x / sum;
                cy += sum_y / sum;
            }
        }
        CentroidMethod::IterativeWeighted => {
            let radius = 3.0 * sigma + 1.0;
            let inv = 1.0 / (2.0 * sigma * sigma);
            for _ in 0..12 {
                let (sum, sum_x, sum_y) =
                    window_sums(frame, mesh, cx, cy, radius, |r2| exp(-r2 * inv));
                if sum <= 0.0 {
                    break;
                }
                // A Gaussian window as wide as the PSF halves the measured offset.
                let (step_x, step_y) = (2.0 * sum_x / sum, 2.0 * sum_y / sum);
                cx += step_x.clamp(-1.0, 1.0);
                cy += step_y.clamp(-1.0, 1.0);
                if step_x * step_x + step_y * step_y < 1e-8 {
                    break;
                }
            }
        }
    }
    let moved = crate::math::hypot(cx - start.0, cy - start.1);
    if moved.is_finite() && moved <= limit {
        (cx, cy)
    } else {
        start
    }
}

/// Keeps `detection` if it is among the `most` best seen so far. The list
/// stays ordered by `Detection::rank`, best first, and of two with the same
/// rank the one found first comes first.
fn keep_best(
    detections: &mut Store<Detection>,
    detection: Detection,
    most: usize,
) -> Result<(), AsteropeError> {
    let rank = detection.rank();
    let position = detections
        .as_slice()
        .partition_point(|d| d.rank().total_cmp(&rank) != core::cmp::Ordering::Less);
    if detections.len() >= most || detections.is_full() {
        let held = detections.len();
        match detections.as_mut_slice().last_mut() {
            Some(last) if position < held => *last = detection,
            _ => return Ok(()),
        }
    } else {
        detections.push(detection)?;
    }
    if let Some(tail) = detections.as_mut_slice().get_mut(position..) {
        tail.rotate_right(1);
    }
    Ok(())
}

/// The background mesh alone, for measuring what it costs.
#[doc(hidden)]
pub fn background_in(
    frame: &Frame,
    config: &DetectConfig,
    scratch: &mut Scratch,
) -> Result<(), AsteropeError> {
    if config.cell_size < 4 {
        return Err(AsteropeError::InvalidParameter);
    }
    build_mesh(frame, config.cell_size as usize, &mut scratch.detect).map(|_| ())
}

/// Finds the stars of a frame in the memory of `scratch`, where
/// `Scratch::detections` and `Scratch::rejected` then show them.
pub fn detect_in(
    frame: &Frame,
    config: &DetectConfig,
    scratch: &mut Scratch,
) -> Result<DetectStats, AsteropeError> {
    if config.cell_size < 4
        || !(config.segment_sigma > 0.0)
        || !(config.peak_sigma >= config.segment_sigma)
        || !(config.max_elongation >= 1.0)
        || config.min_area == 0
    {
        return Err(AsteropeError::InvalidParameter);
    }
    let scratch = &mut scratch.detect;
    scratch.detections.clear();
    scratch.rejected.clear();
    let cell = config.cell_size as usize;
    let (cols, rows) = build_mesh(frame, cell, scratch)?;
    let DetectScratch {
        mesh_level,
        mesh_sigma,
        knots_level,
        knots_sigma,
        column_t,
        column_lower,
        column_upper,
        spans,
        runs,
        detections,
        rejected,
        ..
    } = scratch;
    column_t.clear();
    column_lower.clear();
    column_upper.clear();
    spans.clear();
    column_t.reserve(frame.width);
    column_lower.reserve(frame.width);
    column_upper.reserve(frame.width);
    spans.reserve(cols + 2);
    knots_level.reserve(cols);
    knots_sigma.reserve(cols);
    detections.reserve(config.max_detections.min(4096));
    let mut last = None;
    for x in 0..frame.width {
        let (c0, c1, t) = knot(cell, x as f64, cols);
        if last != Some((c0, c1)) {
            spans.push(x as u32)?;
            last = Some((c0, c1));
        }
        column_lower.push(c0 as u32)?;
        column_upper.push(c1 as u32)?;
        column_t.push(t)?;
    }
    spans.push(frame.width as u32)?;
    let mesh = Mesh {
        cols,
        rows,
        cell,
        level: mesh_level.as_slice(),
        sigma: mesh_sigma.as_slice(),
        lower: column_lower.as_slice(),
        upper: column_upper.as_slice(),
        t: column_t.as_slice(),
    };
    let mut segment_rows = SegmentRows {
        level: knots_level,
        sigma: knots_sigma,
        spans: spans.as_slice(),
    };
    segment(frame, &mesh, config, &mut segment_rows, runs)?;
    let runs = runs.as_mut_slice();

    for index in 0..runs.len() {
        let root = find_root(runs, index as u32) as usize;
        if root == index {
            continue;
        }
        let Some(stats) = runs.get(index).map(|r| r.stats) else {
            continue;
        };
        if let Some(target) = runs.get_mut(root) {
            target.stats.merge(&stats);
        }
    }

    let mut totals = DetectStats {
        background: Mesh::mean(mesh.level),
        noise: Mesh::mean(mesh.sigma),
        ..DetectStats::default()
    };
    let last_x = (frame.width - 1) as u32;
    let last_y = (frame.height - 1) as u32;

    for (index, run) in runs.iter().enumerate() {
        if run.parent as usize != index {
            continue;
        }
        let stats = &run.stats;
        totals.blobs += 1;
        let (bx, by) = stats.centroid();
        // Lent memory holds as many of the rejected as it has room for; the
        // counts are kept for all of them.
        let mut reject = |reason: RejectReason| {
            let _ = rejected.push(Rejected {
                x: bx,
                y: by,
                area: stats.area,
                reason,
            });
        };

        if stats.peak_snr < config.peak_sigma {
            totals.noise_blobs += 1;
            continue;
        }
        if stats.area > config.max_area {
            totals.too_large += 1;
            reject(RejectReason::TooLarge);
            continue;
        }
        if stats.area < config.min_area || stats.peak > config.max_sharpness * stats.sum {
            totals.hot_pixels += 1;
            reject(RejectReason::HotPixel);
            continue;
        }
        let (major, minor) = stats.moments();
        let stretched = stats.area >= 5
            && sqrt((major + 1.0 / 12.0) / (minor + 1.0 / 12.0)) > config.max_elongation;
        // A bright star always lights pixels on both sides of any line through it.
        let collinear = minor < 0.02 && stats.peak_snr > 12.0;
        let trail = config.trails
            && stretched
            && !collinear
            && minor + 1.0 / 12.0 >= TRAIL_MIN_WIDTH_SQUARED;
        if (stretched && !trail) || collinear {
            totals.cosmic_rays += 1;
            reject(RejectReason::CosmicRay);
            continue;
        }
        if stats.min_x == 0 || stats.min_y == 0 || stats.max_x >= last_x || stats.max_y >= last_y {
            totals.edge += 1;
            reject(RejectReason::Edge);
            continue;
        }

        let (sigma, x, y, flux, aperture_pixels) = if trail {
            // The footprint above the threshold is narrower and shorter than
            // the trail, so the window is opened by the same three widths
            // a round star gets.
            let width = sqrt(minor + 1.0 / 12.0);
            let length = sqrt(12.0 * (major - minor).max(0.0));
            let (x, y, flux, pixels) = trail_centroid(
                frame,
                &mesh,
                (bx, by),
                stats.major_axis(),
                0.5 * length + 3.0 * width + 1.0,
                3.0 * width + 1.0,
            );
            (width, x, y, flux, pixels.max(1.0))
        } else {
            let sigma = estimate_sigma(stats, config.segment_sigma);
            let (x, y) = refine_centroid(frame, &mesh, (bx, by), sigma, config.method);
            let aperture = 3.0 * sigma + 1.0;
            let (flux, _, _) = window_sums(frame, &mesh, x, y, aperture, |_| 1.0);
            (
                sigma,
                x,
                y,
                flux,
                core::f64::consts::PI * aperture * aperture,
            )
        };
        let (_, noise) = mesh.eval(x, y);
        let shape = BlobShape {
            axis_ratio: sqrt((major + 1.0 / 12.0) / (minor + 1.0 / 12.0)),
            core: core_brightness(frame, &mesh, x, y) / stats.peak.max(1e-9),
            trail: if trail {
                let (along_x, along_y) = stats.major_axis();
                let length = sqrt(12.0 * (major - minor).max(0.0));
                (along_x * length, along_y * length)
            } else {
                (0.0, 0.0)
            },
        };
        let detection = Detection {
            shape,
            x,
            y,
            flux,
            peak: stats.peak,
            snr: if noise > 0.0 {
                flux / (noise * sqrt(aperture_pixels))
            } else {
                0.0
            },
            area: stats.area,
            saturated: stats.saturated,
            sigma,
        };
        keep_best(detections, detection, config.max_detections)?;
    }

    totals.stars = detections.len() as u32;
    Ok(totals)
}

#[cfg(feature = "alloc")]
pub fn detect(frame: &Frame, config: &DetectConfig) -> Result<DetectOutput, AsteropeError> {
    let mut scratch = Scratch::growing();
    let stats = detect_in(frame, config, &mut scratch)?;
    Ok(DetectOutput {
        detections: scratch.detections().to_vec(),
        rejected: scratch.rejected().to_vec(),
        stats,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rng::Rng;

    /// The statistics of a cell from counts are those from the sorted
    /// samples, to the bit, whatever the samples.
    #[test]
    fn counted_statistics_equal_sorted_ones() {
        let mut rng = Rng::new(11);
        let mut counts = [0u16; COUNT_BINS];
        for case in 0..20_000 {
            let n = 1 + rng.below(300) as usize;
            let base = rng.below(65_000) as u16;
            let span = match case % 5 {
                0 => 1,
                1 => 2,
                2 => 40,
                3 => COUNT_BINS as u32,
                _ => 1 + rng.below(1200),
            };
            let mut samples: Vec<u16> = (0..n)
                .map(|_| base.saturating_add(rng.below(span) as u16))
                .collect();
            // A star in one cell in ten: a few samples far above the rest.
            if case % 10 == 0 {
                for sample in samples.iter_mut().take(3) {
                    *sample = sample.saturating_add(rng.below(400) as u16);
                }
            }
            let low = *samples.iter().min().unwrap();
            let high = *samples.iter().max().unwrap();
            let found = cell_stats(&mut samples.clone(), (low, high), &mut counts);
            samples.sort_unstable();
            let wanted = clipped_stats(&samples);
            assert_eq!(
                (found.0.to_bits(), found.1.to_bits()),
                (wanted.0.to_bits(), wanted.1.to_bits()),
                "case {case}: {n} samples from {low} to {high}"
            );
            assert!(counts.iter().all(|count| *count == 0));
        }
    }

    /// No pixel at or below the dark limit of a stretch passes the
    /// threshold test anywhere on it.
    #[test]
    fn a_dark_pixel_is_below_its_threshold_everywhere() {
        let mut rng = Rng::new(12);
        let mut limits = 0;
        for _ in 0..200_000 {
            let level = (
                rng.range(0.0, 60_000.0) as f32,
                rng.range(-300.0, 300.0) as f32,
            );
            let sigma = (rng.range(0.3, 80.0) as f32, rng.range(-20.0, 20.0) as f32);
            let first = rng.uniform() as f32;
            let last = first + (1.0 - first) * rng.uniform() as f32;
            let threshold = rng.range(0.5, 8.0) as f32;
            let Some(dark) = darkest(level, sigma, (first, last), threshold) else {
                continue;
            };
            limits += 1;
            for step in 0..=8 {
                let t = first + (last - first) * step as f32 / 8.0;
                let t = t.clamp(first, last);
                for value in [dark, dark.saturating_sub(1), dark / 2, 0] {
                    let excess = f32::from(value) - (level.0 + level.1 * t);
                    assert!(
                        !(excess > threshold * (sigma.0 + sigma.1 * t)),
                        "{value} passes at {t} of {level:?} {sigma:?}"
                    );
                }
            }
        }
        assert!(limits > 150_000);
    }
}

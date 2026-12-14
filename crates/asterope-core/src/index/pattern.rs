//! Asterope Patterns (`.astp`): a table of four-star patterns for narrow
//! fields, laid out to be searched in place.
//!
//! A pattern is four stars. Its six separations, divided by the largest,
//! leave five ratios that do not depend on the scale; sorted and cut into
//! bins they give the place of the pattern in an open-addressed table
//! (linear probing). The pair index grows with the square of the star
//! density; this table grows with the area of the sky over the field.
//!
//! The table does not hold every pattern. Circles the size of the field
//! are laid over the sky, closer together than they are wide, and each
//! gives the patterns of its few brightest stars: the ones a frame that
//! covers it shows first.
//!
//! Header (96 bytes, little-endian): magic `ASTP`, `u16` version, `u16`
//! header length, `u32` star count, `u32` pattern count, `u32` slot count,
//! `u32` CRC-32 of everything after the header, `u32` CRC-32 of the records
//! of the catalog the table was built from, `u32` bins per ratio, `f64`
//! largest separation inside a pattern, `f64` smallest largest separation of
//! a pattern, `f64` smallest separation between two table stars (radians),
//! `f64` faintest magnitude, `u32` flags (bit 0: star positions take three
//! bytes), `u32` stars taken from each circle, `f64` distance between
//! circle centers (radians), 12 reserved bytes, `u32` CRC-32 of the header
//! with this field as zero. A header whose own check is zero is refused.
//!
//! Star records follow (16 bytes: `u32` catalog index, three `f32` ICRS
//! unit-vector components), then the slots: four star positions each,
//! `u16` (8 bytes a slot) or three bytes (12 bytes a slot) when there are
//! more than 65 535 stars. A slot of all ones is empty.

#[cfg(feature = "alloc")]
use alloc::collections::BTreeMap;
#[cfg(feature = "alloc")]
use alloc::vec;
#[cfg(feature = "alloc")]
use alloc::vec::Vec;

use super::Bytes;
#[cfg(feature = "alloc")]
use crate::bytes::header_crc;
use crate::bytes::{crc32, header_sealed, Reader, Scrub, ScrubStatus};
#[cfg(feature = "alloc")]
use crate::camera::Camera;
#[cfg(feature = "alloc")]
use crate::catalog::Catalog;
#[cfg(feature = "alloc")]
use crate::catalog::Stars;
use crate::error::AsteropeError;
#[cfg(feature = "alloc")]
use crate::math::{ceil, cos, sin, sqrt, PI};
use crate::math::{floor, Vec3};

pub const MAGIC: [u8; 4] = *b"ASTP";
pub const VERSION: u16 = 1;
pub const HEADER_LEN: usize = 96;
const HEADER_CHECK: usize = 92;
pub const STAR_LEN: usize = 16;
pub const SLOT_LEN: usize = 8;
pub const WIDE_SLOT_LEN: usize = 12;
const WIDE_FLAG: u32 = 1;
/// Most bins a ratio is cut into; five of them fit one 64-bit key.
pub const MAX_BINS: u32 = 4096;
/// Most stars three bytes can name, one value being kept for "empty".
const MAX_STARS: usize = 0x00FF_FFFE;
/// Most stars of a circle that patterns are formed from.
pub const MAX_PER_FIELD: u32 = 16;
/// Patterns gathered before those found twice are dropped.
#[cfg(feature = "alloc")]
const DEDUP_AT: usize = 6_000_000;
/// Slots for every thousand patterns.
#[cfg(feature = "alloc")]
const SLOTS_PER_THOUSAND: usize = 1334;
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PatternConfig {
    /// A star closer than this to a brighter table star is left out, radians.
    pub separation: f64,
    /// Largest separation between two stars of a pattern, radians: the
    /// width of the circles laid over the sky.
    pub max_angle: f64,
    /// Patterns whose largest separation is smaller are left out, radians:
    /// the ratios of a small pattern are known poorly.
    pub min_angle: f64,
    /// Bins each ratio is cut into.
    pub ratio_bins: u32,
    /// Faintest catalog star considered.
    pub faintest: f64,
    /// Brightest stars of each circle that patterns are formed from.
    pub per_field: u32,
    /// Distance between the centers of neighboring circles, radians.
    pub spacing: f64,
    pub max_patterns: usize,
}

#[cfg(feature = "alloc")]
impl PatternConfig {
    /// Settings for a camera: circles as wide as a square of the sensor's
    /// area, 0.21 of that apart, five stars from each. Closer circles or
    /// more stars lock a little more often with a larger table
    /// (`docs/validation.md`, section 28).
    pub fn for_camera(catalog: &Catalog, camera: &Camera) -> Result<PatternConfig, AsteropeError> {
        let area = camera.solid_angle();
        if !(area > 0.0) {
            return Err(AsteropeError::InvalidParameter);
        }
        let side = sqrt(area);
        // A ratio is known to about twice the pixel tolerance over the
        // largest separation; three quarters of a bin at the typical one.
        let typical_px = 0.5 * side / camera.pixel_scale();
        let bins = (floor(typical_px / 2.0) as u32).clamp(16, MAX_BINS);
        Ok(PatternConfig {
            separation: side / 16.0,
            max_angle: side,
            min_angle: side / 4.0,
            ratio_bins: bins,
            faintest: catalog.mag_limit(),
            per_field: 5,
            spacing: 0.21 * side,
            max_patterns: 8_000_000,
        })
    }
}

/// How much of a table is checked when it is opened.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Check {
    Header,
    Whole,
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct Layout {
    stars: usize,
    patterns: usize,
    slots: usize,
    checksum: u32,
    catalog: u32,
    config: PatternConfig,
    wide: bool,
}

impl Layout {
    fn slot_len(&self) -> usize {
        if self.wide {
            WIDE_SLOT_LEN
        } else {
            SLOT_LEN
        }
    }

    fn payload_len(&self) -> Option<usize> {
        let stars = self.stars.checked_mul(STAR_LEN)?;
        let slots = self.slots.checked_mul(self.slot_len())?;
        stars.checked_add(slots)
    }

    fn payload<'a>(&self, bytes: &'a [u8]) -> &'a [u8] {
        let end = self
            .payload_len()
            .and_then(|len| len.checked_add(HEADER_LEN));
        end.and_then(|end| bytes.get(HEADER_LEN..end))
            .unwrap_or(&[])
    }

    fn parse(bytes: &[u8], check: Check) -> Result<Layout, AsteropeError> {
        let mut header = Reader::new(bytes, AsteropeError::IndexTruncated);
        if header.take::<4>()? != MAGIC {
            return Err(AsteropeError::IndexBadMagic);
        }
        let version = header.u16()?;
        let header_len = usize::from(header.u16()?);
        if version != VERSION || header_len != HEADER_LEN {
            return Err(AsteropeError::IndexUnsupportedVersion);
        }
        let stars = header.u32()? as usize;
        let patterns = header.u32()? as usize;
        let slots = header.u32()? as usize;
        let checksum = header.u32()?;
        let catalog = header.u32()?;
        let ratio_bins = header.u32()?;
        let max_angle = header.f64()?;
        let min_angle = header.f64()?;
        let separation = header.f64()?;
        let faintest = header.f64()?;
        let flags = header.u32()?;
        let per_field = header.u32()?;
        let spacing = header.f64()?;
        header.take::<16>()?;

        let layout = Layout {
            stars,
            patterns,
            slots,
            checksum,
            catalog,
            config: PatternConfig {
                separation,
                max_angle,
                min_angle,
                ratio_bins,
                faintest,
                per_field,
                spacing,
                max_patterns: patterns,
            },
            wide: flags & WIDE_FLAG != 0,
        };
        let payload_len = layout.payload_len().ok_or(AsteropeError::IndexTruncated)?;
        let payload = header
            .bytes
            .get(..payload_len)
            .ok_or(AsteropeError::IndexTruncated)?;
        if !header_sealed(bytes, HEADER_LEN, HEADER_CHECK) {
            return Err(AsteropeError::IndexChecksumMismatch);
        }
        let too_many = stars > MAX_STARS || (!layout.wide && stars >= usize::from(u16::MAX));
        let sane = flags & !WIDE_FLAG == 0
            && (1..=MAX_BINS).contains(&ratio_bins)
            && patterns < slots.max(1)
            && max_angle.is_finite()
            && min_angle.is_finite()
            && separation.is_finite()
            && spacing.is_finite()
            && max_angle > 0.0
            && min_angle >= 0.0
            && separation >= 0.0;
        if too_many || !sane {
            return Err(AsteropeError::IndexCorrupt);
        }
        if check == Check::Whole && crc32(payload) != checksum {
            return Err(AsteropeError::IndexChecksumMismatch);
        }
        Ok(layout)
    }

    fn view<'a>(&self, bytes: &'a [u8]) -> PatternView<'a> {
        let stars_end = HEADER_LEN + self.stars * STAR_LEN;
        let slots_end = stars_end + self.slots * self.slot_len();
        PatternView {
            stars: bytes
                .get(HEADER_LEN..stars_end)
                .unwrap_or(&[])
                .as_chunks()
                .0,
            slots: bytes.get(stars_end..slots_end).unwrap_or(&[]),
            slot_len: self.slot_len(),
            count: self.slots,
            bins: self.config.ratio_bins,
        }
    }
}

/// A star of the table: its place in the catalog and where it stands.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PatternStar {
    pub catalog_index: u32,
    /// ICRS direction as stored, single precision and not renormalized.
    pub dir: Vec3,
}

/// Borrowed sections of a pattern table, decoded on access.
#[derive(Clone, Copy, Debug)]
pub struct PatternView<'a> {
    stars: &'a [[u8; STAR_LEN]],
    slots: &'a [u8],
    slot_len: usize,
    count: usize,
    bins: u32,
}

fn decode_star(record: &[u8; STAR_LEN]) -> PatternStar {
    let [c0, c1, c2, c3, x0, x1, x2, x3, y0, y1, y2, y3, z0, z1, z2, z3] = *record;
    PatternStar {
        catalog_index: u32::from_le_bytes([c0, c1, c2, c3]),
        dir: Vec3::new(
            f64::from(f32::from_le_bytes([x0, x1, x2, x3])),
            f64::from(f32::from_le_bytes([y0, y1, y2, y3])),
            f64::from(f32::from_le_bytes([z0, z1, z2, z3])),
        ),
    }
}

/// A set of ratio bins as one well-mixed number.
fn mixed(bins: &[u32; 5], per_ratio: u32) -> u64 {
    let mut key = 0u64;
    for bin in bins {
        key = key
            .wrapping_mul(u64::from(per_ratio))
            .wrapping_add(u64::from(*bin));
    }
    key.wrapping_mul(0x9E37_79B9_7F4A_7C15) >> 32
}

/// The place in the table where the search for a set of ratio bins starts.
fn home(bins: &[u32; 5], per_ratio: u32, slots: usize) -> usize {
    (mixed(bins, per_ratio) % (slots.max(1) as u64)) as usize
}

impl<'a> PatternView<'a> {
    pub fn star_count(&self) -> usize {
        self.stars.len()
    }

    pub fn slot_count(&self) -> usize {
        self.count
    }

    pub fn bins(&self) -> u32 {
        self.bins
    }

    pub fn star(&self, position: u32) -> Option<PatternStar> {
        self.stars.get(position as usize).map(decode_star)
    }

    /// The four stars of a slot; `None` for an empty slot or one past the
    /// end.
    pub fn slot(&self, position: usize) -> Option<[u32; 4]> {
        let start = position.checked_mul(self.slot_len)?;
        let record = self.slots.get(start..start.checked_add(self.slot_len)?)?;
        let stars = match *record {
            [a0, a1, b0, b1, c0, c1, d0, d1] => {
                let wide = |lo: u8, hi: u8| {
                    let value = u16::from_le_bytes([lo, hi]);
                    (value != u16::MAX).then_some(u32::from(value))
                };
                [wide(a0, a1)?, wide(b0, b1)?, wide(c0, c1)?, wide(d0, d1)?]
            }
            [a0, a1, a2, b0, b1, b2, c0, c1, c2, d0, d1, d2] => {
                let wide = |b0: u8, b1: u8, b2: u8| {
                    let value = u32::from_le_bytes([b0, b1, b2, 0]);
                    (value != 0x00FF_FFFF).then_some(value)
                };
                [
                    wide(a0, a1, a2)?,
                    wide(b0, b1, b2)?,
                    wide(c0, c1, c2)?,
                    wide(d0, d1, d2)?,
                ]
            }
            _ => return None,
        };
        Some(stars)
    }

    /// Calls `visit` with the stars of every pattern stored from the home
    /// of `bins` to the next empty slot. Patterns of other bins that were
    /// pushed along are among them; the visitor tells them apart by their
    /// geometry. `visit` returns `true` to stop.
    pub fn probe<F>(&self, bins: &[u32; 5], mut visit: F) -> Result<bool, AsteropeError>
    where
        F: FnMut([u32; 4]) -> Result<bool, AsteropeError>,
    {
        let slots = self.count;
        let mut position = home(bins, self.bins, slots);
        for _ in 0..slots {
            let Some(stars) = self.slot(position) else {
                return Ok(false);
            };
            if visit(stars)? {
                return Ok(true);
            }
            position += 1;
            if position >= slots {
                position = 0;
            }
        }
        Ok(false)
    }
}

/// The bin of a ratio between 0 and 1.
pub(crate) fn ratio_bin(ratio: f64, bins: u32) -> u32 {
    let top = bins.saturating_sub(1);
    let scaled = floor(ratio * f64::from(bins));
    if scaled >= f64::from(top) {
        top
    } else if scaled > 0.0 {
        scaled as u32
    } else {
        0
    }
}

/// The six separations between four directions: 01, 02, 03, 12, 13, 23.
pub(crate) fn separations(dirs: &[Vec3; 4]) -> [f64; 6] {
    let [a, b, c, d] = dirs;
    [
        a.angle_to(*b),
        a.angle_to(*c),
        a.angle_to(*d),
        b.angle_to(*c),
        b.angle_to(*d),
        c.angle_to(*d),
    ]
}

/// The largest of six separations and the other five over it, ascending.
pub(crate) fn ratios(separations: &[f64; 6]) -> (f64, [f64; 5]) {
    let mut sorted = *separations;
    sorted.sort_unstable_by(f64::total_cmp);
    let [a, b, c, d, e, largest] = sorted;
    let scale = if largest > 0.0 { 1.0 / largest } else { 0.0 };
    (
        largest,
        [a * scale, b * scale, c * scale, d * scale, e * scale],
    )
}

/// Four-star pattern table over its serialized form: built in memory, or
/// borrowed from bytes written ahead of time and searched in place.
#[derive(Clone, Debug)]
pub struct PatternIndex<'a> {
    bytes: Bytes<'a>,
    layout: Layout,
}

impl<'a> PatternIndex<'a> {
    /// Reads a table written by [`PatternIndex::as_bytes`] without copying
    /// it, checking the header and every record.
    pub fn from_bytes(bytes: &'a [u8]) -> Result<PatternIndex<'a>, AsteropeError> {
        Ok(PatternIndex {
            layout: Layout::parse(bytes, Check::Whole)?,
            bytes: Bytes::Lent(bytes),
        })
    }

    /// Like [`PatternIndex::from_bytes`] but checks the header only, for
    /// storage whose integrity is checked elsewhere.
    pub fn from_bytes_unverified(bytes: &'a [u8]) -> Result<PatternIndex<'a>, AsteropeError> {
        Ok(PatternIndex {
            layout: Layout::parse(bytes, Check::Header)?,
            bytes: Bytes::Lent(bytes),
        })
    }

    /// Reads every record again and compares with the check the table was
    /// stored with: `Err` when a bit has changed since it was opened.
    pub fn scrub(&self) -> Result<(), AsteropeError> {
        Layout::parse(self.bytes.get(), Check::Whole).map(|_| ())
    }

    /// The same check a piece at a time: reads up to `budget` bytes and
    /// says whether the pass is finished.
    pub fn scrub_step(&self, state: &mut Scrub, budget: usize) -> ScrubStatus {
        let bytes = self.bytes.get();
        match state.step(self.layout.payload(bytes), self.layout.checksum, budget) {
            ScrubStatus::Clean if Layout::parse(bytes, Check::Header).is_err() => {
                ScrubStatus::Corrupt
            }
            status => status,
        }
    }

    pub fn as_bytes(&self) -> &[u8] {
        self.bytes.get()
    }

    #[cfg(feature = "alloc")]
    pub fn into_owned(self) -> PatternIndex<'static> {
        PatternIndex {
            bytes: Bytes::Held(match self.bytes {
                Bytes::Lent(bytes) => bytes.to_vec(),
                Bytes::Held(bytes) => bytes,
            }),
            layout: self.layout,
        }
    }

    pub fn view(&self) -> PatternView<'_> {
        self.layout.view(self.bytes.get())
    }

    pub fn star_count(&self) -> usize {
        self.layout.stars
    }

    pub fn pattern_count(&self) -> usize {
        self.layout.patterns
    }

    pub fn slot_count(&self) -> usize {
        self.layout.slots
    }

    pub fn config(&self) -> &PatternConfig {
        &self.layout.config
    }

    /// CRC-32 of the records of the catalog the table was built from
    /// (`Stars::records_crc`).
    pub fn catalog_crc(&self) -> u32 {
        self.layout.catalog
    }
}

#[cfg(feature = "alloc")]
fn chord(angle: f64) -> f64 {
    2.0 * sin(0.5 * angle)
}

/// Stars by the cell of a cubic grid their direction falls in.
#[cfg(feature = "alloc")]
struct Grid {
    cell: f64,
    cells: BTreeMap<(i32, i32, i32), Vec<u32>>,
}

#[cfg(feature = "alloc")]
impl Grid {
    fn new(reach: f64) -> Grid {
        Grid {
            cell: chord(reach).max(1e-6),
            cells: BTreeMap::new(),
        }
    }

    fn key(&self, dir: Vec3) -> (i32, i32, i32) {
        let at = |v: f64| floor((v + 1.0) / self.cell) as i32;
        (at(dir.x), at(dir.y), at(dir.z))
    }

    fn insert(&mut self, dir: Vec3, id: u32) {
        self.cells.entry(self.key(dir)).or_default().push(id);
    }

    /// Calls `visit` with every star of the 27 cells around `dir`.
    fn near<F: FnMut(u32)>(&self, dir: Vec3, mut visit: F) {
        let (x, y, z) = self.key(dir);
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    if let Some(ids) = self.cells.get(&(x + dx, y + dy, z + dz)) {
                        for id in ids {
                            visit(*id);
                        }
                    }
                }
            }
        }
    }
}

#[cfg(feature = "alloc")]
fn write_position(out: &mut Vec<u8>, star: u32, wide: bool) {
    let [b0, b1, b2, _] = star.to_le_bytes();
    out.push(b0);
    out.push(b1);
    if wide {
        out.push(b2);
    }
}

#[cfg(feature = "alloc")]
impl PatternIndex<'static> {
    pub fn build(
        catalog: &Catalog,
        config: &PatternConfig,
    ) -> Result<PatternIndex<'static>, AsteropeError> {
        if !(config.max_angle > config.min_angle)
            || !(config.min_angle >= 0.0)
            || !(config.max_angle < 1.0)
            || !(config.separation >= 0.0)
            || !(config.separation < config.max_angle)
            || !(1..=MAX_BINS).contains(&config.ratio_bins)
            || !(4..=MAX_PER_FIELD).contains(&config.per_field)
            || !(config.spacing > 1e-4)
        {
            return Err(AsteropeError::InvalidParameter);
        }

        // The brightest stars that keep their distance from one another.
        let cos_separation = cos(config.separation);
        let mut kept: Vec<(u32, Vec3)> = Vec::new();
        let mut grid = Grid::new(config.separation);
        for (catalog_index, star) in catalog.stars().iter().enumerate() {
            if !(star.mag <= config.faintest) {
                break;
            }
            let mut crowded = false;
            grid.near(star.dir, |id| {
                if let Some((_, other)) = kept.get(id as usize) {
                    crowded |= other.dot(star.dir) > cos_separation;
                }
            });
            if crowded {
                continue;
            }
            if kept.len() >= MAX_STARS {
                return Err(AsteropeError::IndexTooLarge);
            }
            grid.insert(star.dir, kept.len() as u32);
            kept.push((catalog_index as u32, star.dir));
        }

        // Circles over the whole sky, their centers on a spiral that spaces
        // them evenly (a Fibonacci lattice). The brightest stars of each
        // give its patterns; neighboring circles share most of theirs.
        let radius = 0.5 * config.max_angle;
        let cos_radius = cos(radius);
        let mut grid = Grid::new(radius);
        for (id, (_, dir)) in kept.iter().enumerate() {
            grid.insert(*dir, id as u32);
        }
        let centers = ceil(4.0 * PI / (config.spacing * config.spacing)).max(1.0);
        if !(centers < 1e8) {
            return Err(AsteropeError::InvalidParameter);
        }
        let centers = centers as u64;
        let golden = PI * (3.0 - sqrt(5.0));
        let mut found: Vec<[u32; 4]> = Vec::new();
        let mut inside: Vec<u32> = Vec::new();
        for center in 0..centers {
            let z = 1.0 - (2.0 * center as f64 + 1.0) / centers as f64;
            let ring = sqrt((1.0 - z * z).max(0.0));
            let turn = golden * center as f64;
            let axis = Vec3::new(ring * cos(turn), ring * sin(turn), z);
            inside.clear();
            grid.near(axis, |id| {
                if kept
                    .get(id as usize)
                    .is_some_and(|(_, dir)| dir.dot(axis) >= cos_radius)
                {
                    inside.push(id);
                }
            });
            inside.sort_unstable();
            inside.truncate(config.per_field as usize);
            for (i, a) in inside.iter().enumerate() {
                for (j, b) in inside.iter().enumerate().skip(i + 1) {
                    for (k, c) in inside.iter().enumerate().skip(j + 1) {
                        for d in inside.iter().skip(k + 1) {
                            found.push([*a, *b, *c, *d]);
                        }
                    }
                }
            }
            if found.len() > DEDUP_AT {
                found.sort_unstable();
                found.dedup();
                if found.len() > config.max_patterns {
                    return Err(AsteropeError::IndexTooLarge);
                }
            }
        }
        found.sort_unstable();
        found.dedup();

        let bins = config.ratio_bins;
        let mut patterns: Vec<([u32; 4], u64)> = Vec::new();
        for stars in &found {
            let mut dirs = [Vec3::ZERO; 4];
            for (dir, star) in dirs.iter_mut().zip(stars) {
                if let Some((_, at)) = kept.get(*star as usize) {
                    *dir = *at;
                }
            }
            let (largest, five) = ratios(&separations(&dirs));
            if largest < config.min_angle || largest > config.max_angle {
                continue;
            }
            if patterns.len() >= config.max_patterns {
                return Err(AsteropeError::IndexTooLarge);
            }
            let key = five.map(|ratio| ratio_bin(ratio, bins));
            patterns.push((*stars, mixed(&key, bins)));
        }
        drop(found);

        // Only the stars some pattern uses are stored, in their old order.
        let mut used = vec![false; kept.len()];
        for (stars, _) in &patterns {
            for star in stars {
                if let Some(flag) = used.get_mut(*star as usize) {
                    *flag = true;
                }
            }
        }
        let mut renamed = vec![0u32; kept.len()];
        let mut stored: Vec<(u32, Vec3)> = Vec::new();
        for ((flag, name), star) in used.iter().zip(renamed.iter_mut()).zip(kept.iter()) {
            if *flag {
                *name = stored.len() as u32;
                stored.push(*star);
            }
        }
        for (stars, _) in &mut patterns {
            for star in stars {
                *star = renamed.get(*star as usize).copied().unwrap_or(0);
            }
        }
        let kept = stored;

        let slots = patterns.len() * SLOTS_PER_THOUSAND / 1000 + 1;
        if u32::try_from(slots).is_err() {
            return Err(AsteropeError::IndexTooLarge);
        }
        let mut table: Vec<Option<[u32; 4]>> = vec![None; slots];
        for (stars, key) in &patterns {
            let mut position = (key % slots as u64) as usize;
            while table.get(position).is_some_and(Option::is_some) {
                position += 1;
                if position >= slots {
                    position = 0;
                }
            }
            if let Some(slot) = table.get_mut(position) {
                *slot = Some(*stars);
            }
        }

        let wide = kept.len() >= usize::from(u16::MAX);
        let slot_len = if wide { WIDE_SLOT_LEN } else { SLOT_LEN };
        let mut out = Vec::with_capacity(HEADER_LEN + kept.len() * STAR_LEN + slots * slot_len);
        out.extend_from_slice(&MAGIC);
        out.extend_from_slice(&VERSION.to_le_bytes());
        out.extend_from_slice(&(HEADER_LEN as u16).to_le_bytes());
        out.extend_from_slice(&(kept.len() as u32).to_le_bytes());
        out.extend_from_slice(&(patterns.len() as u32).to_le_bytes());
        out.extend_from_slice(&(slots as u32).to_le_bytes());
        out.extend_from_slice(&[0u8; 4]);
        out.extend_from_slice(&catalog.records_crc().to_le_bytes());
        out.extend_from_slice(&config.ratio_bins.to_le_bytes());
        out.extend_from_slice(&config.max_angle.to_le_bytes());
        out.extend_from_slice(&config.min_angle.to_le_bytes());
        out.extend_from_slice(&config.separation.to_le_bytes());
        out.extend_from_slice(&config.faintest.to_le_bytes());
        out.extend_from_slice(&(if wide { WIDE_FLAG } else { 0 }).to_le_bytes());
        out.extend_from_slice(&config.per_field.to_le_bytes());
        out.extend_from_slice(&config.spacing.to_le_bytes());
        out.extend_from_slice(&[0u8; 16]);
        for (catalog_index, dir) in &kept {
            out.extend_from_slice(&catalog_index.to_le_bytes());
            out.extend_from_slice(&(dir.x as f32).to_le_bytes());
            out.extend_from_slice(&(dir.y as f32).to_le_bytes());
            out.extend_from_slice(&(dir.z as f32).to_le_bytes());
        }
        for slot in &table {
            match slot {
                Some(stars) => {
                    for star in stars {
                        write_position(&mut out, *star, wide);
                    }
                }
                None => out.extend(core::iter::repeat_n(0xFF, slot_len)),
            }
        }
        let checksum = crc32(out.get(HEADER_LEN..).unwrap_or(&[]));
        if let Some(slot) = out.get_mut(20..24) {
            slot.copy_from_slice(&checksum.to_le_bytes());
        }
        if let Some(check) = header_crc(&out, HEADER_LEN, HEADER_CHECK) {
            if let Some(slot) = out.get_mut(HEADER_CHECK..HEADER_CHECK + 4) {
                slot.copy_from_slice(&check.to_le_bytes());
            }
        }
        let layout = Layout::parse(&out, Check::Header)?;
        Ok(PatternIndex {
            bytes: Bytes::Held(out),
            layout,
        })
    }

    /// Table for a camera; see [`PatternConfig::for_camera`].
    pub fn for_camera(
        catalog: &Catalog,
        camera: &Camera,
    ) -> Result<PatternIndex<'static>, AsteropeError> {
        PatternIndex::build(catalog, &PatternConfig::for_camera(catalog, camera)?)
    }
}

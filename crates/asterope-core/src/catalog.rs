//! Asterope Catalog v1 (`.astc`): a compact little-endian star table.
//!
//! Header (32 bytes): magic `ASTC`, `u16` version, `u16` record size, `u32`
//! count, `f32` epoch year, `f32` magnitude limit, `u32` CRC-32 of the record
//! payload, `u32` CRC-32 of the header with this field as zero, 4 reserved
//! bytes. Records (24 bytes): `u32` HIP id, three `f32`
//! ICRS unit-vector components, `i16` proper motions in RA*cos(dec) and Dec
//! (0.25 mas/yr units), `i16` V magnitude and `i16` B-V (millimagnitudes).
//! Records are sorted by ascending magnitude, so any prefix is a brighter
//! sub-catalog.

#[cfg(feature = "alloc")]
use alloc::vec::Vec;

pub use crate::bytes::crc32;
#[cfg(feature = "alloc")]
use crate::bytes::header_crc;
use crate::bytes::{header_intact, header_sealed, Reader};
pub use crate::bytes::{Scrub, ScrubStatus};
use crate::error::AsteropeError;
#[cfg(feature = "alloc")]
use crate::math::round;
use crate::math::{cos, Vec3, ARCSEC, PI};

pub const MAGIC: [u8; 4] = *b"ASTC";
pub const VERSION: u16 = 1;
pub const HEADER_LEN: usize = 32;
pub const RECORD_LEN: usize = 24;
/// Offset of the header's own check in the header.
const HEADER_CHECK: usize = 24;
const PM_UNIT_MAS: f64 = 0.25;
const B_V_MISSING: i16 = i16::MIN;

/// Identifiers with this bit set name a Tycho-2 star, not a Hipparcos one.
const TYCHO_FLAG: u32 = 1 << 31;

/// Packs a Tycho-2 designation `TYC1-TYC2-TYC3` into a star identifier:
/// the flag bit, then 14 bits of `TYC1`, 14 of `TYC2` and 2 of `TYC3`.
pub fn tycho_id(tyc1: u32, tyc2: u32, tyc3: u32) -> Option<u32> {
    (tyc1 < 1 << 14 && tyc2 < 1 << 14 && tyc3 < 1 << 2)
        .then_some(TYCHO_FLAG | tyc1 << 16 | tyc2 << 2 | tyc3)
}

/// A star identifier as astronomers write it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Designation {
    Hipparcos(u32),
    Tycho(u32, u32, u32),
}

impl Designation {
    pub fn of(id: u32) -> Designation {
        if id & TYCHO_FLAG == 0 {
            Designation::Hipparcos(id)
        } else {
            Designation::Tycho(id >> 16 & 0x3fff, id >> 2 & 0x3fff, id & 3)
        }
    }
}

impl core::fmt::Display for Designation {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Designation::Hipparcos(number) => write!(f, "HIP {number}"),
            Designation::Tycho(a, b, c) => write!(f, "TYC {a}-{b}-{c}"),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Star {
    /// Hipparcos number, or a packed Tycho-2 designation (see [`tycho_id`]).
    pub hip: u32,
    /// ICRS unit vector at the catalog epoch.
    pub dir: Vec3,
    /// Proper motion in RA * cos(dec), mas/yr.
    pub pm_ra: f64,
    /// Proper motion in declination, mas/yr.
    pub pm_dec: f64,
    pub mag: f64,
    pub b_v: Option<f64>,
}

impl Star {
    /// Linear proper-motion propagation on the tangent plane.
    pub fn propagated(&self, years: f64) -> Star {
        let east = match Vec3::Z.cross(self.dir).normalized() {
            Some(e) => e,
            None => return *self,
        };
        let north = self.dir.cross(east);
        let mas = ARCSEC / 1000.0;
        let shifted = self.dir
            + east.scale(self.pm_ra * mas * years)
            + north.scale(self.pm_dec * mas * years);
        Star {
            dir: shifted.normalized().unwrap_or(self.dir),
            ..*self
        }
    }
}

/// A table of stars the solver can read: the decoded [`Catalog`], or a
/// [`CatalogView`] over the bytes of a catalog file.
pub trait Stars {
    fn len(&self) -> usize;

    fn is_empty(&self) -> bool {
        self.len() == 0
    }

    /// Magnitude of the faintest star.
    fn mag_limit(&self) -> f64;

    fn star(&self, index: usize) -> Option<Star>;

    /// Identifier of a star, without working out where it stands.
    fn hip(&self, index: usize) -> Option<u32> {
        self.star(index).map(|s| s.hip)
    }

    /// CRC-32 of the star records as a catalog file holds them. It names
    /// the catalog: a pattern table carries the one it was built from.
    fn records_crc(&self) -> u32;

    /// Calls `visit` with every star no fainter than `faintest` that lies
    /// within `reach` radians of `axis`, in catalog order. Stars farther
    /// out may be passed as well; the visitor makes the exact test.
    fn gather<F>(
        &self,
        axis: Vec3,
        reach: f64,
        faintest: f64,
        visit: F,
    ) -> Result<(), AsteropeError>
    where
        F: FnMut(u32, &Star) -> Result<(), AsteropeError>;
}

/// The parts of a catalog header the readers need.
struct Header<'a> {
    count: usize,
    epoch_year: f64,
    mag_limit: f64,
    checksum: u32,
    payload: &'a [u8],
}

/// How much of a catalog file is checked when it is opened.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Check {
    /// The header only.
    Header,
    /// Header and records against their checks; a header without a check,
    /// as files written before it existed have it, is accepted.
    Lenient,
    /// As above, and a header without a check is refused.
    Strict,
}

impl<'a> Header<'a> {
    fn parse(bytes: &'a [u8], check: Check) -> Result<Header<'a>, AsteropeError> {
        let mut header = Reader::new(bytes, AsteropeError::CatalogTruncated);
        if header.take::<4>()? != MAGIC {
            return Err(AsteropeError::CatalogBadMagic);
        }
        let version = header.u16()?;
        let record_len = usize::from(header.u16()?);
        if version != VERSION || record_len != RECORD_LEN {
            return Err(AsteropeError::CatalogUnsupportedVersion);
        }
        let count = header.u32()? as usize;
        let epoch_year = f64::from(header.f32()?);
        let mag_limit = f64::from(header.f32()?);
        let checksum = header.u32()?;
        header.take::<8>()?;
        let intact = match check {
            Check::Header | Check::Lenient => header_intact(bytes, HEADER_LEN, HEADER_CHECK),
            Check::Strict => header_sealed(bytes, HEADER_LEN, HEADER_CHECK),
        };
        if !intact {
            return Err(AsteropeError::CatalogChecksumMismatch);
        }

        let payload_len = count
            .checked_mul(RECORD_LEN)
            .ok_or(AsteropeError::CatalogTruncated)?;
        let payload = header
            .bytes
            .get(..payload_len)
            .ok_or(AsteropeError::CatalogTruncated)?;
        if check != Check::Header && crc32(payload) != checksum {
            return Err(AsteropeError::CatalogChecksumMismatch);
        }
        Ok(Header {
            count,
            epoch_year,
            mag_limit,
            checksum,
            payload,
        })
    }
}

/// A star as its record gives it: the direction not yet normalized.
struct Record {
    hip: u32,
    raw: Vec3,
    pm_ra: f64,
    pm_dec: f64,
    mag: f64,
    b_v: Option<f64>,
}

impl Record {
    fn decode(record: &[u8; RECORD_LEN]) -> Record {
        let [h0, h1, h2, h3, x0, x1, x2, x3, y0, y1, y2, y3, z0, z1, z2, z3, a0, a1, d0, d1, m0, m1, c0, c1] =
            *record;
        let b_v_raw = i16::from_le_bytes([c0, c1]);
        Record {
            hip: u32::from_le_bytes([h0, h1, h2, h3]),
            raw: Vec3::new(
                f64::from(f32::from_le_bytes([x0, x1, x2, x3])),
                f64::from(f32::from_le_bytes([y0, y1, y2, y3])),
                f64::from(f32::from_le_bytes([z0, z1, z2, z3])),
            ),
            pm_ra: f64::from(i16::from_le_bytes([a0, a1])) * PM_UNIT_MAS,
            pm_dec: f64::from(i16::from_le_bytes([d0, d1])) * PM_UNIT_MAS,
            mag: f64::from(i16::from_le_bytes([m0, m1])) / 1000.0,
            b_v: (b_v_raw != B_V_MISSING).then(|| f64::from(b_v_raw) / 1000.0),
        }
    }

    /// The largest stored magnitude that is `<= faintest` once read, or
    /// `None` when no record can be.
    fn faintest_raw(faintest: f64) -> Option<i16> {
        let holds = |raw: i16| f64::from(raw) / 1000.0 <= faintest;
        if !holds(i16::MIN) {
            return None;
        }
        let (mut low, mut high) = (i16::MIN, i16::MAX);
        while low < high {
            let middle = ((i32::from(low) + i32::from(high) + 1) >> 1) as i16;
            if holds(middle) {
                low = middle;
            } else {
                high = middle - 1;
            }
        }
        Some(low)
    }

    fn mag(record: &[u8; RECORD_LEN]) -> f64 {
        let [.., m0, m1, _, _] = *record;
        f64::from(i16::from_le_bytes([m0, m1])) / 1000.0
    }

    fn star(&self) -> Option<Star> {
        Some(Star {
            hip: self.hip,
            dir: self.raw.normalized()?,
            pm_ra: self.pm_ra,
            pm_dec: self.pm_dec,
            mag: self.mag,
            b_v: self.b_v,
        })
    }
}

/// Largest proper motion a record can hold, radians per year.
const PM_BOUND: f64 = 1.5 * 32_768.0 * PM_UNIT_MAS * ARCSEC / 1000.0;
/// How far the single-precision test of a stored direction may be off
/// from the exact one, as a cosine, generously: the stored components are
/// rounded, and so are the axis and the three products.
const COARSE_SLACK: f64 = 4e-6;

/// A catalog read in place: the bytes of a `.astc` file stay where they
/// are, in read-only storage if need be, and a star is worked out when it
/// is asked for. Nothing is copied and nothing is allocated.
///
/// The stars are those [`Catalog::parse`] gives, bit for bit; after
/// [`CatalogView::at_epoch`] those of [`Catalog::at_epoch`], and after one
/// [`CatalogView::aberrate`] those of one [`Catalog::aberrate`].
#[derive(Clone, Copy, Debug)]
pub struct CatalogView<'a> {
    records: &'a [[u8; RECORD_LEN]],
    /// The whole file, for looking it over again.
    bytes: &'a [u8],
    payload: &'a [u8],
    checksum: u32,
    check: Check,
    epoch_year: f64,
    mag_limit: f64,
    /// Years of proper motion applied on reading.
    years: Option<f64>,
    /// Observer velocity over the speed of light applied on reading.
    beta: Option<Vec3>,
}

impl<'a> CatalogView<'a> {
    /// Checks the file like [`Catalog::parse`] does and reads it in place.
    pub fn parse(bytes: &'a [u8]) -> Result<CatalogView<'a>, AsteropeError> {
        CatalogView::open(bytes, Check::Lenient)
    }

    /// Like [`CatalogView::parse`], and refuses a file whose header carries
    /// no check of its own.
    pub fn parse_strict(bytes: &'a [u8]) -> Result<CatalogView<'a>, AsteropeError> {
        CatalogView::open(bytes, Check::Strict)
    }

    /// Like [`CatalogView::parse`] but skips the checksum pass over the
    /// records, for storage whose integrity is checked elsewhere.
    pub fn parse_unverified(bytes: &'a [u8]) -> Result<CatalogView<'a>, AsteropeError> {
        CatalogView::open(bytes, Check::Header)
    }

    fn open(bytes: &'a [u8], check: Check) -> Result<CatalogView<'a>, AsteropeError> {
        let header = Header::parse(bytes, check)?;
        let (records, _) = header.payload.as_chunks::<RECORD_LEN>();
        if records.len() != header.count {
            return Err(AsteropeError::CatalogTruncated);
        }
        if records
            .iter()
            .any(|r| Record::decode(r).raw.normalized().is_none())
        {
            return Err(AsteropeError::CatalogTruncated);
        }
        Ok(CatalogView {
            records,
            bytes,
            payload: header.payload,
            checksum: header.checksum,
            check,
            epoch_year: header.epoch_year,
            mag_limit: header.mag_limit,
            years: None,
            beta: None,
        })
    }

    pub fn epoch_year(&self) -> f64 {
        self.epoch_year + self.years.unwrap_or(0.0)
    }

    /// The same stars with proper motion applied up to `epoch_year`.
    pub fn at_epoch(&self, epoch_year: f64) -> CatalogView<'a> {
        CatalogView {
            years: Some(epoch_year - self.epoch_year),
            ..*self
        }
    }

    /// Shows every star where an observer with velocity `beta = v / c`
    /// sees it (see `ephem`). Each call replaces the velocity given before.
    pub fn aberrate(&mut self, beta: Vec3) {
        self.beta = Some(beta);
    }

    /// Number of leading stars with magnitude `<= mag`.
    pub fn count_brighter_than(&self, mag: f64) -> usize {
        self.records.partition_point(|r| Record::mag(r) <= mag)
    }

    fn resolve(&self, record: &Record) -> Option<Star> {
        let mut star = record.star()?;
        if let Some(years) = self.years {
            star = star.propagated(years);
        }
        if let Some(beta) = self.beta {
            star.dir = crate::ephem::aberrate(star.dir, beta);
        }
        Some(star)
    }

    /// Reads the header and every record again and compares with the
    /// file's checks: `Err` when a bit has changed since the catalog was
    /// opened.
    pub fn scrub(&self) -> Result<(), AsteropeError> {
        let check = match self.check {
            Check::Strict => Check::Strict,
            Check::Header | Check::Lenient => Check::Lenient,
        };
        Header::parse(self.bytes, check).map(|_| ())
    }

    /// The same check a piece at a time: reads up to `budget` bytes and
    /// says whether the pass is finished.
    pub fn scrub_step(&self, state: &mut Scrub, budget: usize) -> ScrubStatus {
        match state.step(self.payload, self.checksum, budget) {
            ScrubStatus::Clean if Header::parse(self.bytes, Check::Header).is_err() => {
                ScrubStatus::Corrupt
            }
            status => status,
        }
    }
}

impl Stars for CatalogView<'_> {
    fn len(&self) -> usize {
        self.records.len()
    }

    fn mag_limit(&self) -> f64 {
        self.mag_limit
    }

    fn star(&self, index: usize) -> Option<Star> {
        self.resolve(&Record::decode(self.records.get(index)?))
    }

    fn hip(&self, index: usize) -> Option<u32> {
        let [h0, h1, h2, h3, ..] = *self.records.get(index)?;
        Some(u32::from_le_bytes([h0, h1, h2, h3]))
    }

    fn records_crc(&self) -> u32 {
        self.checksum
    }

    fn gather<F>(
        &self,
        axis: Vec3,
        reach: f64,
        faintest: f64,
        mut visit: F,
    ) -> Result<(), AsteropeError>
    where
        F: FnMut(u32, &Star) -> Result<(), AsteropeError>,
    {
        // Every record is looked at with three single-precision products
        // and a whole-number comparison. A star is worked out in full, with
        // its square root, only when its stored direction is near enough
        // that proper motion and aberration could bring it into reach.
        let moved = PM_BOUND * self.years.map_or(0.0, f64::abs)
            + 1.01 * self.beta.map_or(0.0, |beta| beta.norm());
        let coarse = (cos((reach + moved).min(PI)) - COARSE_SLACK) as f32;
        let (ax, ay, az) = (axis.x as f32, axis.y as f32, axis.z as f32);
        let Some(faintest) = Record::faintest_raw(faintest) else {
            return Ok(());
        };
        for (index, bytes) in self.records.iter().enumerate() {
            let [_, _, _, _, x0, x1, x2, x3, y0, y1, y2, y3, z0, z1, z2, z3, _, _, _, _, m0, m1, _, _] =
                *bytes;
            if i16::from_le_bytes([m0, m1]) > faintest {
                break;
            }
            let alignment = f32::from_le_bytes([x0, x1, x2, x3]) * ax
                + f32::from_le_bytes([y0, y1, y2, y3]) * ay
                + f32::from_le_bytes([z0, z1, z2, z3]) * az;
            if alignment < coarse {
                continue;
            }
            if let Some(star) = self.resolve(&Record::decode(bytes)) {
                visit(index as u32, &star)?;
            }
        }
        Ok(())
    }
}

/// The catalog of a tracker: read in place, or decoded into memory.
#[derive(Clone, Debug)]
pub enum CatalogStore<'a> {
    InPlace(CatalogView<'a>),
    #[cfg(feature = "alloc")]
    Decoded(Catalog),
}

impl Stars for CatalogStore<'_> {
    fn len(&self) -> usize {
        match self {
            CatalogStore::InPlace(view) => view.len(),
            #[cfg(feature = "alloc")]
            CatalogStore::Decoded(catalog) => catalog.len(),
        }
    }

    fn records_crc(&self) -> u32 {
        match self {
            CatalogStore::InPlace(view) => view.records_crc(),
            #[cfg(feature = "alloc")]
            CatalogStore::Decoded(catalog) => catalog.records_crc(),
        }
    }

    fn mag_limit(&self) -> f64 {
        match self {
            CatalogStore::InPlace(view) => view.mag_limit(),
            #[cfg(feature = "alloc")]
            CatalogStore::Decoded(catalog) => catalog.mag_limit(),
        }
    }

    fn star(&self, index: usize) -> Option<Star> {
        match self {
            CatalogStore::InPlace(view) => view.star(index),
            #[cfg(feature = "alloc")]
            CatalogStore::Decoded(catalog) => catalog.star(index),
        }
    }

    fn hip(&self, index: usize) -> Option<u32> {
        match self {
            CatalogStore::InPlace(view) => view.hip(index),
            #[cfg(feature = "alloc")]
            CatalogStore::Decoded(catalog) => catalog.hip(index),
        }
    }

    fn gather<F>(
        &self,
        axis: Vec3,
        reach: f64,
        faintest: f64,
        visit: F,
    ) -> Result<(), AsteropeError>
    where
        F: FnMut(u32, &Star) -> Result<(), AsteropeError>,
    {
        match self {
            CatalogStore::InPlace(view) => view.gather(axis, reach, faintest, visit),
            #[cfg(feature = "alloc")]
            CatalogStore::Decoded(catalog) => catalog.gather(axis, reach, faintest, visit),
        }
    }
}

#[cfg(feature = "alloc")]
#[derive(Clone, Debug)]
pub struct Catalog {
    stars: Vec<Star>,
    epoch_year: f64,
    mag_limit: f64,
    /// CRC-32 of the records a file of these stars holds.
    records: u32,
}

#[cfg(feature = "alloc")]
impl Stars for Catalog {
    fn len(&self) -> usize {
        self.stars.len()
    }

    fn mag_limit(&self) -> f64 {
        self.mag_limit
    }

    fn star(&self, index: usize) -> Option<Star> {
        self.stars.get(index).copied()
    }

    fn records_crc(&self) -> u32 {
        self.records
    }

    fn gather<F>(
        &self,
        _axis: Vec3,
        _reach: f64,
        faintest: f64,
        mut visit: F,
    ) -> Result<(), AsteropeError>
    where
        F: FnMut(u32, &Star) -> Result<(), AsteropeError>,
    {
        for (index, star) in self.stars.iter().enumerate() {
            if !(star.mag <= faintest) {
                break;
            }
            visit(index as u32, star)?;
        }
        Ok(())
    }
}

#[cfg(feature = "alloc")]
fn quantize_i16(value: f64) -> i16 {
    let rounded = round(value);
    if rounded >= f64::from(i16::MAX) {
        i16::MAX
    } else if rounded <= f64::from(i16::MIN + 1) {
        i16::MIN + 1
    } else {
        rounded as i16
    }
}

/// The records of a catalog file for these stars.
#[cfg(feature = "alloc")]
fn records(stars: &[Star]) -> Vec<u8> {
    let mut payload = Vec::with_capacity(stars.len() * RECORD_LEN);
    for star in stars {
        payload.extend_from_slice(&star.hip.to_le_bytes());
        payload.extend_from_slice(&(star.dir.x as f32).to_le_bytes());
        payload.extend_from_slice(&(star.dir.y as f32).to_le_bytes());
        payload.extend_from_slice(&(star.dir.z as f32).to_le_bytes());
        payload.extend_from_slice(&quantize_i16(star.pm_ra / PM_UNIT_MAS).to_le_bytes());
        payload.extend_from_slice(&quantize_i16(star.pm_dec / PM_UNIT_MAS).to_le_bytes());
        payload.extend_from_slice(&quantize_i16(star.mag * 1000.0).to_le_bytes());
        let b_v = star.b_v.map_or(B_V_MISSING, |v| quantize_i16(v * 1000.0));
        payload.extend_from_slice(&b_v.to_le_bytes());
    }
    payload
}

#[cfg(feature = "alloc")]
impl Catalog {
    /// Builds a catalog from stars, sorting them by ascending magnitude.
    pub fn from_stars(mut stars: Vec<Star>, epoch_year: f64) -> Catalog {
        stars.sort_by(|a, b| a.mag.total_cmp(&b.mag).then(a.hip.cmp(&b.hip)));
        let mag_limit = stars.last().map_or(0.0, |s| s.mag);
        Catalog {
            records: crc32(&records(&stars)),
            stars,
            epoch_year,
            mag_limit,
        }
    }

    pub fn parse(bytes: &[u8]) -> Result<Catalog, AsteropeError> {
        let header = Header::parse(bytes, Check::Lenient)?;
        let (records, _) = header.payload.as_chunks::<RECORD_LEN>();
        let mut stars = Vec::with_capacity(header.count);
        for record in records {
            stars.push(
                Record::decode(record)
                    .star()
                    .ok_or(AsteropeError::CatalogTruncated)?,
            );
        }
        Ok(Catalog {
            stars,
            epoch_year: header.epoch_year,
            mag_limit: header.mag_limit,
            records: header.checksum,
        })
    }

    /// A check over every decoded star, to compare with a later one: a
    /// difference means memory has changed in between.
    pub fn seal(&self) -> u32 {
        let mut crc = Scrub::new();
        for star in &self.stars {
            let color = star.b_v.unwrap_or(f64::NAN);
            for value in [
                star.dir.x,
                star.dir.y,
                star.dir.z,
                star.mag,
                star.pm_ra,
                star.pm_dec,
                color,
            ] {
                crc.fold(&value.to_bits().to_le_bytes());
            }
            crc.fold(&star.hip.to_le_bytes());
        }
        crc.value()
    }

    pub fn encode(&self) -> Vec<u8> {
        let payload = records(&self.stars);
        let mut out = Vec::with_capacity(HEADER_LEN + payload.len());
        out.extend_from_slice(&MAGIC);
        out.extend_from_slice(&VERSION.to_le_bytes());
        out.extend_from_slice(&(RECORD_LEN as u16).to_le_bytes());
        out.extend_from_slice(&(self.stars.len() as u32).to_le_bytes());
        out.extend_from_slice(&(self.epoch_year as f32).to_le_bytes());
        out.extend_from_slice(&(self.mag_limit as f32).to_le_bytes());
        out.extend_from_slice(&crc32(&payload).to_le_bytes());
        out.extend_from_slice(&[0u8; 8]);
        out.extend_from_slice(&payload);
        if let Some(check) = header_crc(&out, HEADER_LEN, HEADER_CHECK) {
            if let Some(slot) = out.get_mut(HEADER_CHECK..HEADER_CHECK + 4) {
                slot.copy_from_slice(&check.to_le_bytes());
            }
        }
        out
    }

    pub fn stars(&self) -> &[Star] {
        &self.stars
    }

    pub fn len(&self) -> usize {
        self.stars.len()
    }

    pub fn is_empty(&self) -> bool {
        self.stars.is_empty()
    }

    pub fn epoch_year(&self) -> f64 {
        self.epoch_year
    }

    pub fn mag_limit(&self) -> f64 {
        self.mag_limit
    }

    /// Number of leading stars with magnitude `<= mag`.
    pub fn count_brighter_than(&self, mag: f64) -> usize {
        self.stars.partition_point(|s| s.mag <= mag)
    }

    /// The stars no fainter than `mag`; indices into the result agree with
    /// indices into `self`.
    pub fn brighter_than(&self, mag: f64) -> Catalog {
        let stars: Vec<Star> = self
            .stars
            .iter()
            .take(self.count_brighter_than(mag))
            .copied()
            .collect();
        Catalog {
            mag_limit: stars.last().map_or(0.0, |s| s.mag),
            records: crc32(&records(&stars)),
            stars,
            epoch_year: self.epoch_year,
        }
    }

    /// Shifts every star by the aberration of an observer whose velocity
    /// changed by `beta = v / c` (see `ephem`). Shifts add to first order,
    /// so a later call with the change in velocity keeps the catalog current
    /// without a second copy.
    pub fn aberrate(&mut self, beta: Vec3) {
        for star in &mut self.stars {
            star.dir = crate::ephem::aberrate(star.dir, beta);
        }
    }

    /// Moves every star to where the atmosphere shows it to an observer
    /// whose zenith is `zenith` (ICRS axes; see `solar::zenith`). An
    /// attitude solved against the result refers to the true sky.
    pub fn refract(&mut self, zenith: Vec3) {
        for star in &mut self.stars {
            star.dir = crate::solar::add_refraction(star.dir, zenith);
        }
    }

    /// Catalog with proper motion applied up to `epoch_year`.
    pub fn at_epoch(&self, epoch_year: f64) -> Catalog {
        let years = epoch_year - self.epoch_year;
        Catalog {
            stars: self.stars.iter().map(|s| s.propagated(years)).collect(),
            epoch_year,
            mag_limit: self.mag_limit,
            records: self.records,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample() -> Catalog {
        Catalog::from_stars(
            vec![
                Star {
                    hip: 32349,
                    dir: Vec3::new(-0.1875, 0.9392, -0.2876).normalized().unwrap(),
                    pm_ra: -546.01,
                    pm_dec: -1223.08,
                    mag: -1.44,
                    b_v: Some(0.009),
                },
                Star {
                    hip: 57939,
                    dir: Vec3::new(-0.78, 0.05, 0.62).normalized().unwrap(),
                    pm_ra: 4003.69,
                    pm_dec: -5813.0,
                    mag: 6.42,
                    b_v: None,
                },
            ],
            2000.0,
        )
    }

    #[test]
    fn crc_matches_reference_vector() {
        assert_eq!(crc32(b"123456789"), 0xCBF4_3926);
    }

    #[test]
    fn round_trip() {
        let catalog = sample();
        let parsed = Catalog::parse(&catalog.encode()).unwrap();
        assert_eq!(parsed.len(), 2);
        let (a, b) = (parsed.stars()[1], catalog.stars()[1]);
        assert_eq!(a.hip, 57939);
        assert!(a.dir.angle_to(b.dir) < 1e-7);
        assert!((a.pm_dec - b.pm_dec).abs() <= 0.125);
        assert!((a.mag - b.mag).abs() < 1e-3);
        assert_eq!(a.b_v, None);
        assert_eq!(parsed.count_brighter_than(0.0), 1);
    }

    #[test]
    fn rejects_corruption_without_panicking() {
        let bytes = sample().encode();
        assert_eq!(
            Catalog::parse(&bytes[..10]).unwrap_err(),
            AsteropeError::CatalogTruncated
        );
        assert_eq!(
            Catalog::parse(&bytes[..bytes.len() - 1]).unwrap_err(),
            AsteropeError::CatalogTruncated
        );
        let mut bad_magic = bytes.clone();
        bad_magic[0] = b'X';
        assert_eq!(
            Catalog::parse(&bad_magic).unwrap_err(),
            AsteropeError::CatalogBadMagic
        );
        let mut flipped = bytes.clone();
        flipped[HEADER_LEN + 5] ^= 0x10;
        assert_eq!(
            Catalog::parse(&flipped).unwrap_err(),
            AsteropeError::CatalogChecksumMismatch
        );
        let mut version = bytes;
        version[4] = 9;
        assert_eq!(
            Catalog::parse(&version).unwrap_err(),
            AsteropeError::CatalogUnsupportedVersion
        );
    }

    #[test]
    fn a_view_gives_the_stars_of_the_decoded_catalog() {
        let bytes = sample().encode();
        let decoded = Catalog::parse(&bytes).unwrap();
        let view = CatalogView::parse_strict(&bytes).unwrap();
        assert_eq!(Stars::len(&view), 2);
        assert_eq!(view.count_brighter_than(0.0), 1);
        for (index, star) in decoded.stars().iter().enumerate() {
            assert_eq!(view.star(index), Some(*star));
            assert_eq!(view.hip(index), Some(star.hip));
        }
        assert_eq!(view.star(2), None);

        let beta = Vec3::new(1e-4, -2e-5, 3e-5);
        let mut moved = view.at_epoch(2050.0);
        moved.aberrate(beta);
        let mut expected = decoded.at_epoch(2050.0);
        expected.aberrate(beta);
        for (index, star) in expected.stars().iter().enumerate() {
            assert_eq!(moved.star(index), Some(*star));
        }

        // Every star within reach is passed on, and none fainter than asked.
        let axis = decoded.stars()[1].dir;
        let mut seen = alloc::vec::Vec::new();
        view.gather(axis, 0.01, 10.0, |index, star| {
            seen.push((index, star.hip));
            Ok(())
        })
        .unwrap();
        assert_eq!(seen, [(1, 57939)]);
        seen.clear();
        view.gather(axis, 3.2, 0.0, |index, star| {
            seen.push((index, star.hip));
            Ok(())
        })
        .unwrap();
        assert_eq!(seen, [(0, 32349)]);
    }

    #[test]
    fn a_view_looks_its_bytes_over_and_refuses_what_changed() {
        let bytes = sample().encode();
        let view = CatalogView::parse(&bytes).unwrap();
        assert_eq!(view.scrub(), Ok(()));
        let mut state = Scrub::new();
        assert_eq!(view.scrub_step(&mut state, 10), ScrubStatus::Pending);
        assert_eq!(view.scrub_step(&mut state, 1000), ScrubStatus::Clean);

        let mut changed = bytes.clone();
        changed[HEADER_LEN + 30] ^= 4;
        assert_eq!(
            CatalogView::parse(&changed).unwrap_err(),
            AsteropeError::CatalogChecksumMismatch
        );
        let late = CatalogView::parse_unverified(&changed).unwrap();
        assert_eq!(late.scrub(), Err(AsteropeError::CatalogChecksumMismatch));
        assert_eq!(late.scrub_step(&mut state, 1000), ScrubStatus::Corrupt);

        // A header without a check of its own: read, but not strictly.
        let mut unchecked = bytes;
        unchecked[HEADER_CHECK..HEADER_CHECK + 4].fill(0);
        assert!(CatalogView::parse(&unchecked).is_ok());
        assert_eq!(
            CatalogView::parse_strict(&unchecked).unwrap_err(),
            AsteropeError::CatalogChecksumMismatch
        );
    }

    #[test]
    fn stored_magnitudes_are_compared_as_they_would_be_read() {
        for faintest in [-40.0, -1.4405, 0.0, 6.4995, 6.5, 32.767, 40.0, f64::NAN] {
            let limit = Record::faintest_raw(faintest);
            for raw in [i16::MIN, -1441, -1440, 0, 6499, 6500, 6501, i16::MAX] {
                let read = f64::from(raw) / 1000.0 <= faintest;
                assert_eq!(
                    limit.is_some_and(|limit| raw <= limit),
                    read,
                    "{raw} {faintest}"
                );
            }
        }
    }

    #[test]
    fn tycho_designations_survive_packing() {
        use alloc::string::ToString;
        let id = tycho_id(9537, 12121, 3).unwrap();
        assert_eq!(Designation::of(id), Designation::Tycho(9537, 12121, 3));
        assert_eq!(Designation::of(id).to_string(), "TYC 9537-12121-3");
        assert_eq!(Designation::of(118_322).to_string(), "HIP 118322");
        assert_eq!(tycho_id(1 << 14, 1, 1), None);
        assert_eq!(tycho_id(1, 1, 4), None);
    }

    #[test]
    fn proper_motion_moves_star_by_expected_angle() {
        let star = sample().stars()[1];
        let moved = star.propagated(10.0);
        let expected = (4003.69f64.hypot(5813.0)) * 10.0 / 1000.0 * ARCSEC;
        assert!((moved.dir.angle_to(star.dir) - expected).abs() < 1e-9);
    }
}

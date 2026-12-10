use crate::error::AsteropeError;

/// Little-endian cursor over a byte slice; running out of bytes yields `error`.
pub(crate) struct Reader<'a> {
    pub bytes: &'a [u8],
    pub error: AsteropeError,
}

impl<'a> Reader<'a> {
    pub fn new(bytes: &'a [u8], error: AsteropeError) -> Reader<'a> {
        Reader { bytes, error }
    }

    pub fn take<const N: usize>(&mut self) -> Result<[u8; N], AsteropeError> {
        let (head, rest) = self.bytes.split_first_chunk::<N>().ok_or(self.error)?;
        self.bytes = rest;
        Ok(*head)
    }

    pub fn u16(&mut self) -> Result<u16, AsteropeError> {
        self.take().map(u16::from_le_bytes)
    }

    pub fn u32(&mut self) -> Result<u32, AsteropeError> {
        self.take().map(u32::from_le_bytes)
    }

    pub fn f32(&mut self) -> Result<f32, AsteropeError> {
        self.take().map(f32::from_le_bytes)
    }

    pub fn f64(&mut self) -> Result<f64, AsteropeError> {
        self.take().map(f64::from_le_bytes)
    }
}

/// CRC-32 of a header whose own check field, the four bytes at `field`, is
/// taken as zero. `None` when the header is shorter than `len`.
pub(crate) fn header_crc(bytes: &[u8], len: usize, field: usize) -> Option<u32> {
    let before = bytes.get(..field)?;
    let after = bytes.get(field + 4..len)?;
    let mut crc = 0xFFFF_FFFFu32;
    for byte in before.iter().chain([0u8; 4].iter()).chain(after.iter()) {
        crc = step(crc, *byte);
    }
    Some(!crc)
}

/// The stored header check: absent (zero, as files written before it
/// existed have it) or equal to the computed one.
pub(crate) fn header_intact(bytes: &[u8], len: usize, field: usize) -> bool {
    let stored = bytes
        .get(field..field + 4)
        .and_then(|b| <[u8; 4]>::try_from(b).ok())
        .map(u32::from_le_bytes);
    match stored {
        Some(0) => true,
        Some(value) => header_crc(bytes, len, field) == Some(value),
        None => false,
    }
}

/// The stored header check equal to the computed one. A file without a
/// check is refused.
pub(crate) fn header_sealed(bytes: &[u8], len: usize, field: usize) -> bool {
    let stored = bytes
        .get(field..field + 4)
        .and_then(|b| <[u8; 4]>::try_from(b).ok())
        .map(u32::from_le_bytes);
    matches!(stored, Some(value) if value != 0 && header_crc(bytes, len, field) == Some(value))
}

const fn table() -> [u32; 256] {
    let mut table = [0u32; 256];
    let mut byte = 0;
    while byte < 256 {
        let mut crc = byte as u32;
        let mut bit = 0;
        while bit < 8 {
            let mask = (crc & 1).wrapping_neg();
            crc = (crc >> 1) ^ (0xEDB8_8320 & mask);
            bit += 1;
        }
        // The loop bound keeps the index inside the table.
        #[allow(clippy::indexing_slicing)]
        {
            table[byte] = crc;
        }
        byte += 1;
    }
    table
}

static TABLE: [u32; 256] = table();

fn step(crc: u32, byte: u8) -> u32 {
    let entry = TABLE
        .get(((crc ^ u32::from(byte)) & 0xff) as usize)
        .copied()
        .unwrap_or(0);
    (crc >> 8) ^ entry
}

pub fn crc32(bytes: &[u8]) -> u32 {
    let mut crc = 0xFFFF_FFFFu32;
    for byte in bytes {
        crc = step(crc, *byte);
    }
    !crc
}

/// Outcome of looking over stored bytes for changes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ScrubStatus {
    /// More bytes remain; call again.
    Pending,
    /// Every byte was read and the check agrees.
    Clean,
    /// The bytes no longer give the check they were stored with.
    Corrupt,
}

/// A check of stored bytes against their CRC-32 that can be carried out a
/// piece at a time, between frames.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Scrub {
    crc: u32,
    done: usize,
}

impl Default for Scrub {
    fn default() -> Self {
        Scrub::new()
    }
}

impl Scrub {
    pub const fn new() -> Scrub {
        Scrub {
            crc: 0xFFFF_FFFF,
            done: 0,
        }
    }

    /// Takes more bytes into the running check.
    #[cfg(feature = "alloc")]
    pub(crate) fn fold(&mut self, bytes: &[u8]) {
        for byte in bytes {
            self.crc = step(self.crc, *byte);
        }
        self.done = self.done.saturating_add(bytes.len());
    }

    /// The check of the bytes taken so far.
    #[cfg(feature = "alloc")]
    pub(crate) fn value(&self) -> u32 {
        !self.crc
    }

    /// Bytes read since the pass began.
    pub fn done(&self) -> usize {
        self.done
    }

    /// Reads up to `budget` more bytes of `payload`. Once the last byte is
    /// read the result is compared with `expected` and the pass starts over.
    pub(crate) fn step(&mut self, payload: &[u8], expected: u32, budget: usize) -> ScrubStatus {
        let end = self.done.saturating_add(budget).min(payload.len());
        for byte in payload.get(self.done..end).unwrap_or(&[]) {
            self.crc = step(self.crc, *byte);
        }
        self.done = end;
        if self.done < payload.len() {
            return ScrubStatus::Pending;
        }
        let clean = !self.crc == expected;
        *self = Scrub::new();
        if clean {
            ScrubStatus::Clean
        } else {
            ScrubStatus::Corrupt
        }
    }
}

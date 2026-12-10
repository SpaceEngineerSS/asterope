//! Working memory for one frame.
//!
//! Every stage keeps its lists in a [`Store`]: a slice lent by the caller,
//! which is refused more than it holds, or, with the `alloc` feature, a
//! vector that grows. The code that fills them is the same in both cases,
//! so a frame solved in lent memory gives the bits a frame solved on the
//! heap gives.
//!
//! A flight build lends the memory once. [`ScratchLayout`] says how many
//! elements of each type a camera needs, the caller sets those aside as
//! [`ScratchParts`], and [`Scratch::from_parts`] divides them among the
//! stages. Nothing is requested from an allocator afterwards.

#[cfg(feature = "alloc")]
use alloc::vec::Vec;

use crate::attitude::Observation;
use crate::catalog::Star;
use crate::detect::{DetectConfig, Detection, Rejected, Run};
use crate::error::AsteropeError;
use crate::lis::StarMatch;
use crate::math::Vec3;

enum Inner<'a, T> {
    Lent {
        items: &'a mut [T],
        len: usize,
    },
    #[cfg(feature = "alloc")]
    Grown(Vec<T>),
}

/// A list of `T` in lent or growing memory.
pub struct Store<'a, T> {
    inner: Inner<'a, T>,
}

impl<T> Default for Store<'_, T> {
    fn default() -> Self {
        Store {
            inner: Inner::Lent {
                items: &mut [],
                len: 0,
            },
        }
    }
}

impl<'a, T: Copy> Store<'a, T> {
    /// A list that holds at most `items.len()` elements, in `items`.
    pub fn lent(items: &'a mut [T]) -> Store<'a, T> {
        Store {
            inner: Inner::Lent { items, len: 0 },
        }
    }

    /// A list that grows on the heap.
    #[cfg(feature = "alloc")]
    pub fn grown() -> Store<'a, T> {
        Store {
            inner: Inner::Grown(Vec::new()),
        }
    }

    pub fn as_slice(&self) -> &[T] {
        match &self.inner {
            Inner::Lent { items, len } => items.get(..*len).unwrap_or(&[]),
            #[cfg(feature = "alloc")]
            Inner::Grown(items) => items,
        }
    }

    pub fn as_mut_slice(&mut self) -> &mut [T] {
        match &mut self.inner {
            Inner::Lent { items, len } => items.get_mut(..*len).unwrap_or(&mut []),
            #[cfg(feature = "alloc")]
            Inner::Grown(items) => items,
        }
    }

    pub fn len(&self) -> usize {
        match &self.inner {
            Inner::Lent { len, .. } => *len,
            #[cfg(feature = "alloc")]
            Inner::Grown(items) => items.len(),
        }
    }

    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    pub fn clear(&mut self) {
        self.truncate(0);
    }

    pub fn truncate(&mut self, count: usize) {
        match &mut self.inner {
            Inner::Lent { len, .. } => *len = (*len).min(count),
            #[cfg(feature = "alloc")]
            Inner::Grown(items) => items.truncate(count),
        }
    }

    pub fn push(&mut self, item: T) -> Result<(), AsteropeError> {
        match &mut self.inner {
            Inner::Lent { items, len } => {
                let slot = items.get_mut(*len).ok_or(AsteropeError::OutOfScratch)?;
                *slot = item;
                *len += 1;
            }
            #[cfg(feature = "alloc")]
            Inner::Grown(items) => items.push(item),
        }
        Ok(())
    }

    /// Appends an item to a list that will never hold more than `most`. A
    /// growing list doubles, but not past `most`, so that the limit bounds
    /// the memory and not only the count.
    pub(crate) fn push_within(&mut self, item: T, most: usize) -> Result<(), AsteropeError> {
        #[cfg(feature = "alloc")]
        if let Inner::Grown(items) = &mut self.inner {
            if items.len() == items.capacity() {
                let room = most.saturating_sub(items.len()).max(1);
                items.reserve_exact(items.len().max(256).min(room));
            }
        }
        let _ = most;
        self.push(item)
    }

    /// Says that the list is about to hold `count` items, so that one that
    /// grows asks for its memory once.
    pub(crate) fn reserve(&mut self, count: usize) {
        #[cfg(feature = "alloc")]
        if let Inner::Grown(items) = &mut self.inner {
            items.reserve_exact(count.saturating_sub(items.len()));
        }
        let _ = count;
    }

    /// Makes the list `count` copies of `value`.
    pub(crate) fn fill(&mut self, count: usize, value: T) -> Result<(), AsteropeError> {
        match &mut self.inner {
            Inner::Lent { items, len } => {
                let slots = items.get_mut(..count).ok_or(AsteropeError::OutOfScratch)?;
                slots.fill(value);
                *len = count;
            }
            #[cfg(feature = "alloc")]
            Inner::Grown(items) => {
                items.clear();
                items.resize(count, value);
            }
        }
        Ok(())
    }

    /// Replaces the contents with a copy of `items`.
    pub(crate) fn copy_from(&mut self, items: &[T]) -> Result<(), AsteropeError> {
        self.clear();
        for item in items {
            self.push(*item)?;
        }
        Ok(())
    }

    /// Whether the list is full and can not grow.
    pub(crate) fn is_full(&self) -> bool {
        match &self.inner {
            Inner::Lent { items, len } => *len >= items.len(),
            #[cfg(feature = "alloc")]
            Inner::Grown(_) => false,
        }
    }
}

/// A catalog star inside the field being verified, resolved once.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct FieldStar {
    pub catalog_index: u32,
    pub hip: u32,
    pub dir: Vec3,
    pub mag: f64,
}

impl FieldStar {
    pub(crate) fn new(catalog_index: u32, star: &Star) -> FieldStar {
        FieldStar {
            catalog_index,
            hip: star.hip,
            dir: star.dir,
            mag: star.mag,
        }
    }
}

/// A detection, the field star nearest to it, and how well they align.
pub type Claim = (u32, u32, f64);

pub(crate) struct DetectScratch<'a> {
    pub mesh_level: Store<'a, f32>,
    pub mesh_sigma: Store<'a, f32>,
    pub mesh_work: Store<'a, f32>,
    pub knots_level: Store<'a, f32>,
    pub knots_sigma: Store<'a, f32>,
    pub column_t: Store<'a, f32>,
    pub column_lower: Store<'a, u32>,
    pub column_upper: Store<'a, u32>,
    pub spans: Store<'a, u32>,
    pub samples: Store<'a, u16>,
    pub runs: Store<'a, Run>,
    pub detections: Store<'a, Detection>,
    pub rejected: Store<'a, Rejected>,
}

pub(crate) struct SearchScratch<'a> {
    pub head: Store<'a, u32>,
    pub stamp: Store<'a, u32>,
    pub links: Store<'a, (u32, u32)>,
}

pub(crate) struct SolveScratch<'a> {
    pub field: Store<'a, FieldStar>,
    pub predicted: Store<'a, Vec3>,
    pub claims: Store<'a, Claim>,
    pub matched: Store<'a, (u32, u32)>,
    pub again: Store<'a, (u32, u32)>,
    pub observations: Store<'a, Observation>,
    /// Matches of the solution being built.
    pub matches: Store<'a, StarMatch>,
    /// Matches of a second attempt, kept only if it explains more.
    pub wider: Store<'a, StarMatch>,
}

pub(crate) struct FitScratch<'a> {
    pub given: Store<'a, f64>,
    pub squared: Store<'a, f64>,
    pub sorted: Store<'a, f64>,
    pub observations: Store<'a, Observation>,
}

pub(crate) struct FrameScratch<'a> {
    pub bodies: Store<'a, Vec3>,
    pub weights: Store<'a, f64>,
    /// Matches of a doubtful solution while a search gives a second opinion.
    pub kept: Store<'a, StarMatch>,
}

/// Working memory of every stage of one frame. After a frame is solved it
/// holds the detections and the matched stars of the result.
pub struct Scratch<'a> {
    pub(crate) detect: DetectScratch<'a>,
    pub(crate) search: SearchScratch<'a>,
    pub(crate) solve: SolveScratch<'a>,
    pub(crate) fit: FitScratch<'a>,
    pub(crate) frame: FrameScratch<'a>,
}

/// What bounds the working memory besides the camera.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Limits {
    /// Stars of the pattern index.
    pub index_stars: usize,
    /// Most catalog stars looked at around one candidate attitude: those
    /// within the frame diagonal and a margin of its boresight. The number
    /// of stars in the catalog always suffices.
    pub field_stars: usize,
    /// Most pair records one leg of a triangle can bring up, both ways:
    /// twice the pairs within one tolerance of an angle
    /// (`PairIndex::most_pairs_within`).
    pub links: usize,
    /// Rejected blobs kept for diagnosis; the rest are only counted.
    pub rejected: usize,
}

/// Elements of each type a [`Scratch`] needs.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ScratchLayout {
    pub f32s: usize,
    pub u16s: usize,
    pub u32s: usize,
    pub f64s: usize,
    pub vectors: usize,
    pub pairs: usize,
    pub claims: usize,
    pub runs: usize,
    pub detections: usize,
    pub rejected: usize,
    pub field: usize,
    pub observations: usize,
    pub matches: usize,
}

/// Counts behind a [`ScratchLayout`], one for each list.
#[derive(Clone, Copy, Debug)]
struct Counts {
    knots: usize,
    cols: usize,
    width: usize,
    samples: usize,
    runs: usize,
    detections: usize,
    rejected: usize,
    index_stars: usize,
    links: usize,
    field: usize,
}

impl Counts {
    fn new(width: u32, height: u32, detect: &DetectConfig, limits: &Limits) -> Counts {
        let (width, height) = (width as usize, height as usize);
        let cell = (detect.cell_size as usize).max(1);
        let cols = width.div_ceil(cell).max(1);
        let rows = height.div_ceil(cell).max(1);
        let stride = if cell >= 16 { 2 } else { 1 };
        let side = cell.div_ceil(stride);
        Counts {
            knots: cols.saturating_mul(rows),
            cols,
            width,
            samples: side.saturating_mul(side),
            runs: detect.max_runs.saturating_add(width / 2 + 1),
            detections: detect.max_detections,
            rejected: limits.rejected,
            index_stars: limits.index_stars,
            links: limits.links,
            field: limits.field_stars,
        }
    }

    fn layout(&self) -> ScratchLayout {
        let sum = |parts: &[usize]| parts.iter().fold(0usize, |a, b| a.saturating_add(*b));
        ScratchLayout {
            f32s: sum(&[3 * self.knots, 2 * self.cols, self.width]),
            u16s: self.samples,
            u32s: sum(&[2 * self.width, self.cols + 2, 2 * self.index_stars]),
            f64s: 4 * self.detections,
            vectors: sum(&[self.detections, self.field]),
            pairs: sum(&[self.links, 2 * self.detections]),
            claims: self.detections,
            runs: self.runs,
            detections: self.detections,
            rejected: self.rejected,
            field: self.field,
            observations: 2 * self.detections,
            matches: 3 * self.detections,
        }
    }
}

impl ScratchLayout {
    /// The memory one frame of a `width` by `height` camera needs with
    /// these detection settings and limits.
    pub fn new(width: u32, height: u32, detect: &DetectConfig, limits: &Limits) -> ScratchLayout {
        Counts::new(width, height, detect, limits).layout()
    }
}

/// Memory lent to a [`Scratch`], one slice for each element type, each at
/// least as long as the [`ScratchLayout`] says. The contents do not matter.
pub struct ScratchParts<'a> {
    pub f32s: &'a mut [f32],
    pub u16s: &'a mut [u16],
    pub u32s: &'a mut [u32],
    pub f64s: &'a mut [f64],
    pub vectors: &'a mut [Vec3],
    pub pairs: &'a mut [(u32, u32)],
    pub claims: &'a mut [Claim],
    pub runs: &'a mut [Run],
    pub detections: &'a mut [Detection],
    pub rejected: &'a mut [Rejected],
    pub field: &'a mut [FieldStar],
    pub observations: &'a mut [Observation],
    pub matches: &'a mut [StarMatch],
}

/// Cuts the first `count` elements off `pool` as a list.
fn take<'a, T: Copy>(pool: &mut &'a mut [T], count: usize) -> Result<Store<'a, T>, AsteropeError> {
    let whole = core::mem::take(pool);
    if whole.len() < count {
        return Err(AsteropeError::OutOfScratch);
    }
    let (head, rest) = whole.split_at_mut(count);
    *pool = rest;
    Ok(Store::lent(head))
}

impl<'a> Scratch<'a> {
    /// Working memory that grows on the heap as frames need it. Kept from
    /// one frame to the next, it stops asking for memory after the first few.
    #[cfg(feature = "alloc")]
    pub fn growing() -> Scratch<'a> {
        Scratch {
            detect: DetectScratch {
                mesh_level: Store::grown(),
                mesh_sigma: Store::grown(),
                mesh_work: Store::grown(),
                knots_level: Store::grown(),
                knots_sigma: Store::grown(),
                column_t: Store::grown(),
                column_lower: Store::grown(),
                column_upper: Store::grown(),
                spans: Store::grown(),
                samples: Store::grown(),
                runs: Store::grown(),
                detections: Store::grown(),
                rejected: Store::grown(),
            },
            search: SearchScratch {
                head: Store::grown(),
                stamp: Store::grown(),
                links: Store::grown(),
            },
            solve: SolveScratch {
                field: Store::grown(),
                predicted: Store::grown(),
                claims: Store::grown(),
                matched: Store::grown(),
                again: Store::grown(),
                observations: Store::grown(),
                matches: Store::grown(),
                wider: Store::grown(),
            },
            fit: FitScratch {
                given: Store::grown(),
                squared: Store::grown(),
                sorted: Store::grown(),
                observations: Store::grown(),
            },
            frame: FrameScratch {
                bodies: Store::grown(),
                weights: Store::grown(),
                kept: Store::grown(),
            },
        }
    }

    /// Divides lent memory among the stages. Fails with `OutOfScratch` when
    /// a slice is shorter than [`ScratchLayout::new`] gives for the same
    /// arguments.
    pub fn from_parts(
        parts: ScratchParts<'a>,
        width: u32,
        height: u32,
        detect: &DetectConfig,
        limits: &Limits,
    ) -> Result<Scratch<'a>, AsteropeError> {
        let n = Counts::new(width, height, detect, limits);
        let ScratchParts {
            mut f32s,
            mut u16s,
            mut u32s,
            mut f64s,
            mut vectors,
            mut pairs,
            mut claims,
            mut runs,
            mut detections,
            mut rejected,
            mut field,
            mut observations,
            mut matches,
        } = parts;
        Ok(Scratch {
            detect: DetectScratch {
                mesh_level: take(&mut f32s, n.knots)?,
                mesh_sigma: take(&mut f32s, n.knots)?,
                mesh_work: take(&mut f32s, n.knots)?,
                knots_level: take(&mut f32s, n.cols)?,
                knots_sigma: take(&mut f32s, n.cols)?,
                column_t: take(&mut f32s, n.width)?,
                column_lower: take(&mut u32s, n.width)?,
                column_upper: take(&mut u32s, n.width)?,
                spans: take(&mut u32s, n.cols + 2)?,
                samples: take(&mut u16s, n.samples)?,
                runs: take(&mut runs, n.runs)?,
                detections: take(&mut detections, n.detections)?,
                rejected: take(&mut rejected, n.rejected)?,
            },
            search: SearchScratch {
                head: take(&mut u32s, n.index_stars)?,
                stamp: take(&mut u32s, n.index_stars)?,
                links: take(&mut pairs, n.links)?,
            },
            solve: SolveScratch {
                field: take(&mut field, n.field)?,
                predicted: take(&mut vectors, n.field)?,
                claims: take(&mut claims, n.detections)?,
                matched: take(&mut pairs, n.detections)?,
                again: take(&mut pairs, n.detections)?,
                observations: take(&mut observations, n.detections)?,
                matches: take(&mut matches, n.detections)?,
                wider: take(&mut matches, n.detections)?,
            },
            fit: FitScratch {
                given: take(&mut f64s, n.detections)?,
                squared: take(&mut f64s, n.detections)?,
                sorted: take(&mut f64s, n.detections)?,
                observations: take(&mut observations, n.detections)?,
            },
            frame: FrameScratch {
                bodies: take(&mut vectors, n.detections)?,
                weights: take(&mut f64s, n.detections)?,
                kept: take(&mut matches, n.detections)?,
            },
        })
    }

    /// Star-like blobs of the latest frame, best pattern stars first.
    pub fn detections(&self) -> &[Detection] {
        self.detect.detections.as_slice()
    }

    /// Blobs of the latest frame that were turned away, as many as fit.
    pub fn rejected(&self) -> &[Rejected] {
        self.detect.rejected.as_slice()
    }

    /// Matched stars of the latest solution.
    pub fn matches(&self) -> &[StarMatch] {
        self.solve.matches.as_slice()
    }
}

/// The working memory of everything after detection.
pub(crate) struct Work<'s, 'a> {
    pub frame: &'s mut FrameScratch<'a>,
    pub search: &'s mut SearchScratch<'a>,
    pub solve: &'s mut SolveScratch<'a>,
    pub fit: &'s mut FitScratch<'a>,
}

impl<'a> Scratch<'a> {
    /// The detections of the latest frame beside the memory of the later
    /// stages, which read them while they write there.
    pub(crate) fn split(&mut self) -> (&[Detection], Work<'_, 'a>) {
        (
            self.detect.detections.as_slice(),
            Work {
                frame: &mut self.frame,
                search: &mut self.search,
                solve: &mut self.solve,
                fit: &mut self.fit,
            },
        )
    }
}

impl ScratchLayout {
    /// Bytes the lists take together, without padding between them.
    pub fn bytes(&self) -> usize {
        use core::mem::size_of;
        [
            self.f32s.saturating_mul(size_of::<f32>()),
            self.u16s.saturating_mul(size_of::<u16>()),
            self.u32s.saturating_mul(size_of::<u32>()),
            self.f64s.saturating_mul(size_of::<f64>()),
            self.vectors.saturating_mul(size_of::<Vec3>()),
            self.pairs.saturating_mul(size_of::<(u32, u32)>()),
            self.claims.saturating_mul(size_of::<Claim>()),
            self.runs.saturating_mul(size_of::<Run>()),
            self.detections.saturating_mul(size_of::<Detection>()),
            self.rejected.saturating_mul(size_of::<Rejected>()),
            self.field.saturating_mul(size_of::<FieldStar>()),
            self.observations.saturating_mul(size_of::<Observation>()),
            self.matches.saturating_mul(size_of::<StarMatch>()),
        ]
        .iter()
        .fold(0usize, |sum, part| sum.saturating_add(*part))
    }
}

/// The memory of a [`ScratchLayout`], allocated once, to lend to a
/// [`Scratch`] for as long as frames are solved.
#[cfg(feature = "alloc")]
pub struct ScratchMemory {
    f32s: Vec<f32>,
    u16s: Vec<u16>,
    u32s: Vec<u32>,
    f64s: Vec<f64>,
    vectors: Vec<Vec3>,
    pairs: Vec<(u32, u32)>,
    claims: Vec<Claim>,
    runs: Vec<Run>,
    detections: Vec<Detection>,
    rejected: Vec<Rejected>,
    field: Vec<FieldStar>,
    observations: Vec<Observation>,
    matches: Vec<StarMatch>,
}

#[cfg(feature = "alloc")]
impl ScratchMemory {
    pub fn new(layout: &ScratchLayout) -> ScratchMemory {
        let blank = Observation {
            body: Vec3::ZERO,
            reference: Vec3::ZERO,
            weight: 0.0,
        };
        ScratchMemory {
            f32s: alloc::vec![0.0; layout.f32s],
            u16s: alloc::vec![0; layout.u16s],
            u32s: alloc::vec![0; layout.u32s],
            f64s: alloc::vec![0.0; layout.f64s],
            vectors: alloc::vec![Vec3::ZERO; layout.vectors],
            pairs: alloc::vec![(0, 0); layout.pairs],
            claims: alloc::vec![(0, 0, 0.0); layout.claims],
            runs: alloc::vec![Run::default(); layout.runs],
            detections: alloc::vec![Detection::default(); layout.detections],
            rejected: alloc::vec![Rejected::default(); layout.rejected],
            field: alloc::vec![FieldStar::default(); layout.field],
            observations: alloc::vec![blank; layout.observations],
            matches: alloc::vec![StarMatch::default(); layout.matches],
        }
    }

    pub fn parts(&mut self) -> ScratchParts<'_> {
        ScratchParts {
            f32s: &mut self.f32s,
            u16s: &mut self.u16s,
            u32s: &mut self.u32s,
            f64s: &mut self.f64s,
            vectors: &mut self.vectors,
            pairs: &mut self.pairs,
            claims: &mut self.claims,
            runs: &mut self.runs,
            detections: &mut self.detections,
            rejected: &mut self.rejected,
            field: &mut self.field,
            observations: &mut self.observations,
            matches: &mut self.matches,
        }
    }
}

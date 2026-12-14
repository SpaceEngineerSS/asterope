//! The pattern table as a stored file: damage, a foreign catalog, lent
//! memory, and the recorded digest of what it solves.
//!
//! `cargo test --release -p asterope-core --test pattern_table -- --nocapture --test-threads=1`
//! prints the counts quoted in `docs/validation.md`. One thread, because
//! the allocations counted are those of the whole process.

use std::alloc::{GlobalAlloc, Layout, System};
use std::sync::atomic::{AtomicUsize, Ordering::Relaxed};
use std::sync::Mutex;

use asterope_core::attitude::{attitude_from_radec_roll, RaDecRoll};
use asterope_core::camera::Camera;
use asterope_core::catalog::Catalog;
use asterope_core::catalog::{Scrub, ScrubStatus};
use asterope_core::flight::StarTracker;
use asterope_core::index::{Index, PatternIndex};
use asterope_core::lis::{identify_with_in, LisConfig};
use asterope_core::math::{Quat, Vec3, DEG};
use asterope_core::pipeline::SolverConfig;
use asterope_core::rng::Rng;
use asterope_core::scratch::{Scratch, ScratchMemory};
use asterope_core::sim::{simulate, SensorModel};
use asterope_core::track::propagate;
use asterope_core::AsteropeError;

struct Counting;

static COUNT: AtomicUsize = AtomicUsize::new(0);
/// The tests take turns, so that one does not count another's allocations.
static TURN: Mutex<()> = Mutex::new(());

unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        COUNT.fetch_add(1, Relaxed);
        unsafe { System.alloc(layout) }
    }

    unsafe fn dealloc(&self, pointer: *mut u8, layout: Layout) {
        unsafe { System.dealloc(pointer, layout) };
    }
}

#[global_allocator]
static ALLOCATOR: Counting = Counting;

const CATALOG: &[u8] = include_bytes!("../../../data/flight-14deg.astc");
const SKY: &[u8] = asterope_catalog::HIP65;
const RECORDED: &str = include_str!("../../../data/parity/pattern.txt");

fn camera() -> Camera {
    Camera::from_fov(1024, 1024, 14.0 * DEG).unwrap()
}

fn table() -> PatternIndex<'static> {
    PatternIndex::for_camera(&Catalog::parse(CATALOG).unwrap(), &camera()).unwrap()
}

/// The two frames the emulated processor is given: Orion, turning slowly.
fn frames() -> Vec<Vec<u16>> {
    let sky = Catalog::parse(SKY).unwrap();
    let rate = Vec3::new(0.2 * DEG, -0.1 * DEG, 0.3 * DEG);
    let mut attitude = Quat::from_matrix(&attitude_from_radec_roll(RaDecRoll {
        ra: 83.8 * DEG,
        dec: -5.4 * DEG,
        roll: 12.0 * DEG,
    }))
    .unwrap();
    (0..2u64)
        .map(|frame| {
            let sensor = SensorModel {
                body_rate: rate,
                ..SensorModel::default()
            };
            let image = simulate(
                sky.stars(),
                &attitude.to_matrix(),
                &camera(),
                &sensor,
                40 + frame,
            )
            .unwrap();
            attitude = propagate(attitude, rate, 0.2);
            image.pixels
        })
        .collect()
}

fn fold(hash: &mut u64, value: u64) {
    for byte in value.to_le_bytes() {
        *hash ^= u64::from(byte);
        *hash = hash.wrapping_mul(0x0000_0100_0000_01B3);
    }
}

#[test]
fn frames_solve_in_lent_memory_to_the_recorded_digest() {
    let _turn = TURN.lock().unwrap();
    let table = table();
    let bytes = table.as_bytes().to_vec();
    println!(
        "table for the 14 degree flight catalog: {} stars, {} patterns, {} bytes",
        table.star_count(),
        table.pattern_count(),
        bytes.len()
    );
    assert_eq!(
        PatternIndex::for_camera(&Catalog::parse(CATALOG).unwrap(), &camera())
            .unwrap()
            .as_bytes(),
        bytes,
        "the same catalog and camera give the same table"
    );

    let mut heap = StarTracker::from_bytes(camera(), CATALOG, &bytes).unwrap();
    let before = COUNT.load(Relaxed);
    let lent = StarTracker::in_place(camera(), CATALOG, &bytes).unwrap();
    assert_eq!(COUNT.load(Relaxed), before, "opening in place allocated");
    heap.set_solver(*lent.solver());
    let limits = lent.limits();
    assert_eq!((limits.index_stars, limits.links), (0, 0));
    let layout = lent.scratch_layout(&limits);
    let mut memory = ScratchMemory::new(&layout);
    let camera = camera();
    let mut scratch = Scratch::from_parts(
        memory.parts(),
        camera.width,
        camera.height,
        &lent.solver().detect,
        &limits,
    )
    .unwrap();

    let mut hash = 0xCBF2_9CE4_8422_2325u64;
    for (number, pixels) in frames().iter().enumerate() {
        let expected = heap.solve(pixels).unwrap();
        let before = COUNT.load(Relaxed);
        let found = lent.solve_in(pixels, &mut scratch).unwrap();
        assert_eq!(COUNT.load(Relaxed), before, "frame {number} allocated");
        let q = found.attitude().expect("the frame is solved");
        let known = expected.attitude().unwrap();
        let bits = [q.x, q.y, q.z, q.w].map(f64::to_bits);
        assert_eq!(bits, [known.x, known.y, known.z, known.w].map(f64::to_bits));
        assert_eq!(
            scratch.matches(),
            expected.solution.unwrap().matches.as_slice()
        );
        for value in bits {
            fold(&mut hash, value);
        }
        fold(&mut hash, scratch.matches().len() as u64);
        println!("frame {number}: {} stars matched", scratch.matches().len());
    }
    let digest = format!("{hash:016x}");
    println!("pattern digest {digest}");
    assert_eq!(digest, RECORDED.trim());
}

#[test]
fn a_changed_bit_is_always_noticed() {
    let _turn = TURN.lock().unwrap();
    let mut bytes = table().as_bytes().to_vec();
    let mut rng = Rng::new(3);
    let header = (0..96 * 8).map(|bit| (bit / 8, 1u8 << (bit % 8)));
    let len = bytes.len() as u32;
    let anywhere: Vec<(usize, u8)> = (0..20_000)
        .map(|_| (rng.below(len) as usize, 1u8 << rng.below(8)))
        .collect();
    let mut noticed = 0;
    for (byte, mask) in header.chain(anywhere) {
        bytes[byte] ^= mask;
        assert!(
            PatternIndex::from_bytes(&bytes).is_err(),
            "byte {byte} mask {mask:#x}"
        );
        assert!(Index::from_bytes(&bytes).is_err());
        bytes[byte] ^= mask;
        noticed += 1;
    }
    println!("pattern table: {noticed} single-bit flips, all refused");
    assert!(PatternIndex::from_bytes(&bytes).is_ok());

    // A table opened whole and changed afterwards: the scrub finds it,
    // whole or in pieces.
    let clean = bytes.clone();
    let mut found = 0;
    for _ in 0..2_000 {
        let (byte, mask) = (96 + rng.below(len - 96) as usize, 1u8 << rng.below(8));
        let opened = PatternIndex::from_bytes(&clean).unwrap().into_owned();
        let mut struck = opened.as_bytes().to_vec();
        struck[byte] ^= mask;
        let Ok(damaged) = PatternIndex::from_bytes_unverified(&struck) else {
            found += 1;
            continue;
        };
        assert!(damaged.scrub().is_err());
        let mut state = Scrub::new();
        let status = loop {
            match damaged.scrub_step(&mut state, 4096) {
                ScrubStatus::Pending => {}
                status => break status,
            }
        };
        assert_eq!(status, ScrubStatus::Corrupt);
        found += 1;
    }
    println!("scrub: {found} of 2000 changed bits found");
    let opened = PatternIndex::from_bytes(&clean).unwrap();
    assert!(opened.scrub().is_ok());
}

#[test]
fn damaged_files_are_refused_without_a_panic() {
    let _turn = TURN.lock().unwrap();
    let whole = table().as_bytes().to_vec();
    let short = &whole[..96 + 16 * 40 + 8 * 64];
    let mut rng = Rng::new(5);
    let mut accepted = 0u32;
    let catalog = Catalog::parse(CATALOG).unwrap();
    let config = SolverConfig::default().lis_config(&camera(), &catalog, 0, 2000);
    let bodies: Vec<Vec3> = (0..12)
        .map(|_| {
            Vec3::new(rng.range(-0.1, 0.1), rng.range(-0.1, 0.1), 1.0)
                .normalized()
                .unwrap()
        })
        .collect();
    for case in 0..100_000 {
        let mut bytes = short.to_vec();
        match case % 4 {
            0 => {
                for _ in 0..1 + rng.below(6) {
                    let at = rng.below(bytes.len() as u32) as usize;
                    bytes[at] = rng.next_u64() as u8;
                }
            }
            1 => bytes.truncate(rng.below(bytes.len() as u32 + 1) as usize),
            2 => bytes.iter_mut().for_each(|b| *b = rng.next_u64() as u8),
            _ => {
                let at = 8 + 4 * rng.below(3) as usize;
                bytes[at..at + 4].copy_from_slice(&(rng.next_u64() as u32).to_le_bytes());
            }
        }
        accepted += u32::from(PatternIndex::from_bytes(&bytes).is_ok());
        // A table whose records were not checked is searched all the same.
        if let Ok(unchecked) = PatternIndex::from_bytes_unverified(&bytes) {
            let mut scratch = Scratch::growing();
            let _ = identify_with_in(&bodies, &unchecked, &catalog, &config, &mut scratch);
        }
    }
    println!("{accepted} of 100000 damaged tables were accepted");
    assert_eq!(accepted, 0);
}

#[test]
fn a_table_of_another_catalog_is_refused() {
    let _turn = TURN.lock().unwrap();
    let table = table();
    let other = Catalog::parse(SKY).unwrap();
    assert_eq!(
        StarTracker::new(camera(), other.clone(), table.clone()).err(),
        Some(AsteropeError::IndexCatalogMismatch)
    );
    assert_eq!(
        StarTracker::in_place(camera(), SKY, table.as_bytes()).err(),
        Some(AsteropeError::IndexCatalogMismatch)
    );
    let config: LisConfig = SolverConfig::default().lis_config(&camera(), &other, 0, 2000);
    let bodies = [Vec3::new(0.0, 0.0, 1.0); 6];
    let mut scratch = Scratch::growing();
    assert_eq!(
        identify_with_in(&bodies, &table, &other, &config, &mut scratch).err(),
        Some(AsteropeError::IndexCatalogMismatch)
    );
    // The catalog it was built from, moved to another epoch, is the same
    // catalog.
    let own = Catalog::parse(CATALOG).unwrap().at_epoch(2030.0);
    assert!(StarTracker::new(camera(), own, table).is_ok());
}

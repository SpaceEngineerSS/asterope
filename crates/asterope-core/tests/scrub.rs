//! Looking the stored tables over again finds every bit that has changed
//! since they were opened.

use asterope_core::camera::Camera;
use asterope_core::catalog::{Catalog, CatalogView, Scrub, ScrubStatus};
use asterope_core::flight::{StarTracker, TableScrub};
use asterope_core::index::PairIndex;
use asterope_core::math::DEG;
use asterope_core::rng::Rng;
use asterope_core::AsteropeError;

const CATALOG: &[u8] = include_bytes!("../../../data/flight-14deg.astc");
const INDEX: &[u8] = include_bytes!("../../../data/flight-14deg.asti");
const FLIPS: usize = 20_000;

fn flipped(bytes: &[u8], rng: &mut Rng) -> Vec<u8> {
    let mut copy = bytes.to_vec();
    let byte = rng.below(bytes.len() as u32) as usize;
    copy[byte] ^= 1 << rng.below(8);
    copy
}

/// Runs a check a piece at a time to its end.
fn in_steps(mut step: impl FnMut(&mut Scrub) -> ScrubStatus) -> (ScrubStatus, usize) {
    let mut state = Scrub::new();
    for steps in 1.. {
        let status = step(&mut state);
        if status != ScrubStatus::Pending {
            return (status, steps);
        }
    }
    unreachable!()
}

#[test]
fn every_flipped_bit_of_the_index_is_found() {
    let clean = PairIndex::from_bytes_strict(INDEX).unwrap();
    assert_eq!(clean.scrub(), Ok(()));
    let (status, steps) = in_steps(|state| clean.scrub_step(state, 4096));
    assert_eq!(status, ScrubStatus::Clean);
    assert_eq!(steps, (INDEX.len() - 80).div_ceil(4096));

    let mut rng = Rng::new(1);
    let (mut at_opening, mut by_scrub) = (0, 0);
    for _ in 0..FLIPS {
        let bytes = flipped(INDEX, &mut rng);
        // Opened without the pass over the records, as if the bit had
        // changed after the index was in use.
        match PairIndex::from_bytes_unverified(&bytes) {
            Err(_) => at_opening += 1,
            Ok(index) => {
                assert!(index.scrub().is_err());
                let (status, _) = in_steps(|state| index.scrub_step(state, 50_000));
                assert_eq!(status, ScrubStatus::Corrupt);
                by_scrub += 1;
            }
        }
    }
    println!("index: {at_opening} flips refused when opened, {by_scrub} found by the scrub");
    assert_eq!(at_opening + by_scrub, FLIPS);
    assert!(by_scrub > FLIPS * 9 / 10);
}

#[test]
fn every_flipped_bit_of_a_catalog_read_in_place_is_found() {
    let clean = CatalogView::parse_strict(CATALOG).unwrap();
    assert_eq!(clean.scrub(), Ok(()));
    let (status, _) = in_steps(|state| clean.scrub_step(state, 1000));
    assert_eq!(status, ScrubStatus::Clean);

    let mut rng = Rng::new(2);
    let (mut at_opening, mut by_scrub) = (0, 0);
    for _ in 0..FLIPS {
        let bytes = flipped(CATALOG, &mut rng);
        match CatalogView::parse_unverified(&bytes) {
            Err(_) => at_opening += 1,
            Ok(view) => {
                assert_eq!(view.scrub(), Err(AsteropeError::CatalogChecksumMismatch));
                let (status, _) = in_steps(|state| view.scrub_step(state, 30_000));
                assert_eq!(status, ScrubStatus::Corrupt);
                by_scrub += 1;
            }
        }
    }
    println!("catalog: {at_opening} flips refused when opened, {by_scrub} found by the scrub");
    assert_eq!(at_opening + by_scrub, FLIPS);
    assert!(by_scrub > FLIPS * 9 / 10);
}

#[test]
fn a_changed_bit_in_a_decoded_catalog_changes_its_seal() {
    let catalog = Catalog::parse(CATALOG).unwrap();
    let seal = catalog.seal();
    assert_eq!(Catalog::parse(CATALOG).unwrap().seal(), seal);
    let mut rng = Rng::new(3);
    for _ in 0..FLIPS / 10 {
        let mut stars = catalog.stars().to_vec();
        let star = &mut stars[rng.below(catalog.len() as u32) as usize];
        let bit = 1u64 << rng.below(64);
        match rng.below(5) {
            0 => star.dir.x = f64::from_bits(star.dir.x.to_bits() ^ bit),
            1 => star.dir.y = f64::from_bits(star.dir.y.to_bits() ^ bit),
            2 => star.dir.z = f64::from_bits(star.dir.z.to_bits() ^ bit),
            3 => star.mag = f64::from_bits(star.mag.to_bits() ^ bit),
            _ => star.hip ^= 1 << rng.below(32),
        }
        let changed = Catalog::from_stars(stars, catalog.epoch_year());
        assert_ne!(changed.seal(), seal);
    }
}

#[test]
fn a_tracker_looks_its_tables_over_whole_or_in_pieces() {
    let camera = Camera::from_fov(1024, 1024, 14.0 * DEG).unwrap();
    for mut tracker in [
        StarTracker::in_place(camera, CATALOG, INDEX).unwrap(),
        StarTracker::from_bytes(camera, CATALOG, INDEX).unwrap(),
    ] {
        assert_eq!(tracker.scrub(), Ok(()));
        tracker.set_velocity(asterope_core::math::Vec3::new(12.0, -25.0, 7.0));
        assert_eq!(tracker.scrub(), Ok(()));
        let mut state = TableScrub::default();
        let mut steps = 0;
        let outcome = loop {
            steps += 1;
            if let Some(outcome) = tracker.scrub_step(&mut state, 8192) {
                break outcome;
            }
        };
        assert_eq!(outcome, Ok(()));
        assert!(
            steps <= (INDEX.len() + CATALOG.len()) / 8192 + 4,
            "{steps} steps"
        );
        assert_eq!(state, TableScrub::default());
    }

    // A catalog that is not the one the index was built from is refused
    // in place as it is on the heap.
    let other = Catalog::parse(CATALOG).unwrap().brighter_than(3.0).encode();
    assert_eq!(
        StarTracker::in_place(camera, &other, INDEX).err(),
        Some(AsteropeError::IndexCatalogMismatch)
    );
}

//! The four-star pattern table on narrow fields.
//!
//! `cargo test --release -p asterope-core --test pattern_index -- --nocapture`
//! prints the tables quoted in `docs/validation.md`. `PATTERN_TRIALS` and
//! `PATTERN_TYCHO_TRIALS` set the number of attitudes (300 unless given).
//! `PATTERN_STARS` and `PATTERN_SPACING` build the table with another
//! number of stars from each circle and another distance between circles,
//! as a fraction of the field; `PATTERN_PAIRS=1` adds the pair index on
//! the same frames at 4 degrees.
//!
//! The Tycho-2 catalog is not kept in the repository. Without
//! `data/raw/tyc95.astc` its row reports that and nothing is measured.

use std::time::Instant;

use asterope_core::camera::Camera;
use asterope_core::catalog::Catalog;
use asterope_core::detect::{detect, DetectConfig, Frame};
use asterope_core::index::{Index, PairIndex, PatternConfig, PatternIndex};
use asterope_core::math::DEG;
use asterope_core::pipeline::{identify_detections, SolverConfig, MAX_PYRAMIDS_PER_FRAME};
use asterope_core::rng::Rng;
use asterope_core::sim::{simulate, SensorModel};
use asterope_core::validation::{attitude_error, clopper_pearson};

const HIPPARCOS: &[u8] = include_bytes!("../../../data/hip80.astc");
const TYCHO: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../../data/raw/tyc95.astc");

fn trials(name: &str) -> u32 {
    std::env::var(name)
        .ok()
        .and_then(|value| value.parse().ok())
        .unwrap_or(300)
}

struct Row {
    trials: u32,
    locks: u32,
    false_locks: u32,
    index: Index<'static>,
    build_ms: f64,
    /// Identification times, milliseconds, sorted.
    identify_ms: Vec<f64>,
    patterns_tested: u64,
}

fn setting(name: &str) -> Option<f64> {
    std::env::var(name)
        .ok()
        .and_then(|value| value.parse().ok())
}

fn run(catalog: &Catalog, fov_deg: f64, zero_point: f64, trials: u32, pairs: bool) -> Row {
    let camera = Camera::from_fov(1024, 1024, fov_deg * DEG).unwrap();
    let sensor = SensorModel {
        zero_point,
        ..SensorModel::default()
    };
    let solver = SolverConfig {
        detect: DetectConfig {
            max_detections: 150,
            ..DetectConfig::default()
        },
        ..SolverConfig::default()
    };
    let started = Instant::now();
    let index = if pairs {
        Index::Pairs(PairIndex::for_camera(catalog, &camera, 25.0, 4.0).unwrap())
    } else {
        let mut config = PatternConfig::for_camera(catalog, &camera).unwrap();
        if let Some(stars) = setting("PATTERN_STARS") {
            config.per_field = stars as u32;
        }
        if let Some(fraction) = setting("PATTERN_SPACING") {
            config.spacing = fraction * config.max_angle;
        }
        Index::Patterns(PatternIndex::build(catalog, &config).unwrap())
    };
    let build_ms = started.elapsed().as_secs_f64() * 1000.0;

    let (mut locks, mut false_locks, mut patterns_tested) = (0, 0, 0u64);
    let mut identify_ms = Vec::new();
    for trial in 0..trials {
        let mut rng = Rng::new(0x5eed ^ (u64::from(trial) << 20) ^ (fov_deg * 100.0) as u64);
        let truth = rng.unit_quat();
        let frame = simulate(
            catalog.stars(),
            &truth.to_matrix(),
            &camera,
            &sensor,
            rng.next_u64(),
        )
        .unwrap();
        let view = Frame::new(frame.width, frame.height, &frame.pixels).unwrap();
        let detected = detect(&view, &solver.detect).unwrap();
        let started = Instant::now();
        let found = identify_detections(
            &detected.detections,
            &camera,
            &index,
            catalog,
            &solver,
            0,
            MAX_PYRAMIDS_PER_FRAME,
        );
        identify_ms.push(started.elapsed().as_secs_f64() * 1000.0);
        patterns_tested += u64::from(found.triads_tested);
        if let Some(solution) = found.solution {
            let (_, _, total) = attitude_error(solution.q, truth);
            if total > 0.1 * DEG {
                false_locks += 1;
            } else {
                locks += 1;
            }
        }
    }
    identify_ms.sort_by(f64::total_cmp);
    Row {
        trials,
        locks,
        false_locks,
        index,
        build_ms,
        identify_ms,
        patterns_tested,
    }
}

fn print(name: &str, row: &Row) {
    let (low, high) = clopper_pearson(row.locks, row.trials);
    let at = |fraction: f64| {
        row.identify_ms[((row.identify_ms.len() - 1) as f64 * fraction).round() as usize]
    };
    println!(
        "| {name} | {} | {:.2} % [{:.2}, {:.2}] | {} | {} | {} | {:.2} MB | {:.3} / {:.3} / {:.3} ms | {:.0} | {:.1} s |",
        row.trials,
        100.0 * f64::from(row.locks) / f64::from(row.trials),
        100.0 * low,
        100.0 * high,
        row.false_locks,
        row.index.star_count(),
        match &row.index {
            Index::Pairs(index) => index.pair_count(),
            Index::Patterns(index) => index.pattern_count(),
        },
        row.index.as_bytes().len() as f64 / 1e6,
        at(0.5),
        at(0.95),
        at(1.0),
        row.patterns_tested as f64 / f64::from(row.trials),
        row.build_ms / 1000.0,
    );
}

fn header() {
    println!("| Catalog, field | Attitudes | Locks [95 %] | False locks | Index stars | Patterns or pairs | Index | Identification, median / 95 % / worst | Patterns looked up a frame | Built in |");
    println!("|---|---|---|---|---|---|---|---|---|---|");
}

#[test]
fn hipparcos_at_four_degrees() {
    let catalog = Catalog::parse(HIPPARCOS).unwrap();
    header();
    let row = run(&catalog, 4.0, 8.0e6, trials("PATTERN_TRIALS"), false);
    print("Hipparcos V 8, 4 deg", &row);
    if setting("PATTERN_PAIRS").is_some() {
        let pairs = run(&catalog, 4.0, 8.0e6, trials("PATTERN_TRIALS"), true);
        print("the same frames, pair index", &pairs);
        assert_eq!(pairs.false_locks, 0);
    }
    assert_eq!(row.false_locks, 0);
    assert!(100 * row.locks >= 97 * row.trials);
    assert!(row.index.as_bytes().len() < 8_000_000);
}

#[test]
fn tycho_at_two_degrees() {
    let Ok(bytes) = std::fs::read(TYCHO) else {
        println!("data/raw/tyc95.astc is not present; nothing measured");
        return;
    };
    let catalog = Catalog::parse(&bytes).unwrap();
    header();
    let row = run(&catalog, 2.0, 3.2e7, trials("PATTERN_TYCHO_TRIALS"), false);
    print("Tycho-2 V 9.5, 2 deg", &row);
    assert_eq!(row.false_locks, 0);
    assert!(100 * row.locks >= 97 * row.trials);
    assert!(row.index.as_bytes().len() < 15_000_000);
}

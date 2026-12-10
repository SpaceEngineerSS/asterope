//! A detector's own pattern, taken out before the stars are looked for:
//! with the dark frame subtracted and the bad pixels replaced, a frame
//! solves as the clean one does.
//!
//! `cargo test --release -p asterope-core --test preprocess -- --nocapture`
//! prints the numbers quoted in `docs/validation.md`.

use asterope_core::camera::Camera;
use asterope_core::catalog::Catalog;
use asterope_core::detect::Frame;
use asterope_core::index::PairIndex;
use asterope_core::math::{ARCSEC, DEG};
use asterope_core::pipeline::{solve_frame, SolverConfig};
use asterope_core::preprocess::Preprocess;
use asterope_core::rng::Rng;
use asterope_core::sim::{simulate, SensorModel};

const SKY: &[u8] = asterope_catalog::HIP65;
const SIZE: u32 = 1024;
const FRAMES: usize = 40;
/// Largest dark level of the pattern, counts: twenty times the read noise.
const DARK_SPAN: u32 = 300;
const BAD_PIXELS: usize = 3000;

#[test]
fn a_corrected_frame_solves_like_a_clean_one() {
    let sky = Catalog::parse(SKY).unwrap();
    let camera = Camera::from_fov(SIZE, SIZE, 14.0 * DEG).unwrap();
    let index = PairIndex::for_camera(&sky, &camera, 25.0, 4.0).unwrap();
    let solver = SolverConfig::default();
    let pixels = (SIZE * SIZE) as usize;

    let mut rng = Rng::new(2027);
    let dark: Vec<u16> = (0..pixels)
        .map(|_| rng.below(DARK_SPAN + 1) as u16)
        .collect();
    let mut bad: Vec<u32> = (0..BAD_PIXELS).map(|_| rng.below(pixels as u32)).collect();
    bad.sort_unstable();
    bad.dedup();
    let fix = Preprocess::new(SIZE, SIZE, Some(&dark), &bad).unwrap();

    let solve = |frame: &[u16]| {
        let frame = Frame::new(SIZE, SIZE, frame).unwrap();
        solve_frame(&frame, &camera, &index, &sky, &solver).unwrap()
    };
    let (mut clean_locks, mut raw_locks, mut fixed_locks) = (0, 0, 0);
    let (mut worst, mut hot_before, mut hot_after) = (0.0f64, 0u32, 0u32);
    let mut corrected = vec![0u16; pixels];
    for _ in 0..FRAMES {
        let attitude = rng.unit_quat();
        let clean = simulate(
            sky.stars(),
            &attitude.to_matrix(),
            &camera,
            &SensorModel::default(),
            rng.next_u64(),
        )
        .unwrap()
        .pixels;
        // What the detector delivers: the sky, its own pattern on top, and
        // pixels that are stuck high or dead.
        let mut raw: Vec<u16> = clean
            .iter()
            .zip(&dark)
            .map(|(p, d)| p.saturating_add(*d))
            .collect();
        for (place, position) in bad.iter().enumerate() {
            raw[*position as usize] = if place % 2 == 0 { 4095 } else { 0 };
        }

        fix.apply_into(&raw, &mut corrected).unwrap();
        let mut next_bad = bad.iter().peekable();
        for (position, (found, wanted)) in corrected.iter().zip(&clean).enumerate() {
            if next_bad.next_if_eq(&&(position as u32)).is_none() {
                assert_eq!(found, wanted, "pixel {position}");
            }
        }

        let reference = solve(&clean);
        let uncorrected = solve(&raw);
        let repaired = solve(&corrected);
        hot_before += uncorrected.detect.stats.hot_pixels;
        hot_after += repaired.detect.stats.hot_pixels;
        raw_locks += usize::from(uncorrected.lis.solution.is_some());
        let Some(wanted) = &reference.lis.solution else {
            continue;
        };
        clean_locks += 1;
        let Some(found) = &repaired.lis.solution else {
            continue;
        };
        fixed_locks += 1;
        worst = worst.max(found.q.angle_to(wanted.q) / ARCSEC);
        assert!(found.matches.len() + 3 >= wanted.matches.len());
    }
    println!(
        "{FRAMES} frames with a dark pattern of 0 to {DARK_SPAN} counts and {} bad pixels:",
        bad.len()
    );
    println!("| Frame | Solved | Hot pixels turned away per frame |");
    println!("|---|---|---|");
    println!("| clean | {clean_locks} | |");
    println!(
        "| as delivered | {raw_locks} | {:.0} |",
        f64::from(hot_before) / FRAMES as f64
    );
    println!(
        "| corrected | {fixed_locks} | {:.0} |",
        f64::from(hot_after) / FRAMES as f64
    );
    println!("largest difference between a corrected and a clean solution: {worst:.2} arcsec");
    assert!(clean_locks + 1 >= FRAMES);
    assert_eq!(fixed_locks, clean_locks);
    assert!(
        raw_locks < clean_locks / 2,
        "the pattern was meant to spoil the frames"
    );
    assert!(worst < 5.0, "{worst} arcsec");
}

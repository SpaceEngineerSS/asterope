//! The second radial coefficient is fitted where a lens has one and left
//! at zero where it has none.
//!
//! `cargo test --release -p asterope-core --test second_coefficient -- --nocapture`
//! prints the table quoted in `docs/validation.md`.

use asterope_core::calib::{solve_with_scale_search, widest_camera, ScaleSearch};
use asterope_core::camera::{Camera, Distortion};
use asterope_core::catalog::Catalog;
use asterope_core::detect::{detect, Frame};
use asterope_core::index::PairIndex;
use asterope_core::math::DEG;
use asterope_core::pipeline::SolverConfig;
use asterope_core::rng::Rng;
use asterope_core::sim::{simulate, SensorModel};

const SKY: &[u8] = asterope_catalog::HIP65;
const FRAMES: u64 = 40;

struct Outcome {
    solved: u64,
    with_k2: u64,
    k1: Vec<f64>,
    k2: Vec<f64>,
    rms: Vec<f64>,
}

fn median(values: &mut [f64]) -> f64 {
    if values.is_empty() {
        return f64::NAN;
    }
    values.sort_by(f64::total_cmp);
    values[values.len() / 2]
}

fn run(lens: Distortion, seed: u64) -> Outcome {
    let sky = Catalog::parse(SKY).unwrap();
    let truth = Camera::from_fov(1024, 1024, 40.0 * DEG)
        .unwrap()
        .with_distortion(lens);
    // The solver is told the field roughly and nothing of the lens.
    let guess = Camera::from_fov(1024, 1024, 40.5 * DEG).unwrap();
    let search = ScaleSearch {
        span: 0.06,
        refine: true,
    };
    let index = PairIndex::for_camera(&sky, &widest_camera(&guess, &search), 25.0, 4.0).unwrap();
    let config = SolverConfig {
        tolerance_px: 3.0,
        match_radius_px: 4.0,
        ..SolverConfig::default()
    };
    let mut rng = Rng::new(seed);
    let mut outcome = Outcome {
        solved: 0,
        with_k2: 0,
        k1: Vec::new(),
        k2: Vec::new(),
        rms: Vec::new(),
    };
    for frame in 0..FRAMES {
        let attitude = rng.unit_quat().to_matrix();
        let image = simulate(
            sky.stars(),
            &attitude,
            &truth,
            &SensorModel::default(),
            seed * 100 + frame,
        )
        .unwrap();
        let view = Frame::new(image.width, image.height, &image.pixels).unwrap();
        let detections = detect(&view, &config.detect).unwrap().detections;
        let solved = solve_with_scale_search(&detections, &guess, &index, &sky, &config, &search);
        let Some(solution) = solved.lis.solution else {
            continue;
        };
        outcome.solved += 1;
        let found = solved.camera.distortion;
        outcome.k1.push(found.k1);
        outcome.rms.push(solution.rms_arcsec);
        if found.k2 != 0.0 {
            outcome.with_k2 += 1;
            outcome.k2.push(found.k2);
        }
    }
    outcome
}

#[test]
fn a_second_coefficient_is_found_only_where_the_lens_has_one() {
    let plain = Distortion {
        k1: -0.12,
        ..Distortion::NONE
    };
    let curved = Distortion {
        k1: -0.12,
        k2: 0.10,
        ..Distortion::NONE
    };
    println!("| Lens | Frames solved | Given a second coefficient | k1, median | k2, median | Residual, median |");
    println!("|---|---|---|---|---|---|");
    let mut rows = Vec::new();
    for (name, lens) in [("k1 -0.12", plain), ("k1 -0.12, k2 +0.10", curved)] {
        let mut outcome = run(lens, 31);
        println!(
            "| {name} | {} of {FRAMES} | {} | {:+.4} | {:+.4} | {:.2}\" |",
            outcome.solved,
            outcome.with_k2,
            median(&mut outcome.k1),
            median(&mut outcome.k2),
            median(&mut outcome.rms)
        );
        rows.push(outcome);
    }
    let [plain, curved] = &mut rows[..] else {
        panic!()
    };
    assert!(plain.solved >= FRAMES * 9 / 10 && curved.solved >= FRAMES * 9 / 10);
    // A lens without the term is not given one.
    assert_eq!(plain.with_k2, 0);
    // A lens with it is, on most frames, and near its value.
    assert!(curved.with_k2 * 10 >= curved.solved * 7);
    assert!((median(&mut curved.k2) - 0.10).abs() < 0.03);
}

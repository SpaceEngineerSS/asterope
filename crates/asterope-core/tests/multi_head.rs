//! Two and three cameras at right angles on one body.
//!
//! `cargo test --release -p asterope-core --test multi_head -- --test-threads=1 --nocapture`
//! prints the tables quoted in `docs/validation.md`. `MULTI_HEAD_TRIALS`
//! sets the number of attitudes (1000).

use asterope_core::camera::Camera;
use asterope_core::catalog::{Catalog, Star};
use asterope_core::flight::StarTracker;
use asterope_core::math::{Mat3, Quat, Vec3, ARCSEC, DEG};
use asterope_core::multihead::{Head, HeadStatus, MultiFix, MultiHeadTracker};
use asterope_core::orbit::Exclusion;
use asterope_core::rng::Rng;
use asterope_core::scratch::{Scratch, ScratchMemory};
use asterope_core::sim::{simulate, SensorModel};
use asterope_core::track::{propagate, rate_between};

const SKY: &[u8] = asterope_catalog::HIP65;
const CATALOG: &[u8] = include_bytes!("../../../data/flight-14deg.astc");
const INDEX: &[u8] = include_bytes!("../../../data/flight-14deg.asti");

fn trials() -> u64 {
    std::env::var("MULTI_HEAD_TRIALS")
        .ok()
        .and_then(|text| text.parse().ok())
        .unwrap_or(1000)
}

fn late_by() -> f64 {
    std::env::var("MULTI_HEAD_LATE")
        .ok()
        .and_then(|text| text.parse().ok())
        .unwrap_or(0.04)
}

fn camera() -> Camera {
    Camera::from_fov(1024, 1024, 14.0 * DEG).unwrap()
}

/// Mountings whose boresights are the body's z, x and y axes.
fn mounts() -> [Quat; 3] {
    [
        Mat3::IDENTITY,
        Mat3::from_cols(Vec3::Y, Vec3::Z, Vec3::X),
        Mat3::from_cols(Vec3::Z, Vec3::X, Vec3::Y),
    ]
    .map(|m| Quat::from_matrix(&m).unwrap())
}

fn head(mount: Quat) -> Head<'static> {
    Head {
        tracker: StarTracker::in_place(camera(), CATALOG, INDEX).unwrap(),
        mount,
        exclusion: Exclusion {
            sun: 30.0 * DEG,
            earth_limb: 20.0 * DEG,
            moon: 10.0 * DEG,
        },
    }
}

/// The frame a head with mounting `mount` takes when the body has
/// attitude `body` (ICRS to body).
fn frame(stars: &[Star], body: Quat, mount: Quat, rate: Vec3, seed: u64) -> Vec<u16> {
    let attitude = mount.to_matrix().transpose().mul(&body.to_matrix());
    let sensor = SensorModel {
        body_rate: mount.to_matrix().transpose().mul_vec(rate),
        ..SensorModel::default()
    };
    simulate(stars, &attitude, &camera(), &sensor, seed)
        .unwrap()
        .pixels
}

/// Error rotation about the body axes, arcseconds.
fn error<const N: usize>(truth: Quat, fix: &MultiFix<N>) -> Option<Vec3> {
    fix.attitude
        .map(|q| rate_between(truth, q, 1.0).scale(1.0 / ARCSEC))
}

fn median(values: &mut [f64]) -> f64 {
    values.sort_by(f64::total_cmp);
    values[values.len() / 2]
}

struct Row {
    solved: u64,
    wrong: u64,
    medians: [f64; 3],
    /// Mean over the solved attitudes of the squared error weighed by the
    /// reported covariance; three when the covariance is honest.
    consistency: f64,
}

fn run<const N: usize>(seed: u64) -> Row {
    let sky = Catalog::parse(SKY).unwrap();
    let all = mounts();
    let mut multi = MultiHeadTracker::<N>::new(core::array::from_fn(|i| head(all[i]))).unwrap();
    let one = multi.head(0).unwrap();
    let limits = one.tracker.limits();
    let layout = one.tracker.scratch_layout(&limits);
    let detect = one.tracker.solver().detect;
    let mut memory = ScratchMemory::new(&layout);
    let mut scratch = Scratch::from_parts(memory.parts(), 1024, 1024, &detect, &limits).unwrap();

    let mut rng = Rng::new(seed);
    let mut errors: [Vec<f64>; 3] = Default::default();
    let (mut solved, mut wrong, mut weighed) = (0u64, 0u64, 0.0);
    for trial in 0..trials() {
        let truth = rng.unit_quat().canonical();
        multi.reset();
        for (index, mount) in all.iter().take(N).enumerate() {
            let pixels = frame(
                sky.stars(),
                truth,
                *mount,
                Vec3::ZERO,
                seed * 1_000_003 + trial * 8 + index as u64,
            );
            multi.observe_in(index, &pixels, 0.0, &mut scratch).unwrap();
        }
        let fix = multi.fuse(0.0);
        let Some(q) = fix.attitude else { continue };
        solved += 1;
        let off = rate_between(truth, q, 1.0);
        if off.norm() > 0.1 * DEG {
            wrong += 1;
            continue;
        }
        if let Some(inverse) = fix.covariance.inverse() {
            weighed += off.dot(inverse.mul_vec(off));
        }
        for (list, value) in errors.iter_mut().zip([off.x, off.y, off.z]) {
            list.push((value / ARCSEC).abs());
        }
    }
    let good = (solved - wrong).max(1) as f64;
    Row {
        solved,
        wrong,
        medians: errors.map(|mut list| median(&mut list)),
        consistency: weighed / good,
    }
}

#[test]
fn heads_at_right_angles_know_every_axis() {
    println!("| Heads | Solved | Over 0.1 deg off | Median error about x, y, z (\") | Weighed squared error |");
    println!("|---|---|---|---|---|");
    let rows = [run::<1>(11), run::<2>(12), run::<3>(13)];
    for (heads, row) in rows.iter().enumerate() {
        println!(
            "| {} | {} of {} | {} | {:.2}, {:.2}, {:.2} | {:.2} |",
            heads + 1,
            row.solved,
            trials(),
            row.wrong,
            row.medians[0],
            row.medians[1],
            row.medians[2],
            row.consistency
        );
    }
    for (index, row) in rows.iter().enumerate() {
        assert_eq!(row.wrong, 0);
        // One head has only its own frame to be solved from.
        let least = if index == 0 { 980 } else { 995 };
        assert!(row.solved * 1000 >= trials() * least);
    }
    // One head knows the turn about its boresight (the body's z) poorly.
    assert!(rows[0].medians[2] > 3.0 * rows[0].medians[0]);
    for row in &rows[1..] {
        for axis in row.medians {
            assert!(axis < 0.6, "median {axis} arcseconds");
        }
    }
}

/// A head that is blinded, a head that sees nothing, and a head whose
/// solution belongs to another attitude.
#[test]
fn a_head_that_fails_is_left_out() {
    let sky = Catalog::parse(SKY).unwrap();
    let all = mounts();
    let mut multi = MultiHeadTracker::<3>::new(all.map(head)).unwrap();
    let mut scratch = Scratch::growing();
    let count = trials().min(200);
    let mut rng = Rng::new(21);
    let (mut blinded, mut dark, mut foreign) = (Vec::new(), Vec::new(), Vec::new());
    let mut wrong = 0;
    let mut rejected = 0;
    for trial in 0..count {
        let truth = rng.unit_quat().canonical();
        let pixels: Vec<Vec<u16>> = (0..3)
            .map(|i| {
                frame(
                    sky.stars(),
                    truth,
                    all[i],
                    Vec3::ZERO,
                    5000 + trial * 8 + i as u64,
                )
            })
            .collect();
        let mut check = |fix: MultiFix<3>, list: &mut Vec<f64>| {
            if let Some(off) = error(truth, &fix) {
                if off.norm() > 360.0 {
                    wrong += 1;
                }
                list.push(off.norm());
            }
        };

        // Head 2 is blinded.
        multi.reset();
        multi.observe_in(0, &pixels[0], 0.0, &mut scratch).unwrap();
        multi.observe_in(1, &pixels[1], 0.0, &mut scratch).unwrap();
        multi.blind(2);
        let fix = multi.fuse(0.0);
        assert_eq!(fix.heads[2], HeadStatus::Blinded);
        check(fix, &mut blinded);

        // Head 1 looks at a dark frame.
        multi.reset();
        multi.observe_in(0, &pixels[0], 0.0, &mut scratch).unwrap();
        let empty = vec![100u16; 1024 * 1024];
        multi.observe_in(1, &empty, 0.0, &mut scratch).unwrap();
        multi.observe_in(2, &pixels[2], 0.0, &mut scratch).unwrap();
        let fix = multi.fuse(0.0);
        assert_eq!(fix.heads[1], HeadStatus::NoLock);
        check(fix, &mut dark);

        // Head 0 is given the frame of a body turned by two degrees: a
        // good solution of the wrong attitude.
        multi.reset();
        let turned = propagate(truth, Vec3::new(2.0 * DEG, 0.0, 0.0), 1.0);
        let other = frame(sky.stars(), turned, all[0], Vec3::ZERO, 9000 + trial);
        let first = multi.observe_in(0, &other, 0.0, &mut scratch).unwrap();
        multi.observe_in(1, &pixels[1], 0.0, &mut scratch).unwrap();
        multi.observe_in(2, &pixels[2], 0.0, &mut scratch).unwrap();
        let fix = multi.fuse(0.0);
        if first == HeadStatus::Used {
            assert_eq!(fix.heads[0], HeadStatus::Rejected);
            rejected += 1;
        }
        check(fix, &mut foreign);
    }
    println!("| Case | Attitudes | Median error (\") | Worst (\") |");
    println!("|---|---|---|---|");
    for (name, list) in [
        ("one of three blinded", &mut blinded),
        ("one of three without stars", &mut dark),
        ("one of three solving another attitude", &mut foreign),
    ] {
        let worst = list.iter().copied().fold(0.0, f64::max);
        println!(
            "| {name} | {} | {:.2} | {:.2} |",
            list.len(),
            median(list),
            worst
        );
        assert!(list.len() as u64 * 1000 >= count * 990);
        assert!(median(list) < 1.5);
    }
    println!("{rejected} foreign solutions rejected, {wrong} attitudes over 0.1 degrees off");
    assert_eq!(wrong, 0);
    assert!(rejected as u64 * 100 >= count * 95);
}

/// Two heads cannot tell which of them is wrong by themselves; once an
/// attitude is being followed, the prediction can.
#[test]
fn two_heads_side_with_the_prediction() {
    let sky = Catalog::parse(SKY).unwrap();
    let all = mounts();
    let mut multi = MultiHeadTracker::<2>::new([head(all[0]), head(all[1])]).unwrap();
    let mut scratch = Scratch::growing();
    let rate = Vec3::new(0.05 * DEG, -0.08 * DEG, 0.03 * DEG);
    let start = Quat::new(0.3, -0.2, 0.5, 0.78)
        .normalized()
        .unwrap()
        .canonical();
    let dt = 0.25;
    for step in 0..12u64 {
        let time = step as f64 * dt;
        let truth = propagate(start, rate, time);
        let first = frame(sky.stars(), truth, all[0], rate, 700 + step);
        multi.observe_in(0, &first, time, &mut scratch).unwrap();
        if step == 5 {
            // Head 1 loses its stars and finds a sky half a degree away.
            let seen = propagate(truth, Vec3::new(0.0, 0.5 * DEG, 0.0), 1.0);
            let second = frame(sky.stars(), seen, all[1], rate, 800 + step);
            multi.head_mut(1).unwrap().tracker.reset();
            multi.observe_in(1, &second, time, &mut scratch).unwrap();
        } else {
            // The second head exposes 40 milliseconds later.
            let late = propagate(truth, rate, late_by());
            let second = frame(sky.stars(), late, all[1], rate, 800 + step);
            multi
                .observe_in(1, &second, time + late_by(), &mut scratch)
                .unwrap();
        }
        let fix = multi.fuse(time);
        let off = error(truth, &fix).unwrap().norm();
        println!(
            "step {step}: {:?}, {off:.2} arcseconds off (sigma {:.2}, {} stars), rate off by {:.2} arcseconds per second",
            fix.heads,
            fix.sigma().norm() / ARCSEC,
            fix.stars,
            (fix.body_rate - rate).norm() / ARCSEC
        );
        if step == 5 {
            assert_eq!(fix.heads, [HeadStatus::Used, HeadStatus::Rejected]);
            assert!(off < 60.0);
        } else if step >= 4 {
            assert_eq!(fix.heads, [HeadStatus::Used, HeadStatus::Used]);
            assert!(off < 6.0, "{off}");
        }
    }
}

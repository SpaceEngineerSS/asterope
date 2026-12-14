//! Is the extended attitude filter as sure of itself as it should be?
//!
//! A filter is consistent when its errors are as large as its covariance
//! says. Over many runs with every random quantity drawn afresh, the
//! error weighed by the covariance (the normalized estimation error
//! squared, NEES) then averages the number of states, and the residual of
//! a star fix weighed by its predicted covariance (NIS) averages three.
//! Both follow chi-square distributions, which gives the interval the
//! averages of a consistent filter fall in 95 times out of 100.
//!
//! `cargo test --release -p asterope-core --test filter_consistency -- --test-threads=1 --nocapture`
//! prints the table quoted in `docs/validation.md`.

use asterope_core::filter::GyroNoise;
use asterope_core::filterx::{AttitudeFilterX, FilterNoise, FilterStart, STATES};
use asterope_core::math::{Mat3, Vec3, ARCSEC, DEG, TAU};
use asterope_core::rng::Rng;
use asterope_core::track::{rate_between, rotation_increment};
use nalgebra::{DMatrix, DVector};

const RUNS: u64 = 200;
const GYRO_STEP: f64 = 0.1;
const SUBSTEPS: usize = 10;
const SECONDS: f64 = 300.0;
const GATE: f64 = 1.0e12;
/// The fixes of this many last seconds of each run go into the NIS.
const NIS_SECONDS: f64 = 20.0;

const NOISE: FilterNoise = FilterNoise {
    gyro: GyroNoise {
        // 0.01 degrees per root hour and a bias that wanders by about
        // 0.1 degrees per hour in an hour.
        angle_random_walk: 2.9e-6,
        rate_random_walk: 8.0e-9,
    },
    // 50 parts per million in an hour.
    scale_walk: 8.3e-7,
    // 20 arcseconds in an hour.
    mounting_walk: 1.6e-6,
};

#[derive(Clone, Copy)]
struct Case {
    name: &'static str,
    heads: usize,
    scale: bool,
    mounting: bool,
    /// Peak body rate of the slews, rad/s.
    rate: f64,
}

fn normal3(rng: &mut Rng, sigma: f64) -> Vec3 {
    Vec3::new(rng.normal(), rng.normal(), rng.normal()).scale(sigma)
}

/// Boresights of the heads in the body axes; the second is tilted so that
/// its covariance has terms off the diagonal.
fn boresight(head: usize) -> Vec3 {
    [
        Vec3::Z,
        Vec3::new(1.0, 1.0, 0.0),
        Vec3::new(0.0, 1.0, -0.3),
        Vec3::new(-1.0, 0.2, 0.4),
    ][head]
        .normalized()
        .unwrap()
}

/// A head knows the turn about its boresight ten times worse than the
/// boresight's direction: covariance and a square root of it.
fn fix_covariance(head: usize) -> (Mat3, Mat3) {
    let across = 0.5 * ARCSEC;
    let about = 5.0 * ARCSEC;
    let axis = boresight(head);
    let along = Mat3::outer(axis, axis);
    let rest = Mat3::IDENTITY.add(&along.scale(-1.0));
    (
        rest.scale(across * across).add(&along.scale(about * about)),
        rest.scale(across).add(&along.scale(about)),
    )
}

struct Outcome {
    nees: f64,
    nis: Vec<f64>,
    filter: AttitudeFilterX,
}

fn states(case: &Case) -> Vec<usize> {
    let mut active: Vec<usize> = (0..6).collect();
    if case.scale {
        active.extend(6..9);
    }
    if case.mounting {
        active.extend(9..9 + 3 * (case.heads - 1));
    }
    active
}

fn run(case: &Case, seed: u64) -> Outcome {
    let mut rng = Rng::new(seed);
    let start = FilterStart {
        attitude_sigma: 30.0 * ARCSEC,
        bias_sigma: 1.0 * DEG / 3600.0,
        scale_sigma: case.scale.then_some(1.0e-3),
        mounting_sigma: case.mounting.then_some(60.0 * ARCSEC),
        heads: case.heads,
    };
    let guess = rng.unit_quat();
    let mut filter = AttitudeFilterX::new(guess, &start, NOISE).unwrap();

    // The truth, drawn from what the filter is told it starts from.
    let mut attitude = rotation_increment(normal3(&mut rng, start.attitude_sigma)) * guess;
    let mut bias = normal3(&mut rng, start.bias_sigma);
    let mut scale = if case.scale {
        normal3(&mut rng, 1.0e-3)
    } else {
        Vec3::ZERO
    };
    let mut mounting = [Vec3::ZERO; 3];
    if case.mounting {
        for offset in mounting.iter_mut().take(case.heads - 1) {
            *offset = normal3(&mut rng, 60.0 * ARCSEC);
        }
    }
    let phase = [
        rng.uniform() * TAU,
        rng.uniform() * TAU,
        rng.uniform() * TAU,
    ];

    let steps = (SECONDS / GYRO_STEP).round() as usize;
    let per_fix = (1.0 / GYRO_STEP).round() as usize;
    let small = GYRO_STEP / SUBSTEPS as f64;
    let mut nis = Vec::new();
    for step in 0..steps {
        let t = step as f64 * GYRO_STEP;
        let rate = Vec3::new(
            (TAU * t / 40.0 + phase[0]).sin(),
            (TAU * t / 55.0 + phase[1]).cos(),
            (TAU * t / 70.0 + phase[2]).sin(),
        )
        .scale(case.rate);

        // The gyro reports the mean over its step of what it feels.
        let mut felt = Vec3::ZERO;
        for _ in 0..SUBSTEPS {
            bias = bias + normal3(&mut rng, NOISE.gyro.rate_random_walk * small.sqrt());
            if case.scale {
                scale = scale + normal3(&mut rng, NOISE.scale_walk * small.sqrt());
            }
            let scaled = Vec3::new(
                rate.x * (1.0 + scale.x),
                rate.y * (1.0 + scale.y),
                rate.z * (1.0 + scale.z),
            );
            felt = felt + (scaled + bias).scale(1.0 / SUBSTEPS as f64);
        }
        let reading = felt + normal3(&mut rng, NOISE.gyro.angle_random_walk / GYRO_STEP.sqrt());
        attitude = (rotation_increment(rate.scale(GYRO_STEP)) * attitude)
            .normalized()
            .unwrap();
        if case.mounting {
            for offset in mounting.iter_mut().take(case.heads - 1) {
                *offset = *offset + normal3(&mut rng, NOISE.mounting_walk * GYRO_STEP.sqrt());
            }
        }
        filter.propagate(reading, GYRO_STEP);

        if (step + 1) % per_fix == 0 {
            for head in 0..case.heads {
                let (covariance, root) = fix_covariance(head);
                let error = root.mul_vec(normal3(&mut rng, 1.0));
                let offset = if head > 0 {
                    mounting[head - 1]
                } else {
                    Vec3::ZERO
                };
                let measured = rotation_increment(error) * rotation_increment(offset) * attitude;
                let innovation = filter.update(head, measured, &covariance, GATE).unwrap();
                // The residuals of a consistent filter are independent
                // from fix to fix, so the later ones are all counted.
                if t >= SECONDS - NIS_SECONDS {
                    nis.push(innovation.normalized_squared);
                }
            }
        }
    }

    let mut error = [0.0; STATES];
    let rotation = rate_between(filter.attitude(), attitude, 1.0);
    let parts = [
        rotation,
        bias - filter.bias(),
        scale - filter.scale(),
        mounting[0] - filter.mounting(1),
        mounting[1] - filter.mounting(2),
        mounting[2] - filter.mounting(3),
    ];
    for (slot, part) in error.chunks_mut(3).zip(parts) {
        slot.copy_from_slice(&[part.x, part.y, part.z]);
    }
    let active = states(case);
    let p = DMatrix::from_fn(active.len(), active.len(), |i, j| {
        filter.covariance()[active[i]][active[j]]
    });
    let e = DVector::from_fn(active.len(), |i, _| error[active[i]]);
    let nees = (e.transpose() * p.try_inverse().unwrap() * &e)[(0, 0)];
    Outcome { nees, nis, filter }
}

/// The interval the mean of `count` chi-square values of `degrees`
/// degrees of freedom falls in 95 times out of 100.
fn interval(degrees: f64, count: f64) -> (f64, f64) {
    let half = 1.96 * (2.0 * degrees / count).sqrt();
    (degrees - half, degrees + half)
}

#[test]
fn errors_are_as_large_as_the_covariance_says() {
    let cases = [
        Case {
            name: "one head",
            heads: 1,
            scale: false,
            mounting: false,
            rate: 0.2 * DEG,
        },
        Case {
            name: "one head, scale factors, slews of 1 deg/s",
            heads: 1,
            scale: true,
            mounting: false,
            rate: 1.0 * DEG,
        },
        Case {
            name: "three heads, mountings drifting",
            heads: 3,
            scale: false,
            mounting: true,
            rate: 0.2 * DEG,
        },
        Case {
            name: "three heads, mountings, scale factors, slews",
            heads: 3,
            scale: true,
            mounting: true,
            rate: 1.0 * DEG,
        },
    ];
    println!("| Case | States | Mean NEES | 95 % interval | Mean NIS | 95 % interval |");
    println!("|---|---|---|---|---|---|");
    let mut failures = Vec::new();
    for (index, case) in cases.iter().enumerate() {
        let (mut nees, mut nis, mut fixes) = (0.0, 0.0, 0.0);
        for run_index in 0..RUNS {
            let outcome = run(case, 1000 * (index as u64 + 1) + run_index);
            nees += outcome.nees;
            nis += outcome.nis.iter().sum::<f64>();
            fixes += outcome.nis.len() as f64;
        }
        let degrees = states(case).len() as f64;
        let (mean_nees, mean_nis) = (nees / RUNS as f64, nis / fixes);
        let (low, high) = interval(degrees, RUNS as f64);
        let (nis_low, nis_high) = interval(3.0, fixes);
        println!(
            "| {} | {degrees:.0} | {mean_nees:.2} | {low:.2} to {high:.2} | {mean_nis:.2} | {nis_low:.2} to {nis_high:.2} |",
            case.name
        );
        if !(low..=high).contains(&mean_nees) || !(nis_low..=nis_high).contains(&mean_nis) {
            failures.push(case.name);
        }
    }
    assert!(failures.is_empty(), "outside the interval: {failures:?}");
}

/// What cannot be seen must not be claimed: a scale factor of a body
/// that does not turn, and the mounting of a head that never reports.
#[test]
fn what_is_not_observed_is_not_learned() {
    let still = Case {
        name: "",
        heads: 3,
        scale: true,
        mounting: true,
        rate: 0.0,
    };
    let mut rng = Rng::new(77);
    let start = FilterStart {
        attitude_sigma: 30.0 * ARCSEC,
        bias_sigma: 1.0 * DEG / 3600.0,
        scale_sigma: Some(1.0e-3),
        mounting_sigma: Some(60.0 * ARCSEC),
        heads: 3,
    };
    let attitude = rng.unit_quat();
    let mut filter = AttitudeFilterX::new(attitude, &start, NOISE).unwrap();
    for step in 0..3000 {
        filter.propagate(Vec3::ZERO, GYRO_STEP);
        if step % 10 == 9 {
            // Heads 0 and 1 report; head 2 never does.
            for head in 0..2 {
                let (covariance, root) = fix_covariance(head);
                let measured = rotation_increment(root.mul_vec(normal3(&mut rng, 1.0))) * attitude;
                filter.update(head, measured, &covariance, GATE).unwrap();
            }
        }
    }
    let scale = filter.scale_sigma();
    let silent = filter.mounting_sigma(2);
    let heard = filter.mounting_sigma(1);
    println!(
        "at rest: scale sigma {:.3e} (from 1.000e-3), silent head {:.1}\" and reporting head {:.1}\" (from 60\")",
        scale.x,
        silent.x / ARCSEC,
        heard.x / ARCSEC
    );
    for value in [scale.x, scale.y, scale.z] {
        assert!(value >= 1.0e-3);
    }
    for value in [silent.x, silent.y, silent.z] {
        assert!(value >= 60.0 * ARCSEC);
    }
    assert!(heard.x < 10.0 * ARCSEC);
    // The gyro's rate less the estimated bias is not exactly zero, so the
    // scale factors move by what that pretends to show: far within sigma.
    assert!(filter.scale().norm() < 1.0e-5);
    assert_eq!(filter.mounting(2), Vec3::ZERO);

    // The same body slewing: now the scale factors show.
    let turning = Case {
        rate: 1.0 * DEG,
        ..still
    };
    let learned = run(&turning, 5).filter.scale_sigma();
    println!(
        "slewing at 1 deg/s for {SECONDS} s: scale sigma {:.3e}",
        learned.x
    );
    assert!(learned.x < 0.3e-3 && learned.y < 0.3e-3 && learned.z < 0.3e-3);
}

/// With nothing extra asked for, the filter is the six-state one.
#[test]
fn without_extras_it_agrees_with_the_six_state_filter() {
    use asterope_core::filter::AttitudeFilter;
    let mut rng = Rng::new(3);
    let q = rng.unit_quat();
    let start = FilterStart {
        attitude_sigma: 30.0 * ARCSEC,
        bias_sigma: 1.0e-5,
        scale_sigma: None,
        mounting_sigma: None,
        heads: 1,
    };
    let mut wide = AttitudeFilterX::new(q, &start, NOISE).unwrap();
    let mut narrow = AttitudeFilter::new(q, 30.0 * ARCSEC, 1.0e-5, NOISE.gyro);
    let mut truth = q;
    let (covariance, root) = fix_covariance(1);
    for step in 0..600 {
        let rate = Vec3::new(0.3, -0.2, 0.5).scale(DEG);
        truth = (rotation_increment(rate.scale(GYRO_STEP)) * truth)
            .normalized()
            .unwrap();
        let reading = rate + normal3(&mut rng, 1.0e-5);
        wide.propagate(reading, GYRO_STEP);
        narrow.propagate(reading, GYRO_STEP);
        if step % 10 == 9 {
            let measured = rotation_increment(root.mul_vec(normal3(&mut rng, 1.0))) * truth;
            wide.update(0, measured, &covariance, GATE).unwrap();
            narrow.update(measured, &covariance, GATE).unwrap();
        }
    }
    let apart = wide.attitude().angle_to(narrow.attitude()) / ARCSEC;
    let bias = (wide.bias() - narrow.bias()).norm();
    let sigma = (wide.attitude_sigma() - narrow.attitude_sigma()).norm() / ARCSEC;
    println!("six-state filter: attitudes {apart:.2e}\" apart, biases {bias:.2e} rad/s, sigmas {sigma:.2e}\"");
    assert!(apart < 1.0e-6 && bias < 1.0e-12 && sigma < 1.0e-9);
}

//! The digests of `asterope_core::parity` against the recorded values,
//! and a look inside the fused one: both heads must have been used, or
//! the digest would be that of a failure.

use asterope_core::attitude::{attitude_from_radec_roll, RaDecRoll};
use asterope_core::camera::Camera;
use asterope_core::catalog::Catalog;
use asterope_core::flight::StarTracker;
use asterope_core::index::PatternIndex;
use asterope_core::math::{Quat, Vec3, ARCSEC, DEG};
use asterope_core::multihead::{Head, HeadStatus, MultiHeadTracker};
use asterope_core::orbit::Exclusion;
use asterope_core::parity::{fusion_digest, sgp4_digest};
use asterope_core::scratch::Scratch;
use asterope_core::sim::{simulate, SensorModel};
use asterope_core::track::{propagate, rate_between, rotation_increment};

const SKY: &[u8] = asterope_catalog::HIP65;
const CATALOG: &[u8] = include_bytes!("../../../data/flight-14deg.astc");

#[test]
fn the_orbit_digest_is_the_recorded_one() {
    let digest = format!("{:016x}", sgp4_digest().unwrap());
    assert_eq!(digest, include_str!("../../../data/parity/sgp4.txt").trim());
}

#[test]
fn the_fusion_digest_is_the_recorded_one_and_of_two_heads() {
    let sky = Catalog::parse(SKY).unwrap();
    let camera = Camera::from_fov(1024, 1024, 14.0 * DEG).unwrap();
    let table = PatternIndex::for_camera(&Catalog::parse(CATALOG).unwrap(), &camera).unwrap();
    let rate = Vec3::new(0.2 * DEG, -0.1 * DEG, 0.3 * DEG);
    let start = Quat::from_matrix(&attitude_from_radec_roll(RaDecRoll {
        ra: 83.8 * DEG,
        dec: -5.4 * DEG,
        roll: 12.0 * DEG,
    }))
    .unwrap();
    let frames: Vec<Vec<u16>> = (0..2u64)
        .map(|frame| {
            let attitude = propagate(start, rate, 0.2 * frame as f64);
            let sensor = SensorModel {
                body_rate: rate,
                ..SensorModel::default()
            };
            simulate(
                sky.stars(),
                &attitude.to_matrix(),
                &camera,
                &sensor,
                40 + frame,
            )
            .unwrap()
            .pixels
        })
        .collect();

    let mut scratch = Scratch::growing();
    let digest = fusion_digest(
        camera,
        CATALOG,
        table.as_bytes(),
        [&frames[0], &frames[1]],
        rate,
        0.2,
        &mut scratch,
    )
    .unwrap();
    assert_eq!(
        format!("{digest:016x}"),
        include_str!("../../../data/parity/multihead.txt").trim()
    );

    // The same two heads by hand.
    let exclusion = Exclusion {
        sun: 30.0 * DEG,
        earth_limb: 20.0 * DEG,
        moon: 10.0 * DEG,
    };
    let head = |mount: Quat| Head {
        tracker: StarTracker::in_place(camera, CATALOG, table.as_bytes()).unwrap(),
        mount,
        exclusion,
    };
    let turn = rotation_increment(rate.scale(0.2));
    let mut multi =
        MultiHeadTracker::<2>::new([head(Quat::IDENTITY), head(turn.conjugate())]).unwrap();
    multi.observe_in(0, &frames[0], 0.0, &mut scratch).unwrap();
    multi.observe_in(1, &frames[1], 0.0, &mut scratch).unwrap();
    let fix = multi.fuse(0.0);
    assert_eq!(fix.heads, [HeadStatus::Used, HeadStatus::Used]);
    let off = rate_between(start, fix.attitude.unwrap(), 1.0).norm() / ARCSEC;
    println!(
        "{} stars of two heads, {off:.2} arcseconds from the truth",
        fix.stars
    );
    assert!(off < 5.0);
    assert!(multi.head_fix(0).is_some() && multi.head_fix(1).is_some());
}

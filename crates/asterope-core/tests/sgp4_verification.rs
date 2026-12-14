//! The SGP4 model against the positions published with Vallado, Crawford,
//! Hujsak & Kelso, "Revisiting Spacetrack Report #3" (AIAA 2006-6753).
//!
//! The rows of one object are quoted below and are always compared. The
//! whole set is not kept in the repository:
//! `node scripts/fetch-sgp4-verification.mjs` puts it under
//! `data/raw/sgp4`, and then
//! `cargo test --release -p asterope-core --test sgp4_verification -- --nocapture`
//! compares every near-Earth object in it and prints the largest
//! difference. Without the files that part reports so and passes.
//!
//! The comparison is made in the frame the model answers in (TEME). The
//! rotation to J2000 is tested on its own.

use asterope_core::math::Vec3;
use asterope_core::rng::Rng;
use asterope_core::sgp4::{teme_to_j2000, Sgp4};
use asterope_core::tle::Tle;
use asterope_core::AsteropeError;

const ELEMENTS: &str = concat!(
    env!("CARGO_MANIFEST_DIR"),
    "/../../data/raw/sgp4/sgp4/cpp/testsgp4/SGP4-VER.TLE"
);
const POSITIONS: &str = concat!(
    env!("CARGO_MANIFEST_DIR"),
    "/../../data/raw/sgp4/sgp4/for/tforverf.out"
);

const LINE1: &str = "1 00005U 58002B   00179.78495062  .00000023  00000-0  28098-4 0  4753";
const LINE2: &str = "2 00005  34.2682 348.7242 1859667 331.7664  19.3264 10.82419157413667";

/// Minutes from the epoch, position (km) and velocity (km/s) of object 5.
const PUBLISHED: [[f64; 7]; 5] = [
    [
        0.0,
        7022.46529266,
        -1400.08296755,
        0.03995155,
        1.893841015,
        6.405893759,
        4.534807250,
    ],
    [
        360.0,
        -7154.03120202,
        -3783.17682504,
        -3536.19412294,
        4.741887409,
        -4.151817765,
        -2.093935425,
    ],
    [
        720.0,
        -7134.59340119,
        6531.68641334,
        3260.27186483,
        -4.113793027,
        -2.911922039,
        -2.557327851,
    ],
    [
        1080.0,
        5568.53901181,
        4492.06992591,
        3863.87641983,
        -4.209106476,
        5.159719888,
        2.744852980,
    ],
    [
        1440.0,
        -938.55923943,
        -6268.18748831,
        -4294.02924751,
        7.536105209,
        -0.427127707,
        0.989878080,
    ],
];

/// One metre, in kilometres.
const METRE: f64 = 1.0e-3;

#[test]
fn the_quoted_object_is_reproduced_within_a_metre() {
    let model = Sgp4::new(&Tle::parse(LINE1, LINE2).unwrap()).unwrap();
    for [minutes, x, y, z, vx, vy, vz] in PUBLISHED {
        let state = model.propagate(minutes).unwrap();
        let position = (state.position - Vec3::new(x, y, z)).norm();
        let velocity = (state.velocity - Vec3::new(vx, vy, vz)).norm();
        println!(
            "t {minutes:6.0} min: position off by {:.3e} m, velocity by {:.3e} m/s",
            position * 1.0e3,
            velocity * 1.0e3
        );
        assert!(position < METRE);
        assert!(velocity < 1.0e-6);
    }
}

#[test]
fn the_published_set_is_reproduced_within_a_metre() {
    let (Ok(elements), Ok(positions)) = (
        std::fs::read_to_string(ELEMENTS),
        std::fs::read_to_string(POSITIONS),
    ) else {
        println!(
            "data/raw/sgp4 is not present: the published set was not compared \
             (node scripts/fetch-sgp4-verification.mjs)"
        );
        return;
    };

    // Element sets by catalog number, with what the model makes of each.
    let lines: Vec<&str> = elements.lines().filter(|l| !l.starts_with('#')).collect();
    let mut models = Vec::new();
    let (mut deep, mut unreadable) = (0, 0);
    for pair in lines.chunks(2) {
        let [one, two] = pair else { continue };
        let number: u32 = one.get(2..7).unwrap().trim().parse().unwrap();
        match Tle::parse(one, two).and_then(|tle| Sgp4::new(&tle)) {
            Ok(model) => models.push((number, model)),
            Err(AsteropeError::DeepSpaceUnsupported) => deep += 1,
            Err(error) => {
                println!("object {number}: {error}");
                unreadable += 1;
            }
        }
    }

    let mut current: Option<&Sgp4> = None;
    let mut stopped = false;
    let (mut rows, mut objects) = (0u32, 0u32);
    let (mut worst_position, mut worst_velocity) = (0.0f64, 0.0f64);
    let mut ended_early = 0;
    for line in positions.lines() {
        let fields: Vec<&str> = line.split_whitespace().collect();
        if fields.len() == 2 && fields[1] == "xx" {
            let number: u32 = fields[0].parse().unwrap();
            current = models.iter().find(|(n, _)| *n == number).map(|(_, m)| m);
            stopped = false;
            objects += u32::from(current.is_some());
            continue;
        }
        let (Some(model), false) = (current, stopped) else {
            continue;
        };
        let values: Vec<f64> = fields
            .iter()
            .take(7)
            .filter_map(|f| f.parse().ok())
            .collect();
        let [minutes, x, y, z, vx, vy, vz] = values[..] else {
            continue;
        };
        match model.propagate(minutes) {
            Ok(state) => {
                rows += 1;
                worst_position = worst_position.max((state.position - Vec3::new(x, y, z)).norm());
                worst_velocity =
                    worst_velocity.max((state.velocity - Vec3::new(vx, vy, vz)).norm());
            }
            Err(AsteropeError::OrbitDecayed) => {
                // The published run ends where the model gives up as well.
                ended_early += 1;
                stopped = true;
            }
            Err(error) => panic!("unexpected error {error}"),
        }
    }
    println!(
        "{objects} near-Earth objects, {rows} states compared; {deep} deep-space sets refused, \
         {unreadable} not readable, {ended_early} ended by the model before the published run"
    );
    println!(
        "largest difference: {:.3e} m in position, {:.3e} m/s in velocity",
        worst_position * 1.0e3,
        worst_velocity * 1.0e3
    );
    // Most of the published set is deep space; nine objects are not.
    assert!(objects >= 9 && rows >= 150);
    assert!(worst_position < METRE);
    assert!(worst_velocity < 1.0e-6);
}

#[test]
fn a_thousand_sets_with_a_changed_digit_are_refused() {
    let mut rng = Rng::new(0x51C4);
    let mut refused = 0;
    for _ in 0..1000 {
        let mut lines = [LINE1.as_bytes().to_vec(), LINE2.as_bytes().to_vec()];
        let line = &mut lines[rng.below(2) as usize];
        // Any digit but the first, which says which line it is.
        let places: Vec<usize> = (1..69).filter(|&i| line[i].is_ascii_digit()).collect();
        let place = places[rng.below(places.len() as u32) as usize];
        let digit = line[place] - b'0';
        line[place] = b'0' + (digit + 1 + rng.below(9) as u8) % 10;
        let one = String::from_utf8(lines[0].clone()).unwrap();
        let two = String::from_utf8(lines[1].clone()).unwrap();
        match Tle::parse(&one, &two) {
            Err(AsteropeError::TleChecksumMismatch) => refused += 1,
            other => panic!("a changed digit gave {other:?}"),
        }
    }
    assert_eq!(refused, 1000);
}

/// Example 3-15 of Vallado, *Fundamentals of Astrodynamics and
/// Applications* (4th ed.): a position on 6 April 2004, 07:51:28.386 UTC,
/// in TEME and in the mean equator and equinox of J2000 (IAU-76/FK5).
#[test]
fn the_frame_of_the_element_sets_is_turned_to_j2000() {
    let teme = Vec3::new(5094.18016210, 6127.64465950, 6380.34453270);
    let j2000 = Vec3::new(5102.50960000, 6123.01152000, 6378.13630000);
    // Terrestrial time, 64.184 seconds ahead of UTC on that day.
    let jd_tt = 2_453_101.5 + (7.0 * 3600.0 + 51.0 * 60.0 + 28.386_009 + 64.184) / 86_400.0;
    let turned = teme_to_j2000(jd_tt).mul_vec(teme);
    let off = (turned - j2000).norm();
    let angle = turned.angle_to(j2000).to_degrees() * 3600.0;
    println!(
        "TEME to J2000: {:.3} m from the published position, {angle:.4} arcseconds",
        off * 1.0e3
    );
    // The published value includes observed corrections to the nutation of
    // that day (about 0.05 arcseconds) that a prediction cannot have.
    assert!(angle < 0.1);
    assert!((turned.norm() - teme.norm()).abs() < 1.0e-9);
}

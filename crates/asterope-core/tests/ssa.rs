//! A satellite streak among stars, a planet and particle tracks.
//!
//! `cargo test --release -p asterope-core --test ssa -- --test-threads=1 --nocapture`
//! prints the tables quoted in `docs/validation.md`. `SSA_FRAMES` sets the
//! number of frames (1000), `SSA_SEED` the scenes drawn (404) and
//! `SSA_PAIRS` the number of pairs of frames the directions are settled on
//! (1000).

use asterope_core::attitude::{attitude_from_radec_roll, RaDecRoll};
use asterope_core::camera::Camera;
use asterope_core::catalog::Catalog;
use asterope_core::detect::{streaks_in, DetectConfig, Frame, Streak, StreakConfig, StreakKind};
use asterope_core::index::PairIndex;
use asterope_core::math::{Quat, Vec3, ARCSEC, DEG, TAU};
use asterope_core::pipeline::{solve_frame_in, SolverConfig};
use asterope_core::rng::Rng;
use asterope_core::rso::{
    extract, link, star_positions, zero_point, LinkConfig, RsoConfig, RsoObservation, RsoScene,
    StreakClass,
};
use asterope_core::scratch::Scratch;
use asterope_core::sim::{render_sources, PointSource, SensorModel};
use asterope_core::solar::{planet, Planet};
use asterope_core::track::{propagate, rotation_increment};

const SKY: &[u8] = asterope_catalog::HIP65;
const JD: f64 = 2_460_400.5;
const SIZE: u32 = 1024;

fn count(name: &str, default: u64) -> u64 {
    std::env::var(name)
        .ok()
        .and_then(|text| text.parse().ok())
        .unwrap_or(default)
}

/// A source drawn out from `start` to `end`, as point sources a quarter of
/// a pixel apart.
fn drawn(start: (f64, f64), end: (f64, f64), electrons: f64, out: &mut Vec<PointSource>) {
    let length = (end.0 - start.0).hypot(end.1 - start.1);
    let steps = (4.0 * length).ceil().max(1.0) as usize;
    for step in 0..steps {
        let t = (step as f64 + 0.5) / steps as f64;
        out.push(PointSource {
            x: start.0 + t * (end.0 - start.0),
            y: start.1 + t * (end.1 - start.1),
            electrons: electrons / steps as f64,
        });
    }
}

struct Truth {
    ends: [(f64, f64); 2],
    mag: f64,
}

struct Scene {
    pixels: Vec<u16>,
    attitude: Quat,
    rate: Vec3,
    object: Truth,
    /// Where the planet's trail is, when it is in the frame.
    planet: Option<(f64, f64)>,
}

fn scene(sky: &Catalog, camera: &Camera, sensor: &SensorModel, rng: &mut Rng, seed: u64) -> Scene {
    // A quarter of the frames look at a planet, and half of all turn, at 1
    // to 3 degrees a second: trails of 7 to 22 pixels.
    let which = [Planet::Mars, Planet::Jupiter, Planet::Saturn][rng.below(3) as usize];
    let body = planet(which, JD);
    let with_planet = rng.uniform() < 0.25;
    let turning = rng.uniform() < 0.5;
    let attitude = if with_planet {
        // Within a few degrees of the planet, at any roll.
        let ra = body.dir.y.atan2(body.dir.x) + 3.0 * DEG * rng.normal();
        let dec = body.dir.z.asin() + 3.0 * DEG * rng.normal();
        Quat::from_matrix(&attitude_from_radec_roll(RaDecRoll {
            ra,
            dec,
            roll: rng.uniform() * TAU,
        }))
        .unwrap()
    } else {
        rng.unit_quat()
    };
    let rate = if turning {
        let angle = rng.uniform() * TAU;
        Vec3::new(angle.cos(), angle.sin(), 0.0).scale(rng.range(1.0, 3.0) * DEG)
    } else {
        Vec3::ZERO
    };
    let matrix = attitude.to_matrix();
    let mut sources = Vec::new();
    let place = |direction: Vec3, electrons: f64, sources: &mut Vec<PointSource>| {
        let body = matrix.mul_vec(direction);
        let drift = rate.cross(body).scale(0.5 * sensor.exposure);
        let start = (body + drift).normalized().and_then(|b| camera.project(b));
        let end = (body - drift).normalized().and_then(|b| camera.project(b));
        let (Some(start), Some(end)) = (start, end) else {
            return None;
        };
        if !camera.contains(start.0, start.1, 8.0) || !camera.contains(end.0, end.1, 8.0) {
            return None;
        }
        drawn(start, end, electrons, sources);
        Some((0.5 * (start.0 + end.0), 0.5 * (start.1 + end.1)))
    };
    for star in sky.stars() {
        if matrix.mul_vec(star.dir).z > 0.9 {
            let electrons = sensor.star_electrons(sensor.instrumental_magnitude(star));
            place(star.dir, electrons, &mut sources);
        }
    }
    let planet = if matrix.mul_vec(body.dir).z > 0.9 {
        place(body.dir, sensor.star_electrons(body.mag), &mut sources)
    } else {
        None
    };

    // The object: a straight streak well inside the frame.
    let object = loop {
        let length = rng.range(30.0, 150.0);
        let angle = rng.uniform() * TAU;
        let start = (rng.range(40.0, 984.0), rng.range(40.0, 984.0));
        let end = (
            start.0 + length * angle.cos(),
            start.1 + length * angle.sin(),
        );
        if (40.0..984.0).contains(&end.0) && (40.0..984.0).contains(&end.1) {
            break Truth {
                ends: [start, end],
                mag: rng.range(0.0, 3.0),
            };
        }
    };
    drawn(
        object.ends[0],
        object.ends[1],
        sensor.star_electrons(object.mag),
        &mut sources,
    );
    Scene {
        pixels: render_sources(SIZE, SIZE, &sources, sensor, seed).unwrap(),
        attitude,
        rate,
        object,
        planet,
    }
}

/// Distances of a streak's ends from the true ends, in the order that
/// fits better.
fn end_errors(found: &[(f64, f64); 2], truth: &[(f64, f64); 2]) -> [f64; 2] {
    let d = |a: (f64, f64), b: (f64, f64)| (a.0 - b.0).hypot(a.1 - b.1);
    let straight = [d(found[0], truth[0]), d(found[1], truth[1])];
    let crossed = [d(found[0], truth[1]), d(found[1], truth[0])];
    if straight[0] + straight[1] <= crossed[0] + crossed[1] {
        straight
    } else {
        crossed
    }
}

#[test]
fn objects_are_told_from_stars_planets_and_particles() {
    let frames = count("SSA_FRAMES", 1000);
    let sky = Catalog::parse(SKY).unwrap();
    let camera = Camera::from_fov(SIZE, SIZE, 14.0 * DEG).unwrap();
    let index = PairIndex::for_camera(&sky, &camera, 25.0, 4.0).unwrap();
    let sensor = SensorModel {
        cosmic_ray_mean: 3.0,
        ..SensorModel::default()
    };
    let solver = SolverConfig {
        detect: DetectConfig {
            trails: true,
            ..DetectConfig::default()
        },
        ..SolverConfig::default()
    };
    let mut rng = Rng::new(count("SSA_SEED", 404));
    let mut scratch = Scratch::growing();
    // `SSA_VERBOSE=1` prints every streak wrongly taken for an object and
    // every object with an end more than a pixel off.
    let verbose = count("SSA_VERBOSE", 0) == 1;

    let (mut solved, mut found) = (0u64, 0u64);
    let (mut star_streaks, mut planet_streaks, mut tracks) = (0u64, 0u64, 0u64);
    let (mut stars_taken, mut planets_taken, mut tracks_taken, mut others_taken) =
        (0u64, 0u64, 0u64, 0u64);
    let (mut planets_named, mut planets_seen) = (0u64, 0u64);
    let (mut squared, mut squared_clear) = (0.0, 0.0);
    let (mut ends, mut gross) = (0u64, 0u64);
    let mut worst: f64 = 0.0;
    let mut by_mag = [(0u64, 0u64); 3];
    let mut mag_errors = Vec::new();
    let mut unfitted = 0u64;
    let mut pieces = 0u64;
    for frame_index in 0..frames {
        let scene = scene(&sky, &camera, &sensor, &mut rng, 9000 + frame_index);
        let frame = Frame::new(SIZE, SIZE, &scene.pixels).unwrap();
        let fit = solve_frame_in(&frame, &camera, &index, &sky, &solver, &mut scratch).unwrap();
        let bin = (scene.object.mag as usize).min(2);
        let Some(fit) = fit.lis.fit else { continue };
        // The attitude is the solver's own, as it would be in use.
        if fit.q.angle_to(scene.attitude) > 0.05 * DEG {
            continue;
        }
        solved += 1;
        by_mag[bin].0 += 1;
        let mut streaks = [Streak::default(); 64];
        let stats = streaks_in(
            &frame,
            &solver.detect,
            &StreakConfig::default(),
            &scratch,
            &mut streaks,
        )
        .unwrap();
        let mut field = [(0.0, 0.0); 512];
        let stars = star_positions(&sky, &camera, fit.q, &mut field).unwrap();
        let rso_scene = RsoScene {
            camera: &camera,
            attitude: fit.q,
            body_rate: Some(scene.rate),
            exposure: sensor.exposure,
            time: 0.0,
            jd_tt: Some(JD),
            observer_km: Vec3::ZERO,
            zero_point: zero_point(scratch.matches(), scratch.detections()),
            field: &field[..stars],
        };
        let config = RsoConfig::default();
        let truth_middle = (
            0.5 * (scene.object.ends[0].0 + scene.object.ends[1].0),
            0.5 * (scene.object.ends[0].1 + scene.object.ends[1].1),
        );
        let truth_length = (scene.object.ends[1].0 - scene.object.ends[0].0)
            .hypot(scene.object.ends[1].1 - scene.object.ends[0].1);
        let mut object_found = false;
        for streak in &streaks[..stats.found] {
            let middle = streak.middle();
            let is_object = (middle.0 - truth_middle.0).hypot(middle.1 - truth_middle.1) < 6.0
                && (streak.length() - truth_length).abs() < 0.2 * truth_length;
            let is_planet = scene
                .planet
                .is_some_and(|p| (middle.0 - p.0).hypot(middle.1 - p.1) < 6.0);
            let class = rso_scene.classify(streak, &config);
            if is_object {
                if class == StreakClass::Object && !object_found {
                    object_found = true;
                    let errors = end_errors(&streak.ends, &scene.object.ends);
                    if verbose && errors[0].max(errors[1]) > 1.0 {
                        println!(
                            "frame {frame_index}, rate {:?}: ends off by {errors:?}: {streak:?}, truth {:?}, magnitude {:.2}",
                            scene.rate.scale(1.0 / DEG),
                            scene.object.ends,
                            scene.object.mag
                        );
                    }
                    for error in errors {
                        squared += error * error;
                        worst = worst.max(error);
                        ends += 1;
                        // An end more than a pixel off has something else
                        // lying on it; those are counted apart.
                        if error > 1.0 {
                            gross += 1;
                        } else {
                            squared_clear += error * error;
                        }
                    }
                    unfitted += u64::from(!streak.fitted);
                    if let Some(zero) = rso_scene.zero_point {
                        mag_errors.push(zero - 2.5 * streak.flux.log10() - scene.object.mag);
                    }
                }
                continue;
            }
            // Everything else is a star, the planet, a particle track, or
            // a piece of the object's own streak, broken by something lying
            // across it: that is the object found, in two parts.
            let [(ax, ay), (bx, by)] = scene.object.ends;
            let along = ((middle.0 - ax) * (bx - ax) + (middle.1 - ay) * (by - ay)) / truth_length;
            let across = ((middle.1 - ay) * (bx - ax) - (middle.0 - ax) * (by - ay)) / truth_length;
            if across.abs() < 3.0 && (0.0..=truth_length).contains(&along) {
                pieces += 1;
                continue;
            }
            let taken = u64::from(class == StreakClass::Object);
            if taken == 1 && verbose {
                let near: Vec<_> = field[..stars]
                    .iter()
                    .filter(|p| (p.0 - middle.0).hypot(p.1 - middle.1) < 40.0)
                    .collect();
                println!(
                    "frame {frame_index}, rate {:?}: {streak:?}, stars near {near:?}",
                    scene.rate.scale(1.0 / DEG)
                );
            }
            if streak.kind == StreakKind::ParticleTrack {
                tracks += 1;
                tracks_taken += taken;
            } else if is_planet {
                planet_streaks += 1;
                planets_taken += taken;
                planets_seen += 1;
                planets_named += u64::from(class == StreakClass::Planet);
            } else if scene.rate.norm() > 0.0 {
                star_streaks += 1;
                stars_taken += taken;
            } else {
                others_taken += taken;
            }
        }
        found += u64::from(object_found);
        by_mag[bin].1 += u64::from(object_found);
    }

    let rms = (squared / ends.max(1) as f64).sqrt();
    let rms_clear = (squared_clear / (ends - gross).max(1) as f64).sqrt();
    mag_errors.sort_by(f64::total_cmp);
    let pixel = camera.pixel_scale() / ARCSEC;
    println!("{solved} of {frames} frames solved to within 0.05 degrees of the truth");
    println!("| What | Streaks | Taken for an object |");
    println!("|---|---|---|");
    println!("| Star trails (frames that turn) | {star_streaks} | {stars_taken} |");
    println!("| The planet's trail | {planet_streaks} | {planets_taken} |");
    println!("| Particle tracks | {tracks} | {tracks_taken} |");
    println!("| Anything else in frames at rest | | {others_taken} |");
    println!("the planet's trail was named a planet {planets_named} times of {planets_seen}");
    println!("{pieces} streaks were pieces of the object's own streak");
    println!("| Object, magnitude | Frames | Found |");
    println!("|---|---|---|");
    for (bin, (frames, found)) in by_mag.iter().enumerate() {
        println!(
            "| {bin} to {} | {frames} | {found} ({:.1} %) |",
            bin + 1,
            100.0 * *found as f64 / (*frames).max(1) as f64
        );
    }
    println!(
        "ends: {rms:.3} px RMS over {ends} ends ({:.2}\" at {pixel:.1}\" a pixel), worst {worst:.2} px; {unfitted} streaks not fitted",
        rms * pixel
    );
    println!(
        "{gross} ends were more than a pixel off; the other {} have {rms_clear:.3} px RMS ({:.2}\")",
        ends - gross,
        rms_clear * pixel
    );
    if !mag_errors.is_empty() {
        println!(
            "magnitude: median {:+.2} from the truth, {:+.2} to {:+.2} for 90 % of {}",
            mag_errors[mag_errors.len() / 2],
            mag_errors[mag_errors.len() / 20],
            mag_errors[mag_errors.len() * 19 / 20],
            mag_errors.len()
        );
    }
    assert!(solved * 10 >= frames * 9);
    assert_eq!(stars_taken + planets_taken + tracks_taken + others_taken, 0);
    assert!(found * 10 >= solved * 9);
    assert!(rms_clear <= 0.15, "{rms_clear} px RMS");
    assert!(
        gross * 200 <= ends,
        "{gross} of {ends} ends more than a pixel off"
    );
}

/// Two frames a second apart settle which end of a streak came first.
#[test]
fn two_frames_settle_the_direction() {
    let pairs = count("SSA_PAIRS", 1000);
    let camera = Camera::from_fov(SIZE, SIZE, 14.0 * DEG).unwrap();
    let config = LinkConfig::for_camera(&camera);
    let mut rng = Rng::new(77);
    let exposure = 0.2;
    let period = 1.0;
    let (mut settled, mut wrong_way, mut wrong_pair, mut left) = (0u64, 0u64, 0u64, 0u64);
    let mut both = 0u64;
    for _ in 0..pairs {
        let attitude = rng.unit_quat();
        let turning = rng.uniform() < 0.5;
        let rate = if turning {
            Vec3::new(rng.normal(), rng.normal(), rng.normal()).scale(0.2 * DEG)
        } else {
            Vec3::ZERO
        };
        // One or two objects, each on its own great circle through the
        // field, at 0.3 to 1.5 degrees a second.
        let objects: Vec<(Vec3, Vec3, f64, f64)> = (0..1 + rng.below(2))
            .map(|_| {
                let boresight = attitude.to_matrix().r2;
                let aside = Vec3::new(rng.normal(), rng.normal(), rng.normal());
                let start = (boresight + aside.scale(0.03)).normalized().unwrap();
                let axis = start
                    .cross(Vec3::new(rng.normal(), rng.normal(), rng.normal()))
                    .normalized()
                    .unwrap();
                (start, axis, rng.range(0.3, 1.5) * DEG, rng.range(2.0, 6.0))
            })
            .collect();
        // Where an object is at a time, and the frame it is seen in.
        let seen = |object: &(Vec3, Vec3, f64, f64),
                    middle: f64,
                    rng: &mut Rng|
         -> Option<(Streak, [Vec3; 2])> {
            let at = |time: f64| {
                rotation_increment(object.1.scale(-object.2 * time))
                    .to_matrix()
                    .mul_vec(object.0)
            };
            let sky = [at(middle - 0.5 * exposure), at(middle + 0.5 * exposure)];
            let mut ends = [(0.0, 0.0); 2];
            for (end, (direction, offset)) in ends
                .iter_mut()
                .zip(sky.iter().zip([-0.5 * exposure, 0.5 * exposure]))
            {
                let then = propagate(attitude, rate, middle + offset);
                let (x, y) = camera.project(then.to_matrix().mul_vec(*direction))?;
                if !camera.contains(x, y, -20.0) {
                    return None;
                }
                // Ends measured to 0.15 pixels.
                *end = (x + 0.15 * rng.normal(), y + 0.15 * rng.normal());
            }
            // Listed in either order, as a frame gives them.
            if rng.uniform() < 0.5 {
                ends.swap(0, 1);
            }
            let streak = Streak {
                ends,
                sigma: 1.2,
                flux: 1.0e5 * 10f64.powf(-0.4 * object.3),
                snr: 50.0,
                fitted: true,
                ..Streak::default()
            };
            Some((streak, sky))
        };
        let mut lists: [Vec<RsoObservation>; 2] = [Vec::new(), Vec::new()];
        let mut truths: [Vec<[Vec3; 2]>; 2] = [Vec::new(), Vec::new()];
        for (frame, middle) in [0.0, period].into_iter().enumerate() {
            let scene = RsoScene {
                camera: &camera,
                attitude: propagate(attitude, rate, middle),
                body_rate: Some(rate),
                exposure,
                time: middle,
                jd_tt: None,
                observer_km: Vec3::ZERO,
                zero_point: Some(20.0),
                field: &[],
            };
            for object in &objects {
                let Some((streak, sky)) = seen(object, middle, &mut rng) else {
                    continue;
                };
                let mut one = [RsoObservation {
                    ends: [Vec3::Z; 2],
                    ends_if_reversed: [Vec3::Z; 2],
                    middle: Vec3::Z,
                    direction_known: false,
                    rate: 0.0,
                    mag: None,
                    snr: 0.0,
                    time: 0.0,
                    exposure: 0.0,
                    ends_px: [(0.0, 0.0); 2],
                }];
                let stats = extract(&[streak], &scene, &RsoConfig::default(), &mut one);
                if stats.objects == 1 {
                    lists[frame].push(one[0]);
                    truths[frame].push(sky);
                }
            }
        }
        let [mut before, mut after] = lists;
        if before.is_empty() || after.is_empty() {
            continue;
        }
        both += after.len().min(before.len()) as u64;
        let stats = link(&mut before, &mut after, &config);
        left += (stats.ambiguous + stats.unmatched) as u64;
        for (list, truth) in [(&before, &truths[0]), (&after, &truths[1])] {
            for (observation, sky) in list.iter().zip(truth) {
                if !observation.direction_known {
                    continue;
                }
                settled += 1;
                let tolerance = 3.0 * camera.pixel_scale();
                let right = observation.ends[0].angle_to(sky[0]) < tolerance
                    && observation.ends[1].angle_to(sky[1]) < tolerance;
                let turned = observation.ends[0].angle_to(sky[1]) < tolerance
                    && observation.ends[1].angle_to(sky[0]) < tolerance;
                if !right && turned {
                    wrong_way += 1;
                } else if !right {
                    wrong_pair += 1;
                }
            }
        }
    }
    println!(
        "{both} objects seen in both frames of {pairs} pairs: {settled} ends-in-order settled over both frames, {wrong_way} the wrong way round, {wrong_pair} misplaced, {left} left open"
    );
    assert_eq!(wrong_way + wrong_pair, 0);
    assert!(settled as f64 >= 1.6 * both as f64);
}

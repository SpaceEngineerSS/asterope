//! A tracker built in the caller's buffer through the C interface: the
//! same answers as the one on the heap, and none of the allocator.
//!
//! `small_tracker_in_a_buffer` is sized to run under Miri
//! (`cargo +nightly miri test -p asterope-ffi --features
//! asterope-core/soft-float --test in_place small`).

use std::ffi::c_void;
use std::ptr;

use asterope_core::camera::Camera;
use asterope_core::catalog::Catalog;
use asterope_core::index::PairIndex;
use asterope_core::math::DEG;
use asterope_ffi::{
    asterope_preprocess, asterope_tracker_free, asterope_tracker_init, asterope_tracker_matches,
    asterope_tracker_new, asterope_tracker_reset, asterope_tracker_rso, asterope_tracker_scrub,
    asterope_tracker_scrub_step, asterope_tracker_set_intrinsics, asterope_tracker_set_velocity,
    asterope_tracker_size, asterope_tracker_solve, asterope_tracker_update, AsteropeCamera,
    AsteropeEvent, AsteropeFix, AsteropeMatch, AsteropeRso, AsteropeStatus, AsteropeTracker,
};

const SKY: &[u8] = asterope_catalog::HIP65;

fn camera(size: u32, fov_deg: f64) -> AsteropeCamera {
    AsteropeCamera {
        width: size,
        height: size,
        fov_x_deg: fov_deg,
        k1: 0.0,
        k2: 0.0,
        k3: 0.0,
        p1: 0.0,
        p2: 0.0,
        equidistant: 0,
    }
}

fn empty_fix() -> AsteropeFix {
    AsteropeFix {
        event: AsteropeEvent::Lost,
        solved: 0,
        q: [0.0; 4],
        ra_deg: 0.0,
        dec_deg: 0.0,
        roll_deg: 0.0,
        rms_arcsec: 0.0,
        sigma_arcsec: [0.0; 3],
        chance_probability: 0.0,
        body_rate_deg_s: [0.0; 3],
        matches: 0,
        detections: 0,
    }
}

/// A buffer aligned as the interface asks, and a tracker built in it.
struct InPlace {
    buffer: Vec<u64>,
    tracker: *mut AsteropeTracker,
}

fn size_of_tracker(camera: &AsteropeCamera, catalog: &[u8], index: &[u8]) -> usize {
    let mut bytes = 0usize;
    let status = unsafe {
        asterope_tracker_size(
            camera,
            catalog.as_ptr(),
            catalog.len(),
            index.as_ptr(),
            index.len(),
            &mut bytes,
        )
    };
    assert_eq!(status, AsteropeStatus::Ok);
    bytes
}

fn init(
    buffer: *mut c_void,
    len: usize,
    camera: &AsteropeCamera,
    catalog: &[u8],
    index: &[u8],
) -> (AsteropeStatus, *mut AsteropeTracker) {
    let mut tracker = ptr::null_mut();
    let status = unsafe {
        asterope_tracker_init(
            buffer,
            len,
            camera,
            catalog.as_ptr(),
            catalog.len(),
            index.as_ptr(),
            index.len(),
            &mut tracker,
        )
    };
    (status, tracker)
}

fn in_place(camera: &AsteropeCamera, catalog: &[u8], index: &[u8]) -> InPlace {
    let bytes = size_of_tracker(camera, catalog, index);
    assert_eq!(bytes % 8, 0);
    let mut buffer = vec![0u64; bytes / 8];
    let (status, tracker) = init(buffer.as_mut_ptr().cast(), bytes, camera, catalog, index);
    assert_eq!(status, AsteropeStatus::Ok);
    assert!(!tracker.is_null());
    InPlace { buffer, tracker }
}

fn scrub_in_steps(tracker: *mut AsteropeTracker, budget: usize) -> (AsteropeStatus, usize) {
    let mut finished = 0u32;
    for steps in 1.. {
        let status = unsafe { asterope_tracker_scrub_step(tracker, budget, &mut finished) };
        if finished != 0 {
            return (status, steps);
        }
        assert_eq!(status, AsteropeStatus::Ok);
    }
    unreachable!()
}

/// A few hundred stars, a small frame: everything the interface does to
/// the caller's memory, at a size an interpreter gets through.
#[test]
fn small_tracker_in_a_buffer() {
    // An interpreter reads every table many times over; it gets fewer stars.
    let faintest = if cfg!(miri) { 3.0 } else { 4.0 };
    let sky = Catalog::parse(SKY).unwrap().brighter_than(faintest);
    let spec = camera(64, 40.0);
    let lens = Camera::from_fov(64, 64, 40.0 * DEG).unwrap();
    let index = PairIndex::for_camera(&sky, &lens, 12.0, 1.0).unwrap();
    let (catalog, index) = (sky.encode(), index.as_bytes().to_vec());

    let bytes = size_of_tracker(&spec, &catalog, &index);
    let mut short = vec![0u64; bytes / 8 - 1];
    let (status, tracker) = init(
        short.as_mut_ptr().cast(),
        bytes - 8,
        &spec,
        &catalog,
        &index,
    );
    assert_eq!(status, AsteropeStatus::OutOfScratch);
    assert!(tracker.is_null());
    let mut shifted = vec![0u64; bytes / 8 + 1];
    let off_by_one = unsafe { shifted.as_mut_ptr().cast::<u8>().add(1) };
    let (status, _) = init(off_by_one.cast(), bytes, &spec, &catalog, &index);
    assert_eq!(status, AsteropeStatus::InvalidParameter);
    let (status, _) = init(ptr::null_mut(), bytes, &spec, &catalog, &index);
    assert_eq!(status, AsteropeStatus::NullPointer);

    let held = in_place(&spec, &catalog, &index);
    let tracker = held.tracker;
    // A flat frame with a few bright squares: blobs to find, no sky to match.
    let mut pixels = vec![100u16; 64 * 64];
    for (x, y) in [(10usize, 12usize), (30, 40), (50, 20), (22, 51), (44, 44)] {
        for dy in 0..3 {
            for dx in 0..3 {
                pixels[(y + dy) * 64 + x + dx] = 900;
            }
        }
    }
    let dark = vec![7u16; 64 * 64];
    let bad = [5u32, 700, 4095];
    unsafe {
        let status = asterope_preprocess(
            pixels.as_mut_ptr(),
            64,
            64,
            dark.as_ptr(),
            bad.as_ptr(),
            bad.len(),
        );
        assert_eq!(status, AsteropeStatus::Ok);
        assert_eq!(pixels[0], 93);
        let unsorted = [9u32, 3];
        let status = asterope_preprocess(
            pixels.as_mut_ptr(),
            64,
            64,
            ptr::null(),
            unsorted.as_ptr(),
            2,
        );
        assert_eq!(status, AsteropeStatus::InvalidParameter);

        let mut fix = empty_fix();
        for _ in 0..2 {
            let status =
                asterope_tracker_update(tracker, pixels.as_ptr(), pixels.len(), 0.1, &mut fix);
            assert_eq!(status, AsteropeStatus::Ok);
            assert_eq!(fix.detections, 5);
        }
        let status = asterope_tracker_solve(tracker, pixels.as_ptr(), pixels.len(), &mut fix);
        assert_eq!(status, AsteropeStatus::Ok);
        let mut matches = [AsteropeMatch {
            detection: 0,
            hip: 0,
            magnitude: 0.0,
            residual_arcsec: 0.0,
        }; 8];
        let count = asterope_tracker_matches(tracker, matches.as_mut_ptr(), matches.len());
        assert_eq!(count as u32, fix.matches);
        let status = asterope_tracker_update(tracker, pixels.as_ptr(), 100, 0.1, &mut fix);
        assert_eq!(status, AsteropeStatus::InvalidFrame);

        // No sky was matched, so nothing in the frame has a place on it.
        let mut objects = [AsteropeRso {
            ra_deg: [0.0; 2],
            dec_deg: [0.0; 2],
            middle_ra_deg: 0.0,
            middle_dec_deg: 0.0,
            rate_arcsec_s: 0.0,
            magnitude: 0.0,
            snr: 0.0,
            x: [0.0; 2],
            y: [0.0; 2],
            direction_known: 0,
        }; 2];
        let mut found = 9usize;
        let rate = [0.1f64, 0.0, -0.2];
        let call = |out: *mut AsteropeRso, capacity: usize, exposure: f64, found: *mut usize| {
            asterope_tracker_rso(
                tracker,
                pixels.as_ptr(),
                pixels.len(),
                exposure,
                rate.as_ptr(),
                2_460_400.5,
                out,
                capacity,
                found,
            )
        };
        assert_eq!(
            call(objects.as_mut_ptr(), 2, 0.1, &mut found),
            AsteropeStatus::Ok
        );
        assert_eq!(found, 0);
        assert_eq!(
            call(ptr::null_mut(), 0, 0.1, &mut found),
            AsteropeStatus::Ok
        );
        assert_eq!(
            call(ptr::null_mut(), 2, 0.1, &mut found),
            AsteropeStatus::NullPointer
        );
        assert_eq!(
            call(objects.as_mut_ptr(), 2, 0.1, ptr::null_mut()),
            AsteropeStatus::NullPointer
        );
        assert_eq!(
            call(objects.as_mut_ptr(), 2, 0.0, &mut found),
            AsteropeStatus::InvalidParameter
        );

        asterope_tracker_set_velocity(tracker, 20.0, -10.0, 5.0);
        assert_eq!(
            asterope_tracker_set_intrinsics(tracker, 90.0, 91.0, 31.0, 32.5),
            AsteropeStatus::Ok
        );
        assert_eq!(
            asterope_tracker_set_intrinsics(tracker, -1.0, 91.0, 31.0, 32.5),
            AsteropeStatus::InvalidCamera
        );
        assert_eq!(asterope_tracker_scrub(tracker), AsteropeStatus::Ok);
        let (status, steps) = scrub_in_steps(tracker, 4096);
        assert_eq!(status, AsteropeStatus::Ok);
        assert!(steps >= (catalog.len() + index.len()) / 4096);
        asterope_tracker_reset(tracker);
        // Its memory is the buffer's: there is nothing to release.
        asterope_tracker_free(tracker);
        let status = asterope_tracker_update(tracker, pixels.as_ptr(), pixels.len(), 0.1, &mut fix);
        assert_eq!(status, AsteropeStatus::Ok);
    }
    drop(held.buffer);
}

#[test]
#[cfg_attr(miri, ignore)]
fn frames_solve_in_a_buffer_to_the_bits_of_the_heap() {
    use asterope_core::rng::Rng;
    use asterope_core::sim::{simulate, SensorModel};

    const CATALOG: &[u8] = include_bytes!("../../../data/flight-14deg.astc");
    const INDEX: &[u8] = include_bytes!("../../../data/flight-14deg.asti");
    let spec = camera(1024, 14.0);
    let lens = Camera::from_fov(1024, 1024, 14.0 * DEG).unwrap();
    let sky = Catalog::parse(SKY).unwrap();

    let held = in_place(&spec, CATALOG, INDEX);
    println!(
        "tracker in a buffer, 1024 x 1024: {} bytes",
        held.buffer.len() * 8
    );
    let mut heap = ptr::null_mut();
    let status = unsafe {
        asterope_tracker_new(
            &spec,
            CATALOG.as_ptr(),
            CATALOG.len(),
            INDEX.as_ptr(),
            INDEX.len(),
            &mut heap,
        )
    };
    assert_eq!(status, AsteropeStatus::Ok);

    let mut rng = Rng::new(5);
    let mut solved = 0;
    for _ in 0..8 {
        let attitude = rng.unit_quat();
        let image = simulate(
            sky.stars(),
            &attitude.to_matrix(),
            &lens,
            &SensorModel::default(),
            rng.next_u64(),
        )
        .unwrap();
        let (mut ours, mut theirs) = (empty_fix(), empty_fix());
        unsafe {
            for (tracker, fix) in [(held.tracker, &mut ours), (heap, &mut theirs)] {
                asterope_tracker_reset(tracker);
                let status = asterope_tracker_update(
                    tracker,
                    image.pixels.as_ptr(),
                    image.pixels.len(),
                    0.1,
                    fix,
                );
                assert_eq!(status, AsteropeStatus::Ok);
            }
        }
        assert_eq!(ours.solved, theirs.solved);
        assert_eq!(ours.q.map(f64::to_bits), theirs.q.map(f64::to_bits));
        assert_eq!(ours.matches, theirs.matches);
        assert_eq!(ours.rms_arcsec.to_bits(), theirs.rms_arcsec.to_bits());
        solved += ours.solved;
    }
    assert!(solved >= 7, "{solved} of 8 frames solved");
    unsafe {
        assert_eq!(asterope_tracker_scrub(held.tracker), AsteropeStatus::Ok);
        assert_eq!(asterope_tracker_scrub(heap), AsteropeStatus::Ok);
        asterope_tracker_free(heap);
    }
}

//! A tracker that reads its tables in place and works in lent memory asks
//! the allocator for nothing while it solves frames, and gives the bits the
//! tracker on the heap gives.
//!
//! `cargo test --release -p asterope-core --test lent_memory -- --nocapture`
//! prints the table quoted in `docs/validation.md`.
//!
//! One test only: the counts are those of the whole process.

use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;
use std::sync::atomic::{AtomicUsize, Ordering::Relaxed};

use asterope_core::camera::Camera;
use asterope_core::catalog::{Catalog, CatalogView, Star, Stars};
use asterope_core::detect::Frame;
use asterope_core::filter::GyroNoise;
use asterope_core::flight::{GyroAiding, StarTracker};
use asterope_core::index::{IndexConfig, PairIndex};
use asterope_core::math::{Vec3, DEG};
use asterope_core::pipeline::{solve_frame, solve_frame_in, SolverConfig};
use asterope_core::rng::Rng;
use asterope_core::scratch::{Scratch, ScratchMemory};
use asterope_core::sim::{simulate, SensorModel};
use asterope_core::AsteropeError;

struct Counting;

static COUNT: AtomicUsize = AtomicUsize::new(0);
static BYTES: AtomicUsize = AtomicUsize::new(0);

unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        COUNT.fetch_add(1, Relaxed);
        BYTES.fetch_add(layout.size(), Relaxed);
        unsafe { System.alloc(layout) }
    }

    unsafe fn dealloc(&self, pointer: *mut u8, layout: Layout) {
        unsafe { System.dealloc(pointer, layout) };
    }
}

#[global_allocator]
static ALLOCATOR: Counting = Counting;

/// Allocations and bytes requested while `f` runs.
fn measure<T>(f: impl FnOnce() -> T) -> (T, usize, usize) {
    let (count, bytes) = (COUNT.load(Relaxed), BYTES.load(Relaxed));
    let value = f();
    (
        value,
        COUNT.load(Relaxed) - count,
        BYTES.load(Relaxed) - bytes,
    )
}

const SKY: &[u8] = asterope_catalog::HIP65;
const FOV_DEG: f64 = 14.0;
const FRAMES: usize = 12;

fn bits(q: asterope_core::math::Quat) -> [u64; 4] {
    [q.x.to_bits(), q.y.to_bits(), q.z.to_bits(), q.w.to_bits()]
}

/// Frames of one size solved both ways; returns the scratch size in bytes.
fn compare(sky: &Catalog, size: u32, velocity: Option<Vec3>, gyro: bool) -> usize {
    let camera = Camera::from_fov(size, size, FOV_DEG * DEG).unwrap();
    let mut config = IndexConfig::for_camera(sky, &camera, 16.0, 4.0).unwrap();
    config.max_angle = 9.85 * DEG;
    let index = PairIndex::build(sky, &config).unwrap();
    let index_bytes = index.as_bytes().to_vec();
    let catalog_bytes = sky.brighter_than(index.mag_limit() + 0.5).encode();

    let mut heap = StarTracker::from_bytes(camera, &catalog_bytes, &index_bytes).unwrap();
    let (lent, count, _) =
        measure(|| StarTracker::in_place(camera, &catalog_bytes, &index_bytes).unwrap());
    assert_eq!(count, 0, "opening the tables in place must not allocate");
    let mut lent = lent;
    for tracker in [&mut heap, &mut lent] {
        if let Some(velocity) = velocity {
            tracker.set_velocity(velocity);
        }
        if gyro {
            let mut aiding = GyroAiding::new(GyroNoise {
                angle_random_walk: 1e-6,
                rate_random_walk: 1e-8,
            });
            aiding.row_time = 2e-5;
            tracker.enable_gyro(aiding);
        }
    }

    let limits = lent.limits();
    let layout = lent.scratch_layout(&limits);
    let mut memory = ScratchMemory::new(&layout);
    let mut scratch = Scratch::from_parts(
        memory.parts(),
        camera.width,
        camera.height,
        &lent.solver().detect,
        &limits,
    )
    .unwrap();

    let sensor = SensorModel::default();
    let mut rng = Rng::new(u64::from(size) + 7);
    let mut attitude = rng.unit_quat();
    let rate = Vec3::new(0.3, -0.2, 0.4).scale(DEG);
    let dt = 0.1;
    let mut solved = 0;
    for step in 0..FRAMES {
        if step == FRAMES / 2 {
            // A new part of the sky, to make both search again.
            attitude = rng.unit_quat();
        }
        attitude = asterope_core::track::propagate(attitude, rate, dt);
        let image = simulate(
            sky.stars(),
            &attitude.to_matrix(),
            &camera,
            &sensor,
            rng.next_u64(),
        )
        .unwrap();

        if gyro {
            heap.gyro(rate, dt);
            lent.gyro(rate, dt);
            let expected = heap.update_aided(&image.pixels).unwrap();
            let (found, count, bytes) =
                measure(|| lent.update_aided_in(&image.pixels, &mut scratch).unwrap());
            assert_eq!(
                (count, bytes),
                (0, 0),
                "frame {step} at {size} px allocated"
            );
            assert_eq!(found.fix.event, expected.fix.event);
            assert_eq!(
                found.attitude.map(bits),
                expected.attitude.map(bits),
                "filtered attitude of frame {step}"
            );
            assert_eq!(
                found.fix.attitude().map(bits),
                expected.fix.attitude().map(bits)
            );
            continue;
        }

        let expected = heap.update(&image.pixels, dt).unwrap();
        let (found, count, bytes) =
            measure(|| lent.update_in(&image.pixels, dt, &mut scratch).unwrap());
        assert_eq!(
            (count, bytes),
            (0, 0),
            "frame {step} at {size} px allocated"
        );
        assert_eq!(found.event, expected.event, "frame {step}");
        assert_eq!(found.detections, expected.detections);
        assert_eq!(found.attitude().map(bits), expected.attitude().map(bits));
        assert_eq!(found.body_rate, expected.body_rate);
        if let Some(solution) = &expected.solution {
            solved += 1;
            assert_eq!(scratch.matches(), solution.matches.as_slice());
            let fit = found.fit.unwrap();
            assert_eq!(fit.rms_arcsec.to_bits(), solution.rms_arcsec.to_bits());
            assert_eq!(
                fit.chance_probability.to_bits(),
                solution.chance_probability.to_bits()
            );
        } else {
            assert!(scratch.matches().is_empty());
        }

        // The search on its own, which leaves the tracking state alone.
        let expected = heap.solve(&image.pixels).unwrap();
        let (found, count, _) = measure(|| lent.solve_in(&image.pixels, &mut scratch).unwrap());
        assert_eq!(count, 0);
        assert_eq!(found.attitude().map(bits), expected.attitude().map(bits));
    }
    if !gyro {
        // After the jump the tracker coasts on its prediction for three
        // frames before it searches again.
        assert!(solved + 4 >= FRAMES, "{solved} of {FRAMES} frames solved");
    }
    layout.bytes()
}

/// A catalog that counts how often a star is worked out in full.
struct Watched<'a> {
    view: CatalogView<'a>,
    resolved: Cell<usize>,
    gathers: Cell<usize>,
}

impl Stars for Watched<'_> {
    fn len(&self) -> usize {
        self.view.len()
    }

    fn records_crc(&self) -> u32 {
        self.view.records_crc()
    }

    fn mag_limit(&self) -> f64 {
        self.view.mag_limit()
    }

    fn star(&self, index: usize) -> Option<Star> {
        self.resolved.set(self.resolved.get() + 1);
        self.view.star(index)
    }

    fn gather<F>(
        &self,
        axis: Vec3,
        reach: f64,
        faintest: f64,
        mut visit: F,
    ) -> Result<(), AsteropeError>
    where
        F: FnMut(u32, &Star) -> Result<(), AsteropeError>,
    {
        self.gathers.set(self.gathers.get() + 1);
        self.view.gather(axis, reach, faintest, |index, star| {
            self.resolved.set(self.resolved.get() + 1);
            visit(index, star)
        })
    }
}

/// A catalog read in place works a star out only when it may be in the
/// field: per gathering, about as many as the field holds and a small part
/// of the catalog.
fn stars_are_resolved_only_near_the_field(sky: &Catalog) {
    let camera = Camera::from_fov(1024, 1024, FOV_DEG * DEG).unwrap();
    let mut config = IndexConfig::for_camera(sky, &camera, 16.0, 4.0).unwrap();
    config.max_angle = 9.85 * DEG;
    let index = PairIndex::build(sky, &config).unwrap();
    let bytes = sky.brighter_than(index.mag_limit() + 0.5).encode();
    // The file rounds directions to single precision, so the decoded
    // catalog to compare with is the one read back from it.
    let onboard = Catalog::parse(&bytes).unwrap();
    let moved = {
        let mut view = CatalogView::parse(&bytes).unwrap().at_epoch(2030.0);
        view.aberrate(Vec3::new(1e-4, -3e-5, 2e-5));
        view
    };
    let mut decoded = onboard.at_epoch(2030.0);
    decoded.aberrate(Vec3::new(1e-4, -3e-5, 2e-5));
    for (index, star) in decoded.stars().iter().enumerate() {
        assert_eq!(moved.star(index), Some(*star), "star {index}");
    }

    let watched = Watched {
        view: moved,
        resolved: Cell::new(0),
        gathers: Cell::new(0),
    };
    let solver = SolverConfig::default();
    let mut scratch = Scratch::growing();
    let mut rng = Rng::new(99);
    let (mut frames, mut in_field) = (0usize, 0usize);
    for _ in 0..40 {
        let attitude = rng.unit_quat().to_matrix();
        let image = simulate(
            decoded.stars(),
            &attitude,
            &camera,
            &SensorModel::default(),
            rng.next_u64(),
        )
        .unwrap();
        let frame = Frame::new(image.width, image.height, &image.pixels).unwrap();
        let expected = solve_frame(&frame, &camera, &index, &decoded, &solver).unwrap();
        let found =
            solve_frame_in(&frame, &camera, &index, &watched, &solver, &mut scratch).unwrap();
        assert_eq!(
            found.lis.fit.map(|fit| bits(fit.q)),
            expected.lis.solution.as_ref().map(|s| bits(s.q))
        );
        if found.lis.fit.is_some() {
            frames += 1;
            let reach =
                camera.half_diagonal() + 4.0 * solver.match_radius_px * camera.pixel_scale();
            in_field += decoded
                .stars()
                .iter()
                .filter(|s| s.dir.angle_to(attitude.r2) <= reach)
                .count();
        }
    }
    assert!(frames >= 38);
    let per_gather = watched.resolved.get() as f64 / watched.gathers.get() as f64;
    let field = in_field as f64 / frames as f64;
    println!(
        "catalog read in place: {} stars, {:.0} in the field on average, {:.1} worked out per gathering over {} gatherings",
        onboard.len(),
        field,
        per_gather,
        watched.gathers.get()
    );
    // The pyramid's four stars and the matched ones are read once more
    // each, for the first fit and the weighted refit.
    assert!(per_gather < 2.5 * field, "{per_gather} against {field}");
    assert!(per_gather < 0.1 * onboard.len() as f64);
}

#[test]
fn lent_memory_solves_without_the_allocator_and_to_the_same_bits() {
    let sky = Catalog::parse(SKY).unwrap();
    println!("| Frame | Working memory lent (kB) | Allocations per frame | Bits equal to the heap path |");
    println!("|---|---|---|---|");
    for size in [512u32, 1024, 2048] {
        let bytes = compare(&sky, size, None, false);
        println!(
            "| {size} x {size} | {:.0} | 0 | yes |",
            bytes as f64 / 1000.0
        );
    }
    compare(&sky, 1024, Some(Vec3::new(21.0, -17.0, 9.0)), false);
    compare(&sky, 1024, None, true);
    stars_are_resolved_only_near_the_field(&sky);
}

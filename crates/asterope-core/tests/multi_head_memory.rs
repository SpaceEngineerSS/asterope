//! Joining heads and running the extended filter ask the allocator for
//! nothing.
//!
//! One test only: the counts are those of the whole process.

use std::alloc::{GlobalAlloc, Layout, System};
use std::sync::atomic::{AtomicUsize, Ordering::Relaxed};

use asterope_core::camera::Camera;
use asterope_core::catalog::Catalog;
use asterope_core::filter::GyroNoise;
use asterope_core::filterx::{AttitudeFilterX, FilterNoise, FilterStart};
use asterope_core::flight::StarTracker;
use asterope_core::math::{Mat3, Quat, Vec3, DEG};
use asterope_core::multihead::{Head, HeadStatus, MultiHeadTracker};
use asterope_core::orbit::Exclusion;
use asterope_core::rng::Rng;
use asterope_core::scratch::{Scratch, ScratchMemory};
use asterope_core::sim::{simulate, SensorModel};
use asterope_core::streak::matched_filter;

struct Counting;

static COUNT: AtomicUsize = AtomicUsize::new(0);

unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        COUNT.fetch_add(1, Relaxed);
        unsafe { System.alloc(layout) }
    }

    unsafe fn dealloc(&self, pointer: *mut u8, layout: Layout) {
        unsafe { System.dealloc(pointer, layout) };
    }
}

#[global_allocator]
static ALLOCATOR: Counting = Counting;

const SKY: &[u8] = asterope_catalog::HIP65;
const CATALOG: &[u8] = include_bytes!("../../../data/flight-14deg.astc");
const INDEX: &[u8] = include_bytes!("../../../data/flight-14deg.asti");

#[test]
fn two_heads_and_the_filter_allocate_nothing() {
    let sky = Catalog::parse(SKY).unwrap();
    let camera = Camera::from_fov(1024, 1024, 14.0 * DEG).unwrap();
    let mounts = [
        Quat::IDENTITY,
        Quat::from_matrix(&Mat3::from_cols(Vec3::Y, Vec3::Z, Vec3::X)).unwrap(),
    ];
    let head = |mount: Quat| Head {
        tracker: StarTracker::in_place(camera, CATALOG, INDEX).unwrap(),
        mount,
        exclusion: Exclusion {
            sun: 30.0 * DEG,
            earth_limb: 20.0 * DEG,
            moon: 10.0 * DEG,
        },
    };
    let mut multi = MultiHeadTracker::<2>::new(mounts.map(head)).unwrap();
    let tracker = &multi.head(0).unwrap().tracker;
    let limits = tracker.limits();
    let detect = tracker.solver().detect;
    let mut memory = ScratchMemory::new(&tracker.scratch_layout(&limits));
    let mut scratch = Scratch::from_parts(memory.parts(), 1024, 1024, &detect, &limits).unwrap();

    let truth = Rng::new(8).unit_quat();
    let frames: Vec<Vec<u16>> = mounts
        .iter()
        .enumerate()
        .map(|(index, mount)| {
            let attitude = mount.to_matrix().transpose().mul(&truth.to_matrix());
            simulate(
                sky.stars(),
                &attitude,
                &camera,
                &SensorModel::default(),
                60 + index as u64,
            )
            .unwrap()
            .pixels
        })
        .collect();
    let mut gathered = vec![0u16; frames[0].len()];
    let start = FilterStart {
        attitude_sigma: 1.0e-4,
        bias_sigma: 1.0e-5,
        scale_sigma: Some(1.0e-3),
        mounting_sigma: Some(1.0e-4),
        heads: 2,
    };
    let noise = FilterNoise {
        gyro: GyroNoise {
            angle_random_walk: 2.9e-6,
            rate_random_walk: 8.0e-9,
        },
        scale_walk: 8.3e-7,
        mounting_walk: 1.6e-6,
    };

    let before = COUNT.load(Relaxed);
    let mut used = 0;
    for step in 0..3 {
        let time = 0.2 * f64::from(step);
        for (index, pixels) in frames.iter().enumerate() {
            multi.observe_in(index, pixels, time, &mut scratch).unwrap();
        }
        let fix = multi.fuse(time);
        used += fix.heads.iter().filter(|s| **s == HeadStatus::Used).count();
        let mut filter = AttitudeFilterX::new(fix.attitude.unwrap(), &start, noise).unwrap();
        filter.propagate(Vec3::new(1.0e-3, 0.0, 0.0), 0.1);
        filter.propagate(Vec3::new(-1.0e-3, 0.0, 0.0), 0.1);
        for head in 0..2 {
            let (measured, covariance) = multi.head_fix(head).unwrap();
            filter.update(head, measured, &covariance, 30.0).unwrap();
        }
    }
    let view = asterope_core::detect::Frame::new(1024, 1024, &frames[0]).unwrap();
    matched_filter(&view, (18.0, 7.0), &mut gathered).unwrap();
    let allocations = COUNT.load(Relaxed) - before;

    println!(
        "three attitudes of two heads, the filter and a gathered frame: {allocations} allocations"
    );
    assert_eq!(used, 6);
    assert_eq!(allocations, 0);
}

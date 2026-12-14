//! The flight path on an emulated Cortex-M7.
//!
//! `examples/embedded` shows that the tracker links without an operating
//! system. This image goes one step further and runs: it starts on the bare
//! processor that QEMU models as the Arm MPS2 board (AN500), solves two
//! frames kept in memory, the first by a search and the second by
//! tracking, and reports through the debugger's semihosting
//! channel
//!
//! - whether each quaternion equals, bit for bit, the one the build machine
//!   computed for the same frame,
//! - how many instructions each frame took,
//! - how much heap and stack were in use at the most.
//!
//! `node run.mjs` builds it, runs it and prints the table. An emulator
//! counts instructions; it does not model caches, memory wait states or a
//! real clock, so none of this is a timing on hardware.
//!
//! `node run.mjs --lent` builds the image without the `heap` feature and
//! with `lent`: no allocator is linked, the tracker is built through the C
//! interface in a buffer set aside at link time, and both tables are read
//! where they lie. The bits have to be the same.
//!
//! `node run.mjs --stages` also prints what the parts of a frame cost.

#![no_std]
#![no_main]

#[cfg(feature = "heap")]
extern crate alloc;

#[cfg(feature = "heap")]
use core::alloc::{GlobalAlloc, Layout};
use core::arch::asm;
use core::cell::UnsafeCell;
use core::fmt::{self, Write};
#[cfg(feature = "heap")]
use core::panic::PanicInfo;
use core::ptr::{addr_of, addr_of_mut, read_volatile, write_volatile};
#[cfg(feature = "heap")]
use core::sync::atomic::AtomicUsize;
use core::sync::atomic::{AtomicU32, Ordering};

#[cfg(feature = "heap")]
use asterope_core::camera::Camera;
#[cfg(feature = "heap")]
use asterope_core::flight::StarTracker;
#[cfg(feature = "heap")]
use asterope_core::math::DEG;
#[cfg(feature = "heap")]
use asterope_core::track::TrackEvent;

include!(concat!(env!("OUT_DIR"), "/expected.rs"));

static CATALOG: &[u8] = include_bytes!("../../../data/flight-14deg.astc");
static INDEX: &[u8] = include_bytes!("../../../data/flight-14deg.asti");
#[cfg(feature = "heap")]
static PATTERNS: &[u8] = include_bytes!(concat!(env!("OUT_DIR"), "/patterns.astp"));
#[cfg(feature = "heap")]
include!(concat!(env!("OUT_DIR"), "/pattern.rs"));

const WIDTH: usize = 1024;
const HEIGHT: usize = 1024;
const FRAME_BYTES: usize = WIDTH * HEIGHT * 2;

/// 16-bit pixels on a 4-byte boundary.
#[repr(C, align(4))]
struct Pixels([u8; FRAME_BYTES]);

/// One frame beside the code, one loaded into RAM, where a camera would
/// deliver it: together they fill what the board has.
#[link_section = ".frames"]
#[used]
static FIRST_FRAME: Pixels = Pixels(*include_bytes!(concat!(env!("OUT_DIR"), "/frame0.bin")));
#[link_section = ".ramframes"]
#[used]
static SECOND_FRAME: Pixels = Pixels(*include_bytes!(concat!(env!("OUT_DIR"), "/frame1.bin")));

/// The decoded catalog, 426 kB, and everything one frame allocates: the
/// arena gives nothing back before the frame is done, so it has to hold
/// the sum, about 1 MB.
#[cfg(feature = "heap")]
const HEAP_BYTES: usize = 1792 << 10;

/// The frame arena of `examples/embedded`, with the highest level kept.
#[cfg(feature = "heap")]
struct Heap {
    memory: UnsafeCell<[u8; HEAP_BYTES]>,
    used: AtomicUsize,
    floor: AtomicUsize,
    peak: AtomicUsize,
}

// SAFETY: one thread of execution; the only interrupt does not allocate.
#[cfg(feature = "heap")]
unsafe impl Sync for Heap {}

#[cfg(feature = "heap")]
unsafe impl GlobalAlloc for Heap {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        let start = self
            .used
            .load(Ordering::Relaxed)
            .next_multiple_of(layout.align());
        let end = start.saturating_add(layout.size());
        if end > HEAP_BYTES {
            return core::ptr::null_mut();
        }
        self.used.store(end, Ordering::Relaxed);
        self.peak.fetch_max(end, Ordering::Relaxed);
        // SAFETY: `start..end` lies inside the heap array and is handed out once.
        unsafe { self.memory.get().cast::<u8>().add(start) }
    }

    unsafe fn dealloc(&self, _: *mut u8, _: Layout) {}
}

#[cfg(feature = "heap")]
#[global_allocator]
static HEAP: Heap = Heap {
    memory: UnsafeCell::new([0; HEAP_BYTES]),
    used: AtomicUsize::new(0),
    floor: AtomicUsize::new(0),
    peak: AtomicUsize::new(0),
};

extern "C" {
    static __stack_top: u32;
    static __stack_limit: u32;
    static mut __data_start: u32;
    static mut __data_end: u32;
    static __data_load: u32;
    static mut __bss_start: u32;
    static mut __bss_end: u32;
}

#[repr(C)]
union Vector {
    handler: unsafe extern "C" fn(),
    address: *const u32,
    reserved: usize,
}

// SAFETY: the table is read by the processor only.
unsafe impl Sync for Vector {}

unsafe extern "C" fn fault() {
    semihost(0x04, c"fault\n".as_ptr() as usize);
    exit(1)
}

/// Initial stack pointer, reset and exception handlers, as the processor
/// expects them at address zero.
#[link_section = ".vectors"]
#[used]
static VECTORS: [Vector; 16] = [
    Vector {
        address: addr_of!(__stack_top),
    },
    Vector { handler: Reset },
    Vector { handler: fault },
    Vector { handler: fault },
    Vector { handler: fault },
    Vector { handler: fault },
    Vector { handler: fault },
    Vector { reserved: 0 },
    Vector { reserved: 0 },
    Vector { reserved: 0 },
    Vector { reserved: 0 },
    Vector { handler: fault },
    Vector { handler: fault },
    Vector { reserved: 0 },
    Vector { handler: fault },
    Vector { handler: SysTick },
];

const SYSTICK_CONTROL: *mut u32 = 0xE000_E010 as *mut u32;
const SYSTICK_RELOAD: *mut u32 = 0xE000_E014 as *mut u32;
const SYSTICK_VALUE: *mut u32 = 0xE000_E018 as *mut u32;
const COPROCESSOR_ACCESS: *mut u32 = 0xE000_ED88 as *mut u32;
const SYSTICK_SPAN: u32 = 0x00FF_FFFF;
const STACK_PAINT: u32 = 0xA57E_209E;

static WRAPS: AtomicU32 = AtomicU32::new(0);

#[no_mangle]
unsafe extern "C" fn SysTick() {
    WRAPS.fetch_add(1, Ordering::Relaxed);
}

/// Processor clock ticks since `restart_clock`.
fn ticks() -> u64 {
    loop {
        let before = WRAPS.load(Ordering::Relaxed);
        // SAFETY: a read of a memory-mapped timer register.
        let value = unsafe { read_volatile(SYSTICK_VALUE) };
        if WRAPS.load(Ordering::Relaxed) == before {
            return u64::from(before) * u64::from(SYSTICK_SPAN + 1)
                + u64::from(SYSTICK_SPAN - value);
        }
    }
}

fn restart_clock() {
    // SAFETY: writes to the timer's own registers.
    unsafe {
        write_volatile(SYSTICK_CONTROL, 0);
        write_volatile(SYSTICK_RELOAD, SYSTICK_SPAN);
        write_volatile(SYSTICK_VALUE, 0);
        WRAPS.store(0, Ordering::Relaxed);
        write_volatile(SYSTICK_CONTROL, 0b111);
    }
}

/// A semihosting request to the debugger (here, the emulator).
fn semihost(operation: usize, argument: usize) -> usize {
    let result: usize;
    // SAFETY: the breakpoint is taken by the emulator, which reads r0 and r1
    // and returns in r0.
    unsafe {
        asm!("bkpt #0xab", inout("r0") operation => result, in("r1") argument);
    }
    result
}

fn exit(code: usize) -> ! {
    let block = [0x20026usize, code];
    semihost(0x20, block.as_ptr() as usize);
    loop {}
}

struct Console;

impl Write for Console {
    fn write_str(&mut self, text: &str) -> fmt::Result {
        let mut buffer = [0u8; 96];
        for chunk in text.as_bytes().chunks(buffer.len() - 1) {
            buffer[..chunk.len()].copy_from_slice(chunk);
            buffer[chunk.len()] = 0;
            semihost(0x04, buffer.as_ptr() as usize);
        }
        Ok(())
    }
}

/// A loop of exactly three instructions a turn, to learn how many
/// instructions the emulator runs to a clock tick.
#[inline(never)]
fn calibration_loop(turns: u32) {
    // SAFETY: the loop only counts a register down.
    unsafe {
        asm!("2:", "subs {n}, {n}, #1", "nop", "bne 2b", n = inout(reg) turns => _);
    }
}

fn stack_in_use() -> usize {
    // SAFETY: the stack region is ours, and painted at reset.
    unsafe {
        let mut word = addr_of!(__stack_limit);
        let top = addr_of!(__stack_top);
        while word < top && read_volatile(word) == STACK_PAINT {
            word = word.add(1);
        }
        top as usize - word as usize
    }
}

fn frame(index: usize) -> &'static [u16] {
    let pixels = if index == 0 {
        &FIRST_FRAME
    } else {
        &SECOND_FRAME
    };
    // SAFETY: little-endian 16-bit pixels in a static aligned to four bytes.
    unsafe { core::slice::from_raw_parts(pixels.0.as_ptr().cast::<u16>(), WIDTH * HEIGHT) }
}

/// Everything the tracker of the `lent` image uses beside the stack: the
/// tracker itself and the working memory of a frame.
#[cfg(not(feature = "heap"))]
const ARENA_BYTES: usize = 1536 << 10;

#[cfg(not(feature = "heap"))]
#[repr(C, align(8))]
struct Arena(UnsafeCell<[u8; ARENA_BYTES]>);

// SAFETY: one thread of execution, and the tracker is the arena's only user.
#[cfg(not(feature = "heap"))]
unsafe impl Sync for Arena {}

#[cfg(not(feature = "heap"))]
static ARENA: Arena = Arena(UnsafeCell::new([0; ARENA_BYTES]));

/// The two frames through the C interface, in the arena and without an
/// allocator.
#[cfg(not(feature = "heap"))]
fn run() -> Result<bool, fmt::Error> {
    use asterope_ffi::{
        asterope_tracker_init, asterope_tracker_scrub, asterope_tracker_size,
        asterope_tracker_update, AsteropeCamera, AsteropeEvent, AsteropeFix, AsteropeStatus,
    };

    let mut out = Console;
    restart_clock();
    calibration_loop(3_000_000);
    let per_tick = 9_000_000.0 / ticks() as f64;
    writeln!(out, "instructions per clock tick: {per_tick:.3}")?;

    let camera = AsteropeCamera {
        width: WIDTH as u32,
        height: HEIGHT as u32,
        fov_x_deg: 14.0,
        k1: 0.0,
        k2: 0.0,
        k3: 0.0,
        p1: 0.0,
        p2: 0.0,
        equidistant: 0,
    };
    let mut needed = 0usize;
    let mut tracker = core::ptr::null_mut();
    // SAFETY: the tables are statics, the arena is used by nothing else and
    // is aligned to eight bytes.
    let status = unsafe {
        asterope_tracker_size(
            &camera,
            CATALOG.as_ptr(),
            CATALOG.len(),
            INDEX.as_ptr(),
            INDEX.len(),
            &mut needed,
        );
        asterope_tracker_init(
            ARENA.0.get().cast(),
            ARENA_BYTES,
            &camera,
            CATALOG.as_ptr(),
            CATALOG.len(),
            INDEX.as_ptr(),
            INDEX.len(),
            &mut tracker,
        )
    };
    writeln!(
        out,
        "tracker memory: {needed} bytes of {ARENA_BYTES} set aside, no allocator"
    )?;
    if status != AsteropeStatus::Ok {
        writeln!(out, "the tracker could not be set up")?;
        return Ok(false);
    }

    let mut all_equal = true;
    for (index, expected) in EXPECTED.iter().enumerate() {
        let pixels = frame(index);
        let mut fix = AsteropeFix {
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
        };
        restart_clock();
        // SAFETY: a live tracker and a whole frame.
        let status = unsafe {
            asterope_tracker_update(tracker, pixels.as_ptr(), pixels.len(), FRAME_PERIOD, &mut fix)
        };
        let instructions = ticks() as f64 * per_tick;
        let event = match (status, fix.event) {
            (AsteropeStatus::Ok, AsteropeEvent::Acquired) => "acquired",
            (AsteropeStatus::Ok, AsteropeEvent::Tracked) => "tracked",
            (AsteropeStatus::Ok, AsteropeEvent::Coasting) => "coasting",
            (AsteropeStatus::Ok, AsteropeEvent::Lost) => "lost",
            _ => "error",
        };
        let equal = fix.solved != 0 && fix.q.map(f64::to_bits) == *expected;
        all_equal &= equal;
        writeln!(
            out,
            "frame {index}: {event}, bits equal: {equal}, instructions: {instructions:.0}, heap: 0 bytes, stack: {} bytes",
            stack_in_use()
        )?;
    }
    restart_clock();
    // SAFETY: a live tracker.
    let status = unsafe { asterope_tracker_scrub(tracker) };
    let instructions = ticks() as f64 * per_tick;
    writeln!(
        out,
        "scrub of {} bytes of tables: {}, instructions: {instructions:.0}",
        CATALOG.len() + INDEX.len(),
        if status == AsteropeStatus::Ok { "clean" } else { "changed" }
    )?;
    Ok(all_equal && status == AsteropeStatus::Ok)
}

#[cfg(feature = "heap")]
fn run() -> Result<bool, fmt::Error> {
    let mut out = Console;
    restart_clock();
    calibration_loop(3_000_000);
    let per_tick = 9_000_000.0 / ticks() as f64;
    writeln!(out, "instructions per clock tick: {per_tick:.3}")?;

    let Ok(mut tracker) = Camera::from_fov(WIDTH as u32, HEIGHT as u32, 14.0 * DEG)
        .and_then(|camera| StarTracker::from_bytes(camera, CATALOG, INDEX))
    else {
        writeln!(out, "the tracker could not be set up")?;
        return Ok(false);
    };
    HEAP.floor
        .store(HEAP.used.load(Ordering::Relaxed), Ordering::Relaxed);
    writeln!(
        out,
        "heap after start-up: {} bytes",
        HEAP.floor.load(Ordering::Relaxed)
    )?;

    #[cfg(feature = "stages")]
    {
        stages(&mut out, &tracker, per_tick)?;
        HEAP.used
            .store(HEAP.floor.load(Ordering::Relaxed), Ordering::Relaxed);
    }

    let mut all_equal = true;
    for (index, expected) in EXPECTED.iter().enumerate() {
        HEAP.peak
            .store(HEAP.floor.load(Ordering::Relaxed), Ordering::Relaxed);
        restart_clock();
        let fix = tracker.update(frame(index), FRAME_PERIOD);
        let instructions = ticks() as f64 * per_tick;
        HEAP.used
            .store(HEAP.floor.load(Ordering::Relaxed), Ordering::Relaxed);
        let (event, bits) = match fix {
            Ok(fix) => (
                match fix.event {
                    TrackEvent::Acquired => "acquired",
                    TrackEvent::Tracked => "tracked",
                    TrackEvent::Coasting => "coasting",
                    TrackEvent::Lost => "lost",
                },
                fix.attitude()
                    .map(|q| [q.x.to_bits(), q.y.to_bits(), q.z.to_bits(), q.w.to_bits()]),
            ),
            Err(_) => ("error", None),
        };
        let equal = bits == Some(*expected);
        all_equal &= equal;
        writeln!(
            out,
            "frame {index}: {event}, bits equal: {equal}, instructions: {instructions:.0}, heap: {} bytes, stack: {} bytes",
            HEAP.peak.load(Ordering::Relaxed) - HEAP.floor.load(Ordering::Relaxed),
            stack_in_use()
        )?;
    }

    // The same frames through a table of four-star patterns, in lent
    // memory, each by a search. The heap is given back first.
    drop(tracker);
    HEAP.used.store(0, Ordering::Relaxed);
    all_equal &= patterns(&mut out, per_tick)?;
    Ok(all_equal)
}

/// Solves both frames through the pattern table and compares the digest
/// of the attitudes with the recorded one (`data/parity/pattern.txt`).
#[cfg(feature = "heap")]
fn patterns(out: &mut Console, per_tick: f64) -> Result<bool, fmt::Error> {
    use asterope_core::scratch::{Scratch, ScratchMemory};

    let Ok(camera) = Camera::from_fov(WIDTH as u32, HEIGHT as u32, 14.0 * DEG) else {
        return Ok(false);
    };
    let Ok(tracker) = StarTracker::in_place(camera, CATALOG, PATTERNS) else {
        writeln!(out, "the pattern table could not be opened")?;
        return Ok(false);
    };
    let limits = tracker.limits();
    let mut memory = ScratchMemory::new(&tracker.scratch_layout(&limits));
    let Ok(mut scratch) = Scratch::from_parts(
        memory.parts(),
        camera.width,
        camera.height,
        &tracker.solver().detect,
        &limits,
    ) else {
        return Ok(false);
    };
    let mut hash = 0xCBF2_9CE4_8422_2325u64;
    let mut feed = |value: u64| {
        for byte in value.to_le_bytes() {
            hash ^= u64::from(byte);
            hash = hash.wrapping_mul(0x0000_0100_0000_01B3);
        }
    };
    for index in 0..FRAMES {
        restart_clock();
        let fix = tracker.solve_in(frame(index), &mut scratch);
        let instructions = ticks() as f64 * per_tick;
        let Some(q) = fix.ok().and_then(|fix| fix.attitude()) else {
            writeln!(out, "pattern table, frame {index}: not solved")?;
            return Ok(false);
        };
        for value in [q.x, q.y, q.z, q.w] {
            feed(value.to_bits());
        }
        feed(scratch.matches().len() as u64);
        writeln!(
            out,
            "pattern table, frame {index}: solved, instructions: {instructions:.0}"
        )?;
    }
    let equal = hash == PATTERN_DIGEST;
    writeln!(
        out,
        "pattern table of {} bytes: digest {hash:016x}, equal to the recorded one: {equal}",
        PATTERNS.len()
    )?;

    // The two frames as two heads, the extended filter and the trail
    // filter; then an orbit from its element set.
    restart_clock();
    let fused = asterope_core::parity::fusion_digest(
        camera,
        CATALOG,
        PATTERNS,
        [frame(0), frame(1)],
        asterope_core::math::Vec3::new(0.2 * DEG, -0.1 * DEG, 0.3 * DEG),
        FRAME_PERIOD,
        &mut scratch,
    );
    let instructions = ticks() as f64 * per_tick;
    let fused_equal = fused == Ok(FUSION_DIGEST);
    writeln!(
        out,
        "two heads, filter and trails: digest {:016x}, equal to the recorded one: {fused_equal}, instructions: {instructions:.0}",
        fused.unwrap_or(0)
    )?;
    restart_clock();
    let orbit = asterope_core::parity::sgp4_digest();
    let instructions = ticks() as f64 * per_tick;
    let orbit_equal = orbit == Ok(SGP4_DIGEST);
    writeln!(
        out,
        "sgp4: digest {:016x}, equal to the recorded one: {orbit_equal}, instructions: {instructions:.0}",
        orbit.unwrap_or(0)
    )?;
    Ok(equal && fused_equal && orbit_equal)
}

/// Instructions of the parts of one frame: the background mesh, the
/// segmentation into blobs, the centroids, and the search for the attitude.
#[cfg(feature = "stages")]
fn stages(out: &mut Console, tracker: &StarTracker, per_tick: f64) -> fmt::Result {
    use asterope_core::detect::{background_in, detect_in, DetectConfig, Frame};
    use asterope_core::scratch::Scratch;

    let Ok(image) = Frame::new(WIDTH as u32, HEIGHT as u32, frame(0)) else {
        return Ok(());
    };
    let settings = tracker.solver().detect;
    let mut scratch = Scratch::growing();
    let mut time = |work: &mut dyn FnMut(&mut Scratch)| {
        restart_clock();
        work(&mut scratch);
        ticks() as f64 * per_tick
    };
    // Twice, so that the second run finds its memory already there.
    for _ in 0..2 {
        let mesh = time(&mut |s| {
            let _ = background_in(&image, &settings, s);
        });
        // No blob is bright enough to be measured: the mesh and the
        // segmentation alone.
        let blind = DetectConfig {
            peak_sigma: 1e30,
            ..settings
        };
        let segmented = time(&mut |s| {
            let _ = detect_in(&image, &blind, s);
        });
        let detected = time(&mut |s| {
            let _ = detect_in(&image, &settings, s);
        });
        let solved = time(&mut |s| {
            let _ = tracker.solve_in(frame(0), s);
        });
        writeln!(
            out,
            "stages: mesh {mesh:.0}, segmentation {:.0}, centroids {:.0}, identification {:.0}",
            segmented - mesh,
            detected - segmented,
            solved - detected
        )?;
    }

    // The same search with the catalog read where it lies instead of
    // decoded: what working each star out on the way costs.
    let placed = Camera::from_fov(WIDTH as u32, HEIGHT as u32, 14.0 * DEG)
        .and_then(|camera| StarTracker::in_place(camera, CATALOG, INDEX));
    if let Ok(placed) = placed {
        let settings = placed.solver().detect;
        let detected = time(&mut |s| {
            let _ = detect_in(&image, &settings, s);
        });
        let solved = time(&mut |s| {
            let _ = placed.solve_in(frame(0), s);
        });
        writeln!(
            out,
            "identification with the catalog read in place: {:.0}",
            solved - detected
        )?;
    }
    Ok(())
}

/// Where the processor starts: enable the floating-point unit, set up the
/// memory a Rust program expects, paint the stack, and go.
#[no_mangle]
unsafe extern "C" fn Reset() {
    // SAFETY: start-up code, the only thing running.
    unsafe {
        write_volatile(
            COPROCESSOR_ACCESS,
            read_volatile(COPROCESSOR_ACCESS) | (0xF << 20),
        );
        asm!("dsb", "isb");
        let mut source = addr_of!(__data_load);
        let mut target = addr_of_mut!(__data_start);
        while target < addr_of_mut!(__data_end) {
            write_volatile(target, read_volatile(source));
            target = target.add(1);
            source = source.add(1);
        }
        let mut word = addr_of_mut!(__bss_start);
        while word < addr_of_mut!(__bss_end) {
            write_volatile(word, 0);
            word = word.add(1);
        }
        let here: u32 = 0;
        let mut word = addr_of!(__stack_limit) as *mut u32;
        while (word as usize) + 256 < addr_of!(here) as usize {
            write_volatile(word, STACK_PAINT);
            word = word.add(1);
        }
    }
    main()
}

#[inline(never)]
fn main() -> ! {
    match run() {
        Ok(true) => exit(0),
        _ => exit(1),
    }
}

// Without the heap the C library is linked, and it brings the handler.
#[cfg(feature = "heap")]
#[panic_handler]
fn panic(_: &PanicInfo) -> ! {
    semihost(0x04, c"panic\n".as_ptr() as usize);
    exit(1)
}

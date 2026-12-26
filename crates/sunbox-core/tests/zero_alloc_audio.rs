//! Verifies ZERO heap allocations occur inside the audio render loop (`render_stereo`,
//! `SpmpVco::step_host`, `AnalogVoice::step_all`, `LfoCoProc::step_sample`, `Pic17c44`,
//! `Tms320c25`) — required for `nih_plug`'s `assert_process_allocs` safety check.

use std::alloc::{GlobalAlloc, Layout, System};
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};

use sunbox_core::SunboxEngine;
use sunbox_core::lfo::LfoCoProc;
use sunbox_core::loader::{FirmwareImage, discover_local_firmware};
use sunbox_core::vco::{Circuit, SILENT_PAIR, SpmpKernel, SpmpVco};
use sunbox_core::voice::{AnalogVoice, Feed, FilterBank};

struct CountingAlloc;

static COUNTING: AtomicBool = AtomicBool::new(false);
static ALLOCS: AtomicUsize = AtomicUsize::new(0);

unsafe impl GlobalAlloc for CountingAlloc {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        if COUNTING.load(Ordering::Relaxed) {
            ALLOCS.fetch_add(1, Ordering::Relaxed);
        }
        unsafe { System.alloc(layout) }
    }

    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        unsafe { System.dealloc(ptr, layout) }
    }

    unsafe fn realloc(&self, ptr: *mut u8, layout: Layout, new_size: usize) -> *mut u8 {
        if COUNTING.load(Ordering::Relaxed) {
            ALLOCS.fetch_add(1, Ordering::Relaxed);
        }
        unsafe { System.realloc(ptr, layout, new_size) }
    }
}

#[global_allocator]
static GLOBAL: CountingAlloc = CountingAlloc;

#[test]
fn audio_hot_path_performs_zero_heap_allocations() {
    // 1. Always verify standalone SpmpVco (including wraps, PWM edges, hard sync),
    //    AnalogVoice, and LfoCoProc with zero allocations (even when firmware is absent in CI).
    let mut vco1 = SpmpVco::new(44_100.0, Circuit::SUNBOX, 1);
    let mut vco2 = SpmpVco::new(44_100.0, Circuit::SUNBOX, 1);
    let mut kernel = SpmpKernel::default();
    let mut cards = std::array::from_fn(|v| AnalogVoice::new(v, 44_100.0));
    let mut filters = FilterBank::new(&cards);
    cards[0].write_mmio(2, 0xC000); // both gates
    cards[1].set_fast_modulation(true);
    cards[1].write_mmio(5, 0xFEFC); // VCO 1 and 2 through routing element 1: fast steps
    cards[1].write_mmio(2, 0xC000);
    let feed = |_| Feed {
        rco: [[0.1; 4], [-0.1; 4]],
        ..Feed::default()
    };
    let mut lfo = LfoCoProc::new();

    ALLOCS.store(0, Ordering::SeqCst);
    COUNTING.store(true, Ordering::SeqCst);
    let mut acc = 0.0f64;
    for i in 0..4_410u32 {
        // Sweep 110 Hz -> 2,400 Hz with a moving pulse width
        let freq = 110.0 + f64::from(i) * 0.52;
        let pw = 0.2 + 0.6 * (f64::from(i) / 4_410.0);
        let mut mix = SILENT_PAIR;
        vco1.step_host(freq, pw, true, true, None, 1.0, &mut mix);
        vco2.step_host(
            freq * 1.5,
            pw,
            true,
            true,
            Some(&vco1.sync_out),
            1.0,
            &mut mix,
        );
        let (first, second) = kernel.push_pair(&mix);
        acc += first + second;
        lfo.step_sample(1.0 / 44_100.0);
        let (left, right) = AnalogVoice::step_all(&mut cards, &mut filters, &mut 0xFF, feed);
        acc += left + right;
    }
    COUNTING.store(false, Ordering::SeqCst);
    let standalone_allocs = ALLOCS.load(Ordering::SeqCst);
    assert!(acc.is_finite());
    assert_eq!(
        standalone_allocs, 0,
        "Standalone audio DSP hot path allocated {standalone_allocs} times!"
    );

    // 2. Full pure-silicon engine test with unmodified SUNOS_202.MID (if present locally).
    let Some(path) = discover_local_firmware() else {
        return;
    };
    let fw = FirmwareImage::from_file(&path).expect("load SUNOS_202.MID");
    let mut eng = SunboxEngine::new(44_100.0);
    eng.load_firmware(&fw).expect("boot");

    let mut bl = [0.0f32; 256];
    let mut br = [0.0f32; 256];

    ALLOCS.store(0, Ordering::SeqCst);
    COUNTING.store(true, Ordering::SeqCst);

    // 8-voice chord spanning low + high range (> 1200 Hz) + live CCs + Note Off release
    let notes: [u8; 8] = [48, 55, 60, 64, 67, 72, 84, 96];
    for &n in &notes {
        eng.note_on(0, n, 110);
    }
    eng.control_change(0, 14, 100);
    eng.control_change(0, 15, 64);
    eng.control_change(0, 88, 5); // VCO 1 Saw -> Pulse
    for block in 0..80 {
        if block == 40 {
            eng.control_change(0, 14, 40);
            eng.control_change(0, 26, 30);
        }
        if block == 60 {
            for &n in &notes {
                eng.note_off(0, n, 0);
            }
        }
        eng.render_stereo(&mut bl, &mut br);
    }

    COUNTING.store(false, Ordering::SeqCst);
    let engine_allocs = ALLOCS.load(Ordering::SeqCst);
    assert_eq!(
        engine_allocs, 0,
        "SunboxEngine::render_stereo allocated {engine_allocs} times during polyphonic playback!"
    );
}

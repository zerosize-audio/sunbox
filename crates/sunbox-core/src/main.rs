//! Reproducible release benchmark & profiler for `sunbox-core`.
//!
//! Usage:
//!   `cargo run --release -p sunbox-core -- --bench`
//!   `cargo run --release -p sunbox-core -- --bench --profile`

#![allow(
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    clippy::cast_precision_loss,
    clippy::items_after_statements
)]

use std::time::Instant;

use sunbox_core::SunboxEngine;
use sunbox_core::loader::{FirmwareImage, discover_local_firmware};
use sunbox_core::vco::{Circuit, SILENT_PAIR, SpmpKernel, SpmpVco};
use sunbox_core::voice::{AnalogVoice, FAST_STEPS, Feed};

fn fnv1a_audio_hash(left: &[f32], right: &[f32]) -> u64 {
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    for (&l, &r) in left.iter().zip(right.iter()) {
        // Quantize to 16-bit PCM for stable cross-optimization audio parity comparison
        let li = (l.clamp(-1.0, 1.0) * 32_767.0).round() as i16;
        let ri = (r.clamp(-1.0, 1.0) * 32_767.0).round() as i16;
        for b in li.to_le_bytes().into_iter().chain(ri.to_le_bytes()) {
            h ^= u64::from(b);
            h = h.wrapping_mul(0x0100_0000_01b3);
        }
    }
    h
}

fn rms(buf: &[f32]) -> f64 {
    if buf.is_empty() {
        return 0.0;
    }
    let sum_sq: f64 = buf.iter().map(|&s| f64::from(s) * f64::from(s)).sum();
    (sum_sq / (buf.len() as f64)).sqrt()
}

fn run_bench(voices: usize, seconds: f64, do_profile: bool) {
    let Some(path) = discover_local_firmware() else {
        eprintln!("ERROR: SUNOS_202.MID not found (place in private-os/ or set SYNTH_FW_PATH)");
        std::process::exit(1);
    };
    let fw = FirmwareImage::from_file(&path).expect("failed to load SUNOS_202.MID");

    let mut eng = SunboxEngine::new(44_100.0);
    let boot = eng.load_firmware(&fw).expect("boot failed");

    // Setup resonant filter + modulation + polyphonic chord
    eng.control_change(0, 14, 110); // Filter cutoff
    eng.control_change(0, 15, 50); // Resonance
    eng.control_change(0, 16, 75); // Filter env amount
    eng.control_change(0, 21, 120); // VCO 1 level
    eng.control_change(0, 22, 110); // VCO 2 level
    eng.control_change(0, 23, 100); // RCO 1 level
    eng.control_change(0, 24, 90); // RCO 2 level
    let notes: &[u8] = &[48, 55, 60, 64, 67, 71, 74, 79];
    for &n in &notes[..voices.min(notes.len())] {
        eng.note_on(0, n, 104);
    }

    let total_frames = (seconds * 44_100.0).round() as usize;
    const BLOCK: usize = 512;
    let mut all_l = vec![0.0f32; total_frames];
    let mut all_r = vec![0.0f32; total_frames];

    let t0 = Instant::now();
    let mut rendered = 0usize;
    let mut step = 0usize;
    let mut max_active = 0usize;
    while rendered < total_frames {
        let n = (total_frames - rendered).min(BLOCK);
        if step.is_multiple_of(8) {
            let phase = (step / 8) % 24;
            let cc14 = if phase < 12 {
                115u8.saturating_sub((phase * 6) as u8)
            } else {
                43u8.saturating_add(((phase - 12) * 6) as u8)
            };
            eng.control_change(0, 14, cc14);
        }
        if rendered >= (total_frames * 7) / 8 && rendered < (total_frames * 7) / 8 + BLOCK {
            for &n in &notes[..voices.min(notes.len())] {
                eng.note_off(0, n, 0);
            }
        }
        eng.render_stereo(
            &mut all_l[rendered..rendered + n],
            &mut all_r[rendered..rendered + n],
        );
        max_active = max_active.max(eng.active_voices());
        rendered += n;
        step += 1;
    }
    let elapsed_s = t0.elapsed().as_secs_f64();
    let realtime_x = seconds / elapsed_s;
    let rms_l = rms(&all_l);
    let rms_r = rms(&all_r);
    let peak_l = all_l.iter().fold(0.0f32, |m, &s| m.max(s.abs()));
    let peak_r = all_r.iter().fold(0.0f32, |m, &s| m.max(s.abs()));
    let hash = fnv1a_audio_hash(&all_l, &all_r);

    println!(
        "[BENCH {voices}v {seconds:.1}s] boot_ms={:.2} wall_ms={:.2} realtime_x={realtime_x:.2} \
         active_voices={max_active} rms_l={rms_l:.5} rms_r={rms_r:.5} peak_l={peak_l:.4} peak_r={peak_r:.4} \
         hash=0x{hash:016X}",
        boot.wall_ms,
        elapsed_s * 1_000.0,
    );

    if do_profile {
        profile_subsystems(&fw, voices);
    }
}

/// Times the VCO section alone: 2 VCOs into 1 kernel, for `steps` samples.
/// Returns the seconds taken and the summed output, which keeps the work from being optimized out.
fn time_vcos(sample_rate_hz: f64, steps: usize) -> (f64, f64) {
    let mut vcos = [
        SpmpVco::new(sample_rate_hz, Circuit::SUNBOX, 1),
        SpmpVco::new(sample_rate_hz, Circuit::SUNBOX, 2),
    ];
    let mut kernel = SpmpKernel::default();
    let mut sink = 0.0;
    let start = Instant::now();
    for _ in 0..steps {
        let mut mix = SILENT_PAIR;
        for vco in &mut vcos {
            vco.step_host(220.0, 0.5, true, false, None, 0.31, &mut mix);
        }
        let (a, b) = kernel.push_pair(&mix);
        sink += a + b;
    }
    (start.elapsed().as_secs_f64(), sink)
}

fn profile_subsystems(fw: &FirmwareImage, voices: usize) {
    let mut eng = SunboxEngine::new(44_100.0);
    eng.load_firmware(fw).expect("boot failed");
    let notes: &[u8] = &[48, 55, 60, 64, 67, 71, 74, 79];
    for &n in &notes[..voices.min(notes.len())] {
        eng.note_on(0, n, 104);
    }
    // Warm up 100ms so voices are sounding
    let mut wl = vec![0.0f32; 4_410];
    let mut wr = vec![0.0f32; 4_410];
    eng.render_stereo(&mut wl, &mut wr);

    let frames = 44_100usize; // 1.0 second
    let sr = 44_100.0f64;
    let dt = 1.0 / sr;
    let pic_per_s = sunbox_core::pic17c44::PIC_FCYC_HZ / sr;
    let rco_per_s = sunbox_core::tms320c25::RCO_NATIVE_RATE_HZ / sr;

    let mut t_pic = 0.0f64;
    let mut t_dsp = 0.0f64;
    let mut t_lfo = 0.0f64;
    let mut t_voices = 0.0f64;

    let mut pic_acc = 0.0f64;
    let mut rco_acc = 0.0f64;
    let mut sink = 0.0f64;

    let dsp_instr_start = eng.bus.dsp.instr_count;
    let dsp_frame_start = eng.bus.dsp.frame_count;
    let pic_instr_start = eng.cpu.instructions;
    let pic_cyc_start = eng.cpu.cycles;

    // Measure in 512-sample chunks to minimize Instant::now() overhead
    for _chunk in 0..(frames / 512) {
        let t0 = Instant::now();
        for _ in 0..512 {
            pic_acc += pic_per_s;
            let todo = pic_acc as u64;
            if todo > 0 {
                pic_acc -= todo as f64;
                eng.cpu.run_cycles(todo, &mut eng.bus);
            }
        }
        t_pic += t0.elapsed().as_secs_f64();

        let t1 = Instant::now();
        for _ in 0..512 {
            rco_acc += rco_per_s;
            while rco_acc >= 1.0 {
                rco_acc -= 1.0;
                eng.bus.dsp.run_one_frame(&eng.bus.wave_flash);
            }
        }
        t_dsp += t1.elapsed().as_secs_f64();

        let t2 = Instant::now();
        for _ in 0..512 {
            eng.bus.lfo.step_sample(dt);
        }
        t_lfo += t2.elapsed().as_secs_f64();

        let t3 = Instant::now();
        for _ in 0..512 {
            let bus = &mut eng.bus;
            let (left, right) =
                AnalogVoice::step_all(&mut bus.voices, &mut bus.filters, &mut 0xFF, |v| Feed {
                    rco: [bus.dsp.dac_out[2 * v], bus.dsp.dac_out[2 * v + 1]]
                        .map(|y| [f64::from(y); FAST_STEPS]),
                    lfo: bus.lfo.voice_outputs(v).into(),
                });
            sink += left + right;
        }
        t_voices += t3.elapsed().as_secs_f64();
    }

    let dsp_instrs = eng.bus.dsp.instr_count - dsp_instr_start;
    let dsp_frames = eng.bus.dsp.frame_count - dsp_frame_start;
    let pic_instrs = eng.cpu.instructions - pic_instr_start;
    let pic_cycs = eng.cpu.cycles - pic_cyc_start;

    let (t_vco, vco_sink) = time_vcos(sr, frames * voices);

    let total = t_pic + t_dsp + t_lfo + t_voices;
    println!(
        "[PROFILE {voices}v 1.0s] total={:.2}ms ({:.2}x RT) | PIC={:.2}ms ({:.1}%, {} inst/{} cyc) | DSP={:.2}ms ({:.1}%, {} inst/{} fr = {:.0}/fr) | LFO={:.2}ms ({:.1}%) | Voices={:.2}ms ({:.1}%, VCO est={:.2}ms) [sink={sink:.1}/{vco_sink:.1}]",
        total * 1e3,
        1.0 / total,
        t_pic * 1e3,
        100.0 * t_pic / total,
        pic_instrs,
        pic_cycs,
        t_dsp * 1e3,
        100.0 * t_dsp / total,
        dsp_instrs,
        dsp_frames,
        dsp_instrs as f64 / dsp_frames.max(1) as f64,
        t_lfo * 1e3,
        100.0 * t_lfo / total,
        t_voices * 1e3,
        100.0 * t_voices / total,
        t_vco * 1e3,
    );
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let do_profile = args.iter().any(|a| a == "--profile");
    let do_bench = args.iter().any(|a| a == "--bench") || args.len() == 1;
    if do_bench {
        run_bench(4, 4.0, do_profile);
        run_bench(8, 4.0, do_profile);
    }
}

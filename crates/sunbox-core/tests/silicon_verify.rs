//! Pure-Silicon Verification Suite for Sunbox (`sunbox-core`).
//!
//! Proves end-to-end execution of the unmodified `SUNOS_202.MID` firmware on emulated
//! Microchip PIC17C44 + Texas Instruments TMS320C25 + CB-SPMP analogue VCOs +
//! 4-pole X-Pole analog VCF + RC envelopes + analog routing matrix.
//!
//! Gracefully skips when `SUNOS_202.MID` is not present (e.g. clean CI checkouts).

#![allow(
    clippy::cast_possible_truncation,
    clippy::cast_precision_loss,
    clippy::cast_sign_loss
)]

use std::time::Instant;

use sunbox_core::loader::{FirmwareImage, discover_local_firmware};
use sunbox_core::voice::cv;
use sunbox_core::{Arpeggiator, SingleEdit, SunboxEngine};

fn load_fw_or_skip() -> Option<FirmwareImage> {
    let Some(path) = discover_local_firmware() else {
        eprintln!("[SKIP] SUNOS_202.MID not found (set SYNTH_FW_PATH or place in private-os/)");
        return None;
    };
    let fw = FirmwareImage::from_file(&path).expect("failed to load SUNOS_202.MID");
    Some(fw)
}

fn rms(buf: &[f32]) -> f64 {
    if buf.is_empty() {
        return 0.0;
    }
    let sum_sq: f64 = buf.iter().map(|&s| f64::from(s) * f64::from(s)).sum();
    (sum_sq / (buf.len() as f64)).sqrt()
}

/// Computes normalized spectral brightness (first-difference RMS / signal RMS; higher = brighter).
fn hf_ratio(buf: &[f32]) -> f64 {
    if buf.len() < 2 {
        return 0.0;
    }
    let sig_rms = rms(buf);
    if sig_rms < 1e-6 {
        return 0.0;
    }
    let diff_sq: f64 = buf
        .windows(2)
        .map(|w| {
            let d = f64::from(w[1] - w[0]);
            d * d
        })
        .sum();
    let diff_rms = (diff_sq / ((buf.len() - 1) as f64)).sqrt();
    diff_rms / sig_rms
}

#[test]
fn firmware_loader_parses_mid_bin_and_zip() {
    let Some(path) = discover_local_firmware() else {
        return;
    };
    let mid_bytes = std::fs::read(&path).expect("read SUNOS_202.MID");
    let fw_mid = FirmwareImage::from_bytes(&mid_bytes).expect("parse .mid");
    assert_eq!(fw_mid.words[0x0000], 0xDB40);
    assert_eq!(fw_mid.header_version, 0x0200);

    // Round-trip as raw 65,024-byte LE `.bin`
    let mut raw_bin = Vec::with_capacity(0x7F00 * 2);
    for &w in &fw_mid.words[..0x7F00] {
        raw_bin.extend_from_slice(&w.to_le_bytes());
    }
    let fw_bin = FirmwareImage::from_bytes(&raw_bin).expect("parse .bin");
    assert_eq!(&fw_bin.words[..0x7F00], &fw_mid.words[..0x7F00]);

    // Round-trip inside a minimal stored `.zip` archive
    let name = b"SUNOS_202.MID";
    let mut zip = Vec::with_capacity(30 + name.len() + mid_bytes.len());
    zip.extend_from_slice(b"PK\x03\x04");
    zip.extend_from_slice(&20u16.to_le_bytes()); // version
    zip.extend_from_slice(&0u16.to_le_bytes()); // flags
    zip.extend_from_slice(&0u16.to_le_bytes()); // method = stored
    zip.extend_from_slice(&0u16.to_le_bytes()); // time
    zip.extend_from_slice(&0u16.to_le_bytes()); // date
    zip.extend_from_slice(&0u32.to_le_bytes()); // crc (unchecked by loader)
    zip.extend_from_slice(&(mid_bytes.len() as u32).to_le_bytes());
    zip.extend_from_slice(&(mid_bytes.len() as u32).to_le_bytes());
    zip.extend_from_slice(&(name.len() as u16).to_le_bytes());
    zip.extend_from_slice(&0u16.to_le_bytes()); // extra len
    zip.extend_from_slice(name);
    zip.extend_from_slice(&mid_bytes);

    let fw_zip = FirmwareImage::from_bytes(&zip).expect("parse .zip");
    assert_eq!(&fw_zip.words[..0x7F00], &fw_mid.words[..0x7F00]);
}

#[test]
fn unmodified_firmware_boots_pic17c44_and_tms320c25() {
    let Some(fw) = load_fw_or_skip() else {
        return;
    };
    let mut eng = SunboxEngine::new(44_100.0);
    let report = eng
        .load_firmware(&fw)
        .expect("unmodified SUNOS_202.MID must boot cleanly on emulated silicon");

    println!(
        "[BOOT] wall_ms={:.2}, pic_cycles={}, emulated_ms={:.1}, panel_ok={}, dsp_running={}, cv_writes={}, lcd={:?}",
        report.wall_ms,
        report.pic_cycles,
        report.emulated_ms,
        report.panel_ok,
        report.dsp_running,
        report.voice0_cv_writes,
        report.lcd_lines
    );

    assert!(eng.is_booted());
    assert!(report.panel_ok, "panel handshake did not complete");
    assert!(report.dsp_running, "TMS320C25 RCO DSP did not start");
    assert!(
        report.voice0_cv_writes >= 32,
        "CV mux scan did not complete"
    );
    assert!(eng.bus.dsp.frame_count > 0, "TMS320C25 executed 0 frames");
}

#[test]
fn midi_note_on_produces_non_silent_audio_through_vcos_and_rcos() {
    let Some(fw) = load_fw_or_skip() else {
        return;
    };
    let mut eng = SunboxEngine::new(44_100.0);
    eng.load_firmware(&fw).expect("boot");

    // Verify silence before any note is pressed.
    let mut pre_l = vec![0.0f32; 4_410];
    let mut pre_r = vec![0.0f32; 4_410];
    eng.render_stereo(&mut pre_l, &mut pre_r);
    assert!(rms(&pre_l) < 1e-4, "expected silence before note-on");

    // Send real MIDI Note On (C4 = 60, vel = 108) on Ch 1 through PIC17C44 USART.
    eng.note_on(0, 60, 108);

    let mut l = vec![0.0f32; 22_050]; // 0.5 seconds
    let mut r = vec![0.0f32; 22_050];
    eng.render_stereo(&mut l, &mut r);

    let active_v = eng
        .bus
        .voices
        .iter()
        .position(|v| (v.latch[2] & 0xC0) != 0)
        .expect("firmware must gate at least one analog voice card on MIDI Note On");
    let v = &eng.bus.voices[active_v];
    let f1 = v.vco_freq_hz(cv::VC1PI, cv::RC1PI);
    let f2 = v.vco_freq_hz(cv::VC2PI, cv::RC2PI);
    let rco_inc = eng.bus.dsp.prog_ram[0x02A0 + active_v * 2];

    let rms_l = rms(&l[4_410..]);
    let rms_r = rms(&r[4_410..]);
    println!(
        "[AUDIO] active_voice={active_v}, VCO1={f1:.2}Hz, VCO2={f2:.2}Hz, RCO1_inc=0x{rco_inc:04X}, RMS_L={rms_l:.4}, RMS_R={rms_r:.4}, master_vol={}",
        eng.bus.master_vol
    );

    assert!(l.iter().all(|s| s.is_finite()), "NaN/Inf in left channel");
    assert!(r.iter().all(|s| s.is_finite()), "NaN/Inf in right channel");
    assert!(rms_l > 0.02, "left channel audio RMS too low: {rms_l}");
    assert!(rms_r > 0.02, "right channel audio RMS too low: {rms_r}");
    // Init Single is 16' -> C4 (MIDI 60) = C3 (~130.81 Hz)
    assert!(
        (f1 - 130.81).abs() < 6.0,
        "VCO 1 pitch should track C4 @ 16' (~130.81 Hz), got {f1:.2} Hz"
    );
    assert!(
        rco_inc > 0x0500,
        "TMS320C25 RCO 1 freq inc not updated by firmware"
    );

    // Send Note Off and confirm envelope releases cleanly.
    eng.note_off(0, 60, 0);
    let mut rel_l = vec![0.0f32; 22_050];
    let mut rel_r = vec![0.0f32; 22_050];
    eng.render_stereo(&mut rel_l, &mut rel_r);
    let tail_rms = rms(&rel_l[15_000..]);
    assert!(
        tail_rms < rms_l * 0.2,
        "voice did not release cleanly after Note Off (tail_rms={tail_rms:.5}, sustain_rms={rms_l:.5})"
    );
}

#[test]
#[expect(clippy::too_many_lines, reason = "one session, checked step by step")]
fn midi_cc_and_sysex_mutate_hardware_registers_and_spectrum() {
    let Some(fw) = load_fw_or_skip() else {
        return;
    };
    let mut eng = SunboxEngine::new(44_100.0);
    eng.load_firmware(&fw).expect("boot");

    // 1. Bright filter (CC 14 = 122, CC 15 = 0) + Note On C4
    eng.control_change(0, 14, 122);
    eng.control_change(0, 15, 0);
    // Let CC process through USART + CV mux (~40 ms)
    let mut tmp_l = vec![0.0f32; 2_205];
    let mut tmp_r = vec![0.0f32; 2_205];
    eng.render_stereo(&mut tmp_l, &mut tmp_r);

    let bright_cutof_cv = eng.bus.voices[0].cv[cv::CUTOF];
    let bright_reson_cv = eng.bus.voices[0].cv[cv::RESON];

    eng.note_on(0, 60, 110);
    let mut bright_l = vec![0.0f32; 13_230];
    let mut bright_r = vec![0.0f32; 13_230];
    eng.render_stereo(&mut bright_l, &mut bright_r);
    let bright_hf = hf_ratio(&bright_l[4_410..]);

    // 2. Dark resonant filter via real MIDI CC (CC 14 = 18, CC 15 = 90)
    eng.control_change(0, 14, 18);
    eng.control_change(0, 15, 90);
    eng.render_stereo(&mut tmp_l, &mut tmp_r);

    let dark_cutof_cv = eng.bus.voices[0].cv[cv::CUTOF];
    let dark_reson_cv = eng.bus.voices[0].cv[cv::RESON];

    let mut dark_l = vec![0.0f32; 13_230];
    let mut dark_r = vec![0.0f32; 13_230];
    eng.render_stereo(&mut dark_l, &mut dark_r);
    let dark_hf = hf_ratio(&dark_l[2_205..]);

    println!(
        "[CC-FILTER] bright_CUTOF={bright_cutof_cv} -> dark_CUTOF={dark_cutof_cv}, \
         RESON {bright_reson_cv} -> {dark_reson_cv}, HF ratio {bright_hf:.4} -> {dark_hf:.4}"
    );
    assert!(
        dark_cutof_cv + 2000 < bright_cutof_cv,
        "CC 14 did not lower hardware CUTOF CV ({bright_cutof_cv} -> {dark_cutof_cv})"
    );
    assert!(
        dark_reson_cv > bright_reson_cv + 2000,
        "CC 15 did not raise hardware RESON CV ({bright_reson_cv} -> {dark_reson_cv})"
    );
    assert!(
        dark_hf < bright_hf * 0.65,
        "Lowering filter cutoff via CC 14 did not audibly darken spectrum ({bright_hf:.4} -> {dark_hf:.4})"
    );

    // 3. CC 88 VCO 1 waveform toggle (Saw -> Pulse) + CC 26 VCO 1 PW + CC 102 RCO 1 Wave #
    let latch_before = eng.bus.voices[0].latch[0];
    let pw_before = eng.bus.voices[0].cv[cv::VC1PW];
    let rco_wave_before = eng.bus.dsp.prog_ram[0x02D0];

    eng.control_change(0, 88, 5); // VCO 1 Saw -> Pulse (0x42<6> = 1)
    eng.control_change(0, 26, 20); // VCO 1 narrow Pulse Width
    eng.control_change(0, 102, 18); // RCO 1 Wave #18
    eng.render_stereo(&mut tmp_l, &mut tmp_r);

    let latch_after = eng.bus.voices[0].latch[0];
    let pw_after = eng.bus.voices[0].cv[cv::VC1PW];
    let rco_wave_after = eng.bus.dsp.prog_ram[0x02D0];
    println!(
        "[CC-OSC] latch0 0x{latch_before:02X}->0x{latch_after:02X}, \
         VC1PW {pw_before}->{pw_after}, RCO1_wave 0x{rco_wave_before:04X}->0x{rco_wave_after:04X}"
    );
    assert_ne!(
        latch_before, latch_after,
        "CC 88 did not mutate voice latch"
    );
    assert!(pw_after < pw_before, "CC 26 did not lower VC1PW CV");
    assert_ne!(
        rco_wave_before, rco_wave_after,
        "CC 102 did not update TMS320C25 RCO 1 wave base in shared SRAM"
    );

    // 4. Live JoMoX SysEx tests through PIC17C44 USART ISR (`0x0A61..=0x0B28`)!
    // 4a. Live Wave Bank Select SysEx (`F0 31 0D 79 03 F7`) -> mutates PIC17C44 RAM 0x3B!
    let bank_before = eng.cpu.gpr[0][0x3B - 0x20];
    eng.send_sysex_wave_bank(3);
    eng.render_stereo(&mut tmp_l, &mut tmp_r);
    let bank_after = eng.cpu.gpr[0][0x3B - 0x20];
    println!("[SYSEX-BANK] F0 31 0D 79 03 F7 -> PIC RAM 0x3B: {bank_before} -> {bank_after}");
    assert_eq!(
        bank_after & 7,
        3,
        "SysEx Wave Bank Select did not update PIC RAM 0x3B"
    );

    // 4b. Live Direct SRAM Write SysEx (`F0 31 3E 66 00 ... F7`, verified at 0x0AF0..=0x0B20)
    let syx_target: u16 = 0x8780;
    let marker: u16 = 0xA55A;
    eng.bus.sram[usize::from(syx_target - 0x8000)] = 0x0000;
    eng.send_sysex_sram_write(0, syx_target, &[marker]);
    eng.render_stereo(&mut tmp_l, &mut tmp_r);
    let readback = eng.bus.sram[usize::from(syx_target - 0x8000)];
    println!(
        "[SYSEX-SRAM] F0 31 3E 66 write 0x{marker:04X} -> SRAM[0x{syx_target:04X}] = 0x{readback:04X}"
    );
    assert_eq!(
        readback, marker,
        "PIC17C44 live SysEx handler did not write expected word to external SRAM"
    );

    // 4c. Live Preset Bulk Dump SysEx (`F0 31 40 66 00 ... F7`, verified at 0x0A74..=0x0AE4)
    // Writes modified Single Preset #0 (with Cutoff = 0xE0, Reso = 0xC0) into NVRAM 0x8500..
    let mut custom_patch = [0u16; 0x40];
    custom_patch.copy_from_slice(&eng.bus.sram[0x0500..0x0540]);
    custom_patch[0x13] = 0x00E0; // CUTOF = 224
    custom_patch[0x19] = 0x00C0; // RESON = 192
    eng.send_sysex_preset_dump(0, 0, &custom_patch);
    // 64 words × 4 bytes + header = ~270 bytes @ 31,250 bps = ~86 ms -> render 150 ms
    let mut syx_l = vec![0.0f32; 6_615];
    let mut syx_r = vec![0.0f32; 6_615];
    eng.render_stereo(&mut syx_l, &mut syx_r);
    assert_eq!(
        eng.bus.sram[0x0500 + 0x13],
        0x00E0,
        "SysEx preset bulk dump did not write CUTOF to NVRAM 0x8513"
    );
    assert_eq!(
        eng.bus.sram[0x0500 + 0x19],
        0x00C0,
        "SysEx preset bulk dump did not write RESON to NVRAM 0x8519"
    );
    println!("[SYSEX-BULK] F0 31 40 66 wrote 64-word Single Preset #0 via running PIC17C44 OS!");
}

/// Lets the firmware receive `bytes` of queued MIDI at 31,250 bps, plus time to digest them.
fn run_midi(eng: &mut SunboxEngine, bytes: usize) {
    let (mut l, mut r) = (vec![0.0f32; 4_410], vec![0.0f32; 4_410]);
    for _ in 0..(bytes * 10 / 3_125) + 5 {
        eng.render_stereo(&mut l, &mut r);
    }
}

#[test]
fn firmware_writes_wave_dumps_from_flash_0x0400() {
    let Some(fw) = load_fw_or_skip() else { return };
    let mut eng = SunboxEngine::new(44_100.0);
    eng.load_firmware(&fw).expect("boot");
    eng.send_sysex_wave_bank(2);
    let words: Vec<u16> = (0..300u16)
        .map(|i| i.wrapping_mul(0x1235) ^ 0x8001)
        .collect();
    let mut msg = vec![0xF0, 0x31, 0x42, 0x66, 0x20];
    for [lo, hi] in words.iter().map(|w| w.to_le_bytes()) {
        msg.extend([lo >> 7, lo & 0x7F, hi >> 7, hi & 0x7F]);
    }
    eng.send_midi(&msg);
    run_midi(&mut eng, msg.len());
    assert_eq!(
        eng.bus.wave_flash.bank_slice(2)[0x0400..0x0400 + 300],
        words[..]
    );
}

#[test]
fn firmware_receives_the_factory_preset_file_into_the_slots_the_importer_uses() {
    let Some(fw) = load_fw_or_skip() else { return };
    let Ok(file) = std::fs::read("../../private-os/presets/Sun20FactPresets.mid") else {
        eprintln!("skipping: no local Sun20FactPresets.mid");
        return;
    };
    let dump = sunbox_core::sysex_messages(&file).expect("SysEx").remove(0);
    let words: Vec<u16> = dump[5..dump.len() - 1]
        .chunks_exact(4)
        .map(|c| u16::from_le_bytes([c[0] << 7 | c[1], c[2] << 7 | c[3]]))
        .collect();

    let mut eng = SunboxEngine::new(44_100.0);
    eng.load_firmware(&fw).expect("boot");
    eng.send_sysex_wave_bank(0);
    // 256 Singles + 128 Multis; the globals behind them are deliberately not sent.
    let presets = 0x5100;
    eng.send_midi(&dump[..5 + presets * 4]);
    run_midi(&mut eng, presets * 4);
    let stored = &eng.bus.sram[0x0500..0x0500 + presets];
    assert!(
        stored.iter().eq(&words[..presets]),
        "the presets must arrive unchanged"
    );
}

#[test]
fn isolated_cb_spmp_vcos_and_tms320c25_rcos_both_sound_via_firmware_mixer_ccs() {
    let Some(fw) = load_fw_or_skip() else {
        return;
    };
    let mut eng = SunboxEngine::new(44_100.0);
    eng.load_firmware(&fw).expect("boot");

    let mut settle_l = vec![0.0f32; 2_205];
    let mut settle_r = vec![0.0f32; 2_205];
    let mut buf_l = vec![0.0f32; 11_025];
    let mut buf_r = vec![0.0f32; 11_025];

    // 1. Isolate CB-SPMP VCO 1 & VCO 2 only (mute RCO 1/2 via CC 23=0, CC 24=0)
    eng.control_change(0, 14, 115); // bright filter
    eng.control_change(0, 21, 127); // VCO 1 full
    eng.control_change(0, 22, 127); // VCO 2 full
    eng.control_change(0, 23, 0); // RCO 1 mute
    eng.control_change(0, 24, 0); // RCO 2 mute
    eng.render_stereo(&mut settle_l, &mut settle_r);
    eng.note_on(0, 60, 110);
    eng.render_stereo(&mut buf_l, &mut buf_r);
    let vco_rms = rms(&buf_l[2_205..]);

    // 2. Isolate TMS320C25 RCO 1 & RCO 2 only (mute VCO 1/2 via CC 21=0, CC 22=0)
    eng.control_change(0, 21, 0);
    eng.control_change(0, 22, 0);
    eng.control_change(0, 23, 127);
    eng.control_change(0, 24, 127);
    eng.render_stereo(&mut settle_l, &mut settle_r);
    eng.render_stereo(&mut buf_l, &mut buf_r);
    let tms_rco_rms = rms(&buf_l[2_205..]);

    println!("[ISOLATION] CB-SPMP VCOs RMS={vco_rms:.4}, TMS320C25 RCOs RMS={tms_rco_rms:.4}");
    assert!(
        vco_rms > 0.03,
        "CB-SPMP VCOs produced insufficient audio: {vco_rms}"
    );
    assert!(
        tms_rco_rms > 0.03,
        "TMS320C25 RCOs produced insufficient audio: {tms_rco_rms}"
    );
}

/// A booted engine with a quiet VCA that velocity opens: loading a patch resets it to the quiet
/// base level. Returns the words of its patch as well.
fn velocity_patch(fw: &FirmwareImage) -> (SunboxEngine, [u16; 64]) {
    let mut eng = SunboxEngine::new(44_100.0);
    eng.load_firmware(fw).expect("boot");
    let mut words = eng.preset_words(0);
    words[0x1A] = 48;
    words[0x2D] = ((cv::VEAMT as u16) << 8) | 0x78;
    eng.send_sysex_single_patch_live(0, &words);
    run(&mut eng, 4_410);
    (eng, words)
}

fn run(eng: &mut SunboxEngine, frames: usize) {
    let (mut l, mut r) = (vec![0.0f32; frames], vec![0.0f32; frames]);
    eng.render_stereo(&mut l, &mut r);
}

fn vca_levels(eng: &SunboxEngine) -> Vec<u16> {
    let voices = eng.bus.voices.iter();
    voices.map(|v| v.cv[cv::VEAMT]).collect()
}

/// Everything an edit can reach outside the notes: the edit buffer, the settings the OS keeps in
/// RAM, the shared RAM of the TMS320C25 (waves, loops, FM, bank), the LFOs and the display.
fn settings_reached(eng: &SunboxEngine) -> Vec<(String, u32)> {
    let mut out = Vec::new();
    let mut add =
        |name: &str, addr: usize, value: u32| out.push((format!("{name} {addr:02X}"), value));
    for (i, w) in eng.edit_buffer_words().into_iter().enumerate() {
        // The OS stores the voice switches along with the channel it is refreshing.
        let setting = if i == 0x20 { 0x1FFF } else { 0xFFFF };
        add("word", i, (w & setting).into());
    }
    let ram = [
        (
            0,
            &[
                0x33, 0x35, 0x36, 0x3B, 0x5D, 0x60, 0x61, 0x69, 0x6C, 0x6D, 0x6E,
            ][..],
        ),
        (0, &[0xD1, 0xD2, 0xE6, 0xE7, 0xE8, 0xE9, 0xEA, 0xF0]),
        (1, &[0x26, 0xB6, 0xBE, 0xC9, 0xCA, 0xCB, 0xCD]),
    ];
    let blocks = [
        (0, 0x40..0x4C),
        (0, 0xA0..0xB0),
        (0, 0xC0..0xC8),
        (1, 0x42..0x92),
    ];
    let ram = ram
        .into_iter()
        .flat_map(|(bank, addrs)| addrs.iter().map(move |&a| (bank, a)));
    let blocks = blocks
        .into_iter()
        .flat_map(|(bank, addrs)| addrs.map(move |a| (bank, a)));
    for (bank, addr) in ram.chain(blocks) {
        // The OS keeps the channel it is refreshing in the other bits of these.
        let setting = match (bank, addr) {
            (0, 0xE8) => 0x07,
            (1, _) if addr < 0x92 && addr % 10 == 7 => 0x1F,
            _ => 0xFF,
        };
        let value = eng.cpu.gpr[bank][addr - 0x20] & setting;
        add(&format!("bank {bank}"), addr, value.into());
    }
    for addr in 0x02D0..0x0300 {
        add("dsp", addr, eng.bus.dsp.prog_ram[addr].into());
    }
    for (i, line) in eng.bus.lcd.lines().iter().enumerate() {
        for (column, c) in line.chars().enumerate() {
            add("display", 0x100 * i + column, c.into());
        }
    }
    out
}

/// One edit for every control of the plugin that is not a CC, as (name, word, value, mask).
const PANEL_EDITS: [(&str, usize, u16, u16); 31] = [
    ("RCO 1 fine", 0x00, 0x0015, 0x00FF),
    ("RCO 2 fine", 0x01, 0x00E0, 0x00FF),
    ("RCO 1 octave", 0x02, 0x0020, 0x0030),
    ("RCO 2 octave", 0x02, 0x0000, 0x00C0),
    ("key mode", 0x02, 0x0008, 0x000C),
    ("glide mode", 0x02, 0x0002, 0x0003),
    ("RCO bank", 0x02, 0x0300, 0x0700),
    ("clock divider", 0x03, 0x0500, 0xFF00),
    ("arpeggio divider", 0x03, 0x0031, 0x00FF),
    ("controller 1 target", 0x04, 0x5300, 0xFF00),
    ("controller 4 target", 0x07, 0x9100, 0xFF00),
    ("loop start", 0x08, 0x2300, 0xFF00),
    ("sample start", 0x09, 0x3400, 0xFF00),
    ("RCO FM", 0x0A, 0x4500, 0xFF00),
    ("fine loop", 0x0B, 0x5600, 0xFF00),
    ("VCO 1 restart", 0x22, 0x0080, 0x0080),
    ("RCO 1 wave", 0x27, 0x00C8, 0x00FF),
    ("RCO 1 loop range", 0x27, 0x0F00, 0xFF00),
    ("RCO 2 wave", 0x28, 0x00FB, 0x00FF),
    ("RCO 2 loop range", 0x28, 0x3F00, 0xFF00),
    ("LFO 1 slow", 0x29, 0x0010, 0x0010),
    ("LFO 1 clock", 0x29, 0x0040, 0x0040),
    ("LFO 2 clock", 0x29, 0x4000, 0x4000),
    ("LFO 1 speed", 0x2B, 0x0123, 0xFFFF),
    ("LFO 2 speed", 0x2C, 0x0045, 0xFFFF),
    ("velocity slot 3", 0x2F, 0x5340, 0xFFFF),
    ("pan", 0x35, 0x5A00, 0xFF00),
    ("output", 0x35, 0x0003, 0x00FF),
    ("controller 1", 0x36, 0x0B2A, 0xFFFF),
    ("controller 4", 0x39, 0x81F0, 0xFFFF),
    ("name", 0x3A, 0x5A51, 0xFFFF),
];

#[test]
fn an_edit_keeps_the_velocity_of_held_notes() {
    let Some(fw) = load_fw_or_skip() else {
        return;
    };
    let (mut eng, mut words) = velocity_patch(&fw);
    for note in [48, 55, 64] {
        eng.note_on(0, note, 100);
    }
    run(&mut eng, 4_410);
    let played = vca_levels(&eng);
    assert!(
        played.iter().any(|&v| v > 2 * 48 * 32),
        "velocity must open the VCA: {played:?}"
    );

    let mut lost = Vec::new();
    for (name, word, value, mask) in PANEL_EDITS {
        let old = words;
        words[word] = (words[word] & !mask) | value;
        assert!(
            eng.edit_single(&SingleEdit::between(&old, &words)),
            "{name}"
        );
        run(&mut eng, 1_470);
        assert_eq!(eng.edit_buffer_words()[word], words[word], "{name}");
        if vca_levels(&eng) != played || eng.active_voices() != 3 {
            lost.push(name);
        }
    }
    assert!(lost.is_empty(), "velocity lost by {lost:?}");
}

#[test]
fn an_edit_reaches_the_same_settings_as_loading_the_patch() {
    let Some(fw) = load_fw_or_skip() else {
        return;
    };
    let (eng, old) = velocity_patch(&fw);
    for (name, word, value, mask) in PANEL_EDITS {
        let mut new = old;
        new[word] = (new[word] & !mask) | value;
        assert_ne!(new, old, "{name} must change something");

        let (mut edited, mut loaded) = (eng.clone(), eng.clone());
        assert!(
            edited.edit_single(&SingleEdit::between(&old, &new)),
            "{name}"
        );
        loaded.send_sysex_single_patch_live(0, &new);
        run(&mut edited, 4_410);
        run(&mut loaded, 4_410);

        let [edited, loaded] = [&edited, &loaded].map(settings_reached);
        let differ: Vec<_> = edited.iter().zip(&loaded).filter(|(e, l)| e != l).collect();
        assert!(differ.is_empty(), "{name}: edited, loaded {differ:X?}");
    }
}

#[test]
fn held_notes_follow_the_fine_tune_and_octave_of_an_rco() {
    let Some(fw) = load_fw_or_skip() else {
        return;
    };
    let (mut eng, old) = velocity_patch(&fw);
    eng.note_on(0, 60, 100);
    run(&mut eng, 4_410);
    let pitches = |eng: &SunboxEngine| eng.bus.dsp.prog_ram[0x02A0..0x02D0].to_vec();
    let before = pitches(&eng);

    let mut new = old;
    new[0x00] = (new[0x00] & 0xFF00) | 0x40;
    assert!(eng.edit_single(&SingleEdit::between(&old, &new)));
    run(&mut eng, 4_410);
    let fine = pitches(&eng);
    assert_ne!(fine, before, "fine tune");

    let old = new;
    new[0x02] = (new[0x02] & !0x30) | 0x20;
    assert!(eng.edit_single(&SingleEdit::between(&old, &new)));
    run(&mut eng, 4_410);
    assert_ne!(pitches(&eng), fine, "octave");
}

#[test]
fn edits_and_preset_loads_take_effect_in_the_order_they_were_made() {
    let Some(fw) = load_fw_or_skip() else {
        return;
    };
    let (mut eng, old) = velocity_patch(&fw);
    let with_waves = |waves: [u16; 2]| {
        let mut words = old;
        for (word, wave) in words[0x27..].iter_mut().zip(waves) {
            *word = (*word & 0xFF00) | wave;
        }
        words
    };
    let waves = |eng: &SunboxEngine| {
        [eng.bus.dsp.prog_ram[0x02D0], eng.bus.dsp.prog_ram[0x02D1]].map(|p| (p >> 8) - 4)
    };

    // The later edit adds to the one that is still waiting.
    let [loaded, first, second] = [[30, 31], [200, 31], [200, 251]].map(with_waves);
    eng.send_sysex_single_patch_live(0, &loaded);
    assert!(eng.edit_single(&SingleEdit::between(&loaded, &first)));
    assert!(eng.edit_single(&SingleEdit::between(&first, &second)));
    run(&mut eng, 8_820);
    assert_eq!(waves(&eng), [200, 251]);

    // A preset replaces the edit that is still waiting.
    assert!(eng.edit_single(&SingleEdit::between(&second, &first)));
    eng.send_sysex_single_patch_live(0, &loaded);
    run(&mut eng, 8_820);
    assert_eq!(waves(&eng), [30, 31]);
}

#[test]
fn polyphonic_realtime_benchmark_and_demo_wav() {
    const TOTAL_FRAMES: usize = 88_200; // 2.0 seconds @ 44.1 kHz
    const BLOCK: usize = 512;

    let Some(fw) = load_fw_or_skip() else {
        return;
    };
    let mut eng = SunboxEngine::new(44_100.0);
    eng.load_firmware(&fw).expect("boot");

    // Trigger a 4-note polyphonic chord (C4, E4, G4, B4) and sweep filter cutoff over 2.0 s.
    eng.control_change(0, 14, 110);
    eng.control_change(0, 15, 45);
    eng.note_on(0, 60, 100);
    eng.note_on(0, 64, 96);
    eng.note_on(0, 67, 94);
    eng.note_on(0, 71, 92);

    let mut all_l = Vec::with_capacity(TOTAL_FRAMES);
    let mut all_r = Vec::with_capacity(TOTAL_FRAMES);
    let mut bl = [0.0f32; BLOCK];
    let mut br = [0.0f32; BLOCK];

    let t0 = Instant::now();
    let mut rendered = 0usize;
    let mut step = 0usize;
    while rendered < TOTAL_FRAMES {
        let n = (TOTAL_FRAMES - rendered).min(BLOCK);
        // Sweep filter cutoff smoothly every ~80 ms via real MIDI CC 14
        if step.is_multiple_of(7) {
            let cc_val = 110u8.saturating_sub(((step / 7) * 4) as u8).max(25);
            eng.control_change(0, 14, cc_val);
        }
        if rendered == 66_150 {
            eng.note_off(0, 60, 0);
            eng.note_off(0, 64, 0);
            eng.note_off(0, 67, 0);
            eng.note_off(0, 71, 0);
        }
        eng.render_stereo(&mut bl[..n], &mut br[..n]);
        all_l.extend_from_slice(&bl[..n]);
        all_r.extend_from_slice(&br[..n]);
        rendered += n;
        step += 1;
    }
    let elapsed_s = t0.elapsed().as_secs_f64();
    let audio_s = TOTAL_FRAMES as f64 / 44_100.0;
    let realtime_x = audio_s / elapsed_s;

    let overall_rms = rms(&all_l);
    let peak = all_l
        .iter()
        .chain(all_r.iter())
        .fold(0.0f32, |m, &s| m.max(s.abs()));
    println!(
        "[PERF] 4-voice polyphonic 2.0s render: wall={:.1}ms, speed={realtime_x:.2}x RT, RMS={overall_rms:.4}, peak={peak:.4}",
        elapsed_s * 1_000.0
    );

    assert!(all_l.iter().all(|s| s.is_finite()));
    assert!(all_r.iter().all(|s| s.is_finite()));
    assert!(
        overall_rms > 0.03,
        "polyphonic render RMS too low: {overall_rms}"
    );
    assert!(peak <= 1.0, "output exceeded 1.0 full scale: {peak}");
    #[cfg(not(debug_assertions))]
    assert!(
        realtime_x >= 4.0,
        "release polyphonic render is too slow for live use: {realtime_x:.2}x RT"
    );

    // Write gitignored demo WAV into target/ for inspection.
    write_wav_16bit("target/sunbox_phase2_demo.wav", 44_100, &all_l, &all_r);
}

/// Serial decoding of LFO 1: start pulses after a zero LSB, waveforms 0x08..0x0C, speed and delay.
#[test]
fn lfo_1_swings_over_its_full_range() {
    let Some(fw) = load_fw_or_skip() else { return };
    let mut eng = SunboxEngine::new(44_100.0);
    eng.load_firmware(&fw).expect("boot");
    let frames_after_boot = eng.bus.lfo.frames_decoded;
    // Set LFO 1 to square (CC 88 = 21), Speed = 50 (CC 29 = 50), no Delay (CC 59 = 0)
    eng.control_change(0, 88, 21);
    eng.control_change(0, 29, 50);
    eng.control_change(0, 59, 0);
    let mut l = vec![0.0f32; 4_410];
    let mut r = vec![0.0f32; 4_410];
    eng.render_stereo(&mut l, &mut r);
    let mut min_lfo = 1e9f64;
    let mut max_lfo = -1e9f64;
    for _ in 0..44_100 {
        eng.render_stereo(&mut l[..1], &mut r[..1]);
        let (l1, _) = eng.bus.lfo.voice_outputs(0);
        min_lfo = min_lfo.min(l1);
        max_lfo = max_lfo.max(l1);
    }
    println!(
        "[MOD-LFO] frames_boot={frames_after_boot}, frames_after_cc={}, LFO1 range=[{min_lfo:.4}, {max_lfo:.4}]",
        eng.bus.lfo.frames_decoded
    );
    assert!(
        frames_after_boot >= 16,
        "expected >=16 LFO serial frames during boot, got {frames_after_boot}"
    );
    assert!(
        min_lfo < -0.85 && max_lfo > 0.85,
        "LFO 1 did not oscillate full range: [{min_lfo:.4}, {max_lfo:.4}]"
    );
}

/// Routing element 1 (LFO 1 × CONST -> VCF cutoff) must audibly move the filter.
#[test]
fn lfo_1_routed_to_the_cutoff_sweeps_the_filter() {
    let Some(fw) = load_fw_or_skip() else { return };
    let mut eng = SunboxEngine::new(44_100.0);
    eng.load_firmware(&fw).expect("boot");
    // Set Cutoff mid-dark (CC 14 = 52), LFO 1 square (CC 88 = 21), Speed ~5 Hz (CC 29 = 28), no Delay (CC 59 = 0)
    eng.control_change(0, 14, 52);
    eng.control_change(0, 88, 21);
    eng.control_change(0, 29, 28);
    eng.control_change(0, 59, 0);
    // Exact UI CC sequence for R1: Slot 0, Src1 = LFO1 (idx 8 -> CC 9-8=1), Mod = CONST (idx 1 -> CC 9-1=8),
    // Dest = CUTOFF (idx 5 -> CC 9-5=4), R1AMT = 120 (CC 40 = 120)
    eng.control_change(0, 75, 0);
    eng.control_change(0, 63, 8);
    eng.control_change(0, 31, 1);
    eng.control_change(0, 68, 4);
    eng.control_change(0, 40, 120);
    let mut settle_l = vec![0.0f32; 4_410];
    let mut settle_r = vec![0.0f32; 4_410];
    eng.render_stereo(&mut settle_l, &mut settle_r);

    let v = &eng.bus.voices[0];
    assert_eq!(
        v.latch[0] & 7,
        7,
        "R1 Src1 must decode to hardware 7 (LFO1)"
    );
    assert_eq!(
        v.latch[5] & 7,
        0,
        "R1 Mod must decode to hardware 0 (CONST)"
    );
    assert_eq!(
        (!v.latch[5] >> 3) & 7,
        4,
        "R1 Dest must decode to hardware 4 (CUTOFF)"
    );
    assert_eq!(v.latch[8] & 1, 0, "R1 must be active (off bit = 0)");

    // Play note and measure spectral brightness modulation across 10 windows of 40 ms
    eng.note_on(0, 48, 110);
    let mut min_hf = 1e9f64;
    let mut max_hf = 0.0f64;
    let mut bl = vec![0.0f32; 1_764];
    let mut br = vec![0.0f32; 1_764];
    for win in 0..14 {
        eng.render_stereo(&mut bl, &mut br);
        if win >= 2 {
            let h = hf_ratio(&bl);
            min_hf = min_hf.min(h);
            max_hf = max_hf.max(h);
        }
    }
    println!(
        "[MOD-ROUT] LFO1 × CONST -> CUTOFF: min_hf={min_hf:.4}, max_hf={max_hf:.4} (ratio={:.2}x)",
        max_hf / min_hf.max(1e-6)
    );
    assert!(
        max_hf > min_hf * 1.8,
        "LFO1 -> CUTOFF routing did not audibly sweep filter brightness ({min_hf:.4}..{max_hf:.4})"
    );
}

/// Velocity matrix (low byte = amount, high byte = curve and destination) and an assignable controller.
#[test]
fn mod_wheel_and_velocity_raise_the_cutoff_cv() {
    let Some(fw) = load_fw_or_skip() else { return };
    let mut eng = SunboxEngine::new(44_100.0);
    eng.load_firmware(&fw).expect("boot");
    let mut w = eng.preset_words(0);
    // Ctrl 1: CC 1 (Mod Wheel, hw=1) -> CUTOF (dest=0x13), curve=0 (lin), amount=+100
    w[0x04] = (0x13u16 << 8) | (w[0x04] & 0xFF);
    w[0x36] = (1u16 << 8) | 0x64;
    // Vel 1: lo = amount (+100), hi = curve(0) | dest(0x13 = CUTOF)
    w[0x2D] = (0x13u16 << 8) | 0x64;
    w[0x13] = 0x0040; // dark base cutoff
    eng.send_sysex_single_patch_live(0, &w);
    let mut settle_l = vec![0.0f32; 4_410];
    let mut settle_r = vec![0.0f32; 4_410];
    eng.render_stereo(&mut settle_l, &mut settle_r);

    let cut_base = eng.bus.voices[0].cv[cv::CUTOF];
    eng.control_change(0, 1, 120); // Mod Wheel up!
    eng.render_stereo(&mut settle_l, &mut settle_r);
    let cut_mw = eng.bus.voices[0].cv[cv::CUTOF];
    println!("[MOD-CTRL] Mod Wheel CC1 -> CUTOF: base={cut_base} -> mw120={cut_mw}");
    assert!(
        cut_mw > cut_base + 1_000,
        "Assignable Controller CC1 -> CUTOF did not raise hardware CV ({cut_base} -> {cut_mw})"
    );

    // Reset Mod Wheel and test soft vs hard velocity on Note On
    eng.control_change(0, 1, 0);
    eng.render_stereo(&mut settle_l, &mut settle_r);
    eng.note_on(0, 60, 20);
    eng.render_stereo(&mut settle_l, &mut settle_r);
    let cut_soft = eng.bus.voices[0].cv[cv::CUTOF];
    eng.note_off(0, 60, 0);
    eng.render_stereo(&mut settle_l, &mut settle_r);
    eng.note_on(0, 60, 125);
    eng.render_stereo(&mut settle_l, &mut settle_r);
    let cut_hard = eng.bus.voices[1].cv[cv::CUTOF];
    println!("[MOD-VEL] Vel -> CUTOF: soft(v=20)={cut_soft} -> hard(v=125)={cut_hard}");
    assert!(
        cut_hard > cut_soft + 1_000,
        "Velocity Matrix -> CUTOF did not modulate hardware CV ({cut_soft} -> {cut_hard})"
    );
}

fn assert_no_crackle(label: &str, l: &[f32]) {
    let mut max_diff = 0.0f32;
    let mut spikes = 0usize;
    for i in 1..l.len() {
        let d = (l[i] - l[i - 1]).abs();
        max_diff = max_diff.max(d);
        if d > 0.25 {
            spikes += 1;
        }
    }
    println!(
        "[CRACKLE-OK] {label:26} RMS={:.4} max_diff={max_diff:.4} spikes={spikes}",
        rms(l)
    );
    assert_eq!(
        spikes, 0,
        "{label} had {spikes} crackle spikes (max_diff={max_diff:.4})"
    );
}

/// Scans the first four presets for digital crackling.
#[test]
fn the_first_presets_play_without_crackle() {
    let Some(fw) = load_fw_or_skip() else { return };
    for p in 0..4u8 {
        let mut eng = SunboxEngine::new(44_100.0);
        eng.load_firmware(&fw).expect("boot");
        eng.select_single_preset_live(0, p);
        let mut settle = vec![0.0f32; 4_410];
        let mut settle_r = vec![0.0f32; 4_410];
        eng.render_stereo(&mut settle, &mut settle_r);
        eng.note_on(0, 60, 110);
        let mut l = vec![0.0f32; 16_000];
        let mut r = vec![0.0f32; 16_000];
        eng.render_stereo(&mut l, &mut r);
        assert_no_crackle(&format!("Template {p}"), &l[2_000..]);
    }
}

/// Pitch bend across the VCO's 1200 Hz range switch.
#[test]
fn pitch_bend_across_the_range_switch_does_not_crackle() {
    let Some(fw) = load_fw_or_skip() else { return };
    let mut eng = SunboxEngine::new(44_100.0);
    eng.load_firmware(&fw).expect("boot");
    eng.control_change(0, 14, 127);
    eng.control_change(0, 88, 37); // VCO1 4'
    let mut settle = vec![0.0f32; 4_410];
    let mut settle_r = vec![0.0f32; 4_410];
    eng.render_stereo(&mut settle, &mut settle_r);
    eng.note_on(0, 74, 110);
    let mut l = Vec::new();
    let mut bl = [0.0f32; 128];
    let mut br = [0.0f32; 128];
    for step in 0..100 {
        let pb = ((step * 16_383) / 99) as u16;
        eng.send_midi(&[0xE0, (pb & 0x7F) as u8, ((pb >> 7) & 0x7F) as u8]);
        eng.render_stereo(&mut bl, &mut br);
        l.extend_from_slice(&bl);
    }
    assert_no_crackle("PitchBend across 1200Hz", &l[1_000..]);
}

fn write_wav_16bit(path: &str, sr: u32, left: &[f32], right: &[f32]) {
    let n = left.len().min(right.len());
    let data_bytes = (n * 4) as u32;
    let mut out = Vec::with_capacity(44 + data_bytes as usize);
    out.extend_from_slice(b"RIFF");
    out.extend_from_slice(&(36 + data_bytes).to_le_bytes());
    out.extend_from_slice(b"WAVEfmt ");
    out.extend_from_slice(&16u32.to_le_bytes());
    out.extend_from_slice(&1u16.to_le_bytes()); // PCM
    out.extend_from_slice(&2u16.to_le_bytes()); // stereo
    out.extend_from_slice(&sr.to_le_bytes());
    out.extend_from_slice(&(sr * 4).to_le_bytes());
    out.extend_from_slice(&4u16.to_le_bytes());
    out.extend_from_slice(&16u16.to_le_bytes());
    out.extend_from_slice(b"data");
    out.extend_from_slice(&data_bytes.to_le_bytes());
    for i in 0..n {
        let ls = (left[i].clamp(-1.0, 1.0) * 32_767.0) as i16;
        let rs = (right[i].clamp(-1.0, 1.0) * 32_767.0) as i16;
        out.extend_from_slice(&ls.to_le_bytes());
        out.extend_from_slice(&rs.to_le_bytes());
    }
    let _ = std::fs::create_dir_all("target");
    let _ = std::fs::write(path, out);
}

/// Boots the OS, sets Init Single up as a filtered saw and lets it settle.
fn boot_settled(fw: &FirmwareImage) -> SunboxEngine {
    let mut eng = SunboxEngine::new(44_100.0);
    eng.load_firmware(fw).expect("boot");
    for (cc, v) in [(14, 60), (15, 20), (52, 0), (53, 0)] {
        eng.control_change(0, cc, v);
    }
    run_midi(&mut eng, 12);
    eng
}

fn render(eng: &mut SunboxEngine, n: usize) -> Vec<f32> {
    let (mut l, mut r) = (vec![0.0f32; n], vec![0.0f32; n]);
    eng.render_stereo(&mut l, &mut r);
    l
}

#[test]
fn arpeggiator_plays_from_the_tmr0_interrupt() {
    let Some(fw) = load_fw_or_skip() else { return };
    let mut eng = boot_settled(&fw);
    // What the OS menu sets for Arpeggiator On at 120 BPM: `0x64<5>`, T0IE, tempo index 82
    // and its timer reload `0x3E:0x3F` (count 7,801).
    let reload = 0u16.wrapping_sub(7_801).to_be_bytes();
    eng.cpu.gpr[0][0x64 - 0x20] |= 0x20;
    eng.cpu.gpr[0][0x3E - 0x20] = reload[0];
    eng.cpu.gpr[0][0x3F - 0x20] = reload[1];
    eng.cpu.gpr[1][0xC1 - 0x20] = 82;
    eng.cpu.gpr[1][0xC5 - 0x20] = 0; // a note on every timer tick
    eng.cpu.intsta |= 0x02;
    eng.note_on(0, 48, 100);
    eng.note_on(0, 55, 100);

    let mut starts = 0;
    let mut gates = [false; 8];
    for _ in 0..44_100 / 16 * 2 {
        render(&mut eng, 16);
        for (v, was) in eng.bus.voices.iter().zip(&mut gates) {
            let gate = v.latch[2] & 0x80 != 0;
            starts += u32::from(gate && !*was);
            *was = gate;
        }
    }
    // 120 BPM at 8 ticks per beat = 16 notes per second.
    assert!(
        (30..=34).contains(&starts),
        "expected about 32 arpeggio notes in 2 s, got {starts}"
    );
}

#[test]
fn envelope_1_polarity_switch_closes_the_filter() {
    let Some(fw) = load_fw_or_skip() else { return };
    let brightness = |switch: u8, amount: u8| {
        let mut eng = boot_settled(&fw);
        eng.control_change(0, 88, switch);
        for (cc, v) in [(44, 0), (46, 127), (52, amount)] {
            eng.control_change(0, cc, v);
        }
        run_midi(&mut eng, 12);
        eng.note_on(0, 48, 110);
        render(&mut eng, 13_230);
        hf_ratio(&render(&mut eng, 8_820))
    };
    let (normal, none, inverted) = (brightness(2, 60), brightness(2, 0), brightness(3, 60));
    assert!(
        inverted < none * 0.8 && none < normal * 0.8,
        "inverted {inverted:.4} < no envelope {none:.4} < normal {normal:.4}"
    );
}

#[test]
fn noise_colour_switch_selects_pink_or_white() {
    let Some(fw) = load_fw_or_skip() else { return };
    let brightness = |switch: u8| {
        let mut eng = boot_settled(&fw);
        eng.control_change(0, 88, switch);
        for cc in 21..=24 {
            eng.control_change(0, cc, 0);
        }
        for (cc, v) in [(20, 100), (14, 127), (15, 0)] {
            eng.control_change(0, cc, v);
        }
        run_midi(&mut eng, 24);
        eng.note_on(0, 60, 110);
        render(&mut eng, 8_820);
        let out = render(&mut eng, 44_100);
        assert!(rms(&out) > 0.005, "noise must be audible");
        hf_ratio(&out)
    };
    let (white, pink) = (brightness(32), brightness(33));
    assert!(
        pink < white * 0.6,
        "pink {pink:.4} must be darker than white {white:.4}"
    );
}

#[test]
fn pole_offsets_take_full_effect_at_a_steady_cutoff() {
    let Some(fw) = load_fw_or_skip() else { return };
    let level = |poles_before_note: bool| {
        let mut eng = boot_settled(&fw);
        let set = |eng: &mut SunboxEngine, v: u8| {
            for cc in 55..=58 {
                eng.control_change(0, cc, v);
            }
            run_midi(eng, 12);
        };
        set(&mut eng, if poles_before_note { 110 } else { 0 });
        eng.note_on(0, 48, 100);
        render(&mut eng, 22_050);
        set(&mut eng, 110);
        render(&mut eng, 22_050);
        rms(&render(&mut eng, 22_050))
    };
    let (moved, reference) = (level(false), level(true));
    assert!(
        (moved / reference - 1.0).abs() < 0.005,
        "poles moved during the note give {moved:.5}, set beforehand {reference:.5}"
    );
}

/// Routes one source into VCF IN with every oscillator and noise level at zero, so that the
/// routed signal is all that sounds. `source` and `modifier` are hardware indices.
fn routed(fw: &FirmwareImage, second: bool, source: u8, modifier: u8, note: u8) -> Vec<f32> {
    let mut eng = boot_settled(fw);
    for (cc, v) in (20..=24)
        .map(|cc| (cc, 0))
        .chain([(14, 127), (15, 0), (75, 0)])
    {
        eng.control_change(0, cc, v);
    }
    let (on, off) = if second { (62, 31) } else { (31, 62) };
    for (cc, v) in [
        (on, 8 - source),
        (off, 0),
        (63, 8 - modifier),
        (68, 2),
        (40, 120),
    ] {
        eng.control_change(0, cc, v);
    }
    run_midi(&mut eng, 48);
    let latch = eng.bus.voices[0].latch;
    assert_eq!(
        (latch[0] >> if second { 3 } else { 0 }) & 7,
        source,
        "source latch"
    );
    assert_eq!(latch[5] & 7, modifier, "modifier latch");
    eng.note_on(0, note, 110);
    render(&mut eng, 8_820);
    render(&mut eng, 44_100)
}

/// Amplitude of the second harmonic relative to the fundamental at `hz`.
fn even_harmonic(x: &[f32], hz: f64) -> f64 {
    let amp = |f: f64| {
        let (mut re, mut im) = (0.0, 0.0);
        for (i, v) in x.iter().enumerate() {
            let turn = i as f64 / x.len() as f64;
            let window = 0.5 - 0.5 * (std::f64::consts::TAU * turn).cos();
            let (s, c) = (std::f64::consts::TAU * f * i as f64 / 44_100.0).sin_cos();
            re += f64::from(*v) * window * c;
            im += f64::from(*v) * window * s;
        }
        re.hypot(im)
    };
    // the VCO is calibrated to a few cents, so take the strongest partial near each harmonic
    let near = |f: f64| {
        (-8..=8)
            .map(|d| amp(f + f64::from(d) * 0.5))
            .fold(0.0, f64::max)
    };
    near(2.0 * hz) / near(hz)
}

#[test]
fn routing_taps_saw_and_pulse_whichever_waveform_is_selected() {
    let Some(fw) = load_fw_or_skip() else { return };
    // Init Single plays both VCOs as saws. A saw's second harmonic is half its fundamental.
    for second in [false, true] {
        let saw = routed(&fw, second, 0, 0, 57);
        let pulse = routed(&fw, second, 1, 0, 57);
        let (h_saw, h_pulse) = (even_harmonic(&saw, 220.0), even_harmonic(&pulse, 220.0));
        println!(
            "[ROUT] source {}: saw h2/h1 {h_saw:.3}, pulse {h_pulse:.3}",
            1 + u8::from(second)
        );
        assert!(
            rms(&saw) > 0.01 && rms(&pulse) > 0.01,
            "both taps must sound"
        );
        assert!((0.35..0.65).contains(&h_saw), "saw tap: h2/h1 = {h_saw:.3}");
        assert!(
            (h_saw - h_pulse).abs() > 0.1,
            "pulse tap: h2/h1 = {h_pulse:.3}"
        );
    }
}

#[test]
fn routing_sources_and_modifiers_follow_the_panel_order() {
    let Some(fw) = load_fw_or_skip() else { return };
    let level = |second, source, modifier| rms(&routed(&fw, second, source, modifier, 57));

    // Source 1 = 6 is pink noise although the noise level is zero; Source 2 = 6 is Ext In,
    // which has no input here.
    let noise = level(false, 6, 0);
    assert!(noise > 0.01, "noise tap is silent: {noise:.5}");
    let ext = level(true, 6, 0);
    assert!(ext < noise * 0.05, "Ext In must be silent: {ext:.5}");

    // Source 5 is the previous voice's VCO, which runs although that voice is silent.
    for second in [false, true] {
        let pv = level(second, 5, 0);
        assert!(
            pv > 0.01,
            "previous-voice tap (source 2: {second}) is silent: {pv:.5}"
        );
    }

    // Modifier 5 is RCO 1 at audio rate; 3 and 4 are the envelopes, which hold the saw's level.
    let direct = level(false, 0, 0);
    assert!(level(false, 0, 5) > 0.005, "RCO 1 modifier is silent");
    let env2 = level(false, 0, 4);
    assert!(
        env2 > 0.005 && env2 <= direct * 1.05,
        "Envelope 2 modifier: {env2:.4} of {direct:.4}"
    );
}

#[test]
fn routing_key_voltage_rises_with_pitch() {
    let Some(fw) = load_fw_or_skip() else { return };
    // Key voltage into the cutoff: a higher key opens the filter further than keytracking alone.
    let opening = |note: u8| {
        let hf = |amount: u8| {
            let mut eng = boot_settled(&fw);
            for (cc, v) in [
                (14, 30),
                (75, 0),
                (31, 4),
                (62, 0),
                (63, 8),
                (68, 4),
                (40, amount),
            ] {
                eng.control_change(0, cc, v);
            }
            run_midi(&mut eng, 24);
            eng.note_on(0, note, 110);
            render(&mut eng, 8_820);
            rms(&render(&mut eng, 22_050))
        };
        hf(100) / hf(0)
    };
    let (low, high) = (opening(36), opening(72));
    println!("[ROUT] key voltage opens the filter {low:.2}x at C2, {high:.2}x at C5");
    assert!(
        high > low * 1.2,
        "key voltage must rise with pitch: {low:.2} at C2, {high:.2} at C5"
    );
}

/// Boots with `latch[4]<7>` (VCO 1 Restart) set or clear through the OS's own patch loader.
fn boot_with_restart(fw: &FirmwareImage, on: bool) -> SunboxEngine {
    let mut eng = boot_settled(fw);
    let mut words = eng.edit_buffer_words();
    words[0x22] = (words[0x22] & !0x0080) | (u16::from(on) << 7);
    eng.send_sysex_single_patch_live(0, &words);
    run_midi(&mut eng, 600);
    eng
}

#[test]
fn restart_starts_vco_1_at_the_same_point_on_every_note() {
    let Some(fw) = load_fw_or_skip() else { return };
    // The saw's value in the first sample after each note's gate opens, for notes played at
    // unrelated times on whichever voice the OS picks.
    let starts = |on: bool| -> Vec<f64> {
        let mut eng = boot_with_restart(&fw, on);
        (0..12)
            .map(|i| {
                render(&mut eng, 7_919 + 613 * i);
                let before = eng.bus.voices.each_ref().map(|v| v.latch[2] & 0x80);
                eng.note_on(0, 48, 100);
                let voice = (0..2_000)
                    .find_map(|_| {
                        render(&mut eng, 1);
                        (0..8).find(|&v| before[v] == 0 && eng.bus.voices[v].latch[2] & 0x80 != 0)
                    })
                    .expect("the note must open a gate");
                let start = eng.bus.voices[voice].vco1.raw_out;
                render(&mut eng, 2_000);
                eng.note_off(0, 48, 0);
                start
            })
            .collect()
    };
    let (on, off) = (starts(true), starts(false));
    println!("[RESTART] on {on:.3?}\n[RESTART] off {off:.3?}");
    assert!(
        on.iter().all(|s| s.abs() < 0.03),
        "restarted saw must begin at zero: {on:.3?}"
    );
    let spread =
        off.iter().copied().fold(f64::MIN, f64::max) - off.iter().copied().fold(f64::MAX, f64::min);
    assert!(
        spread > 0.8,
        "a free-running saw starts anywhere: {off:.3?}"
    );
}

#[test]
fn restart_does_not_change_the_level_of_a_note() {
    let Some(fw) = load_fw_or_skip() else { return };
    let level = |on: bool| {
        let mut eng = boot_with_restart(&fw, on);
        // VCO 1 alone: a second oscillator at the same pitch would interfere with it.
        for cc in 22..=24 {
            eng.control_change(0, cc, 0);
        }
        run_midi(&mut eng, 24);
        eng.note_on(0, 48, 100);
        render(&mut eng, 4_410);
        rms(&render(&mut eng, 22_050))
    };
    let ratio = level(true) / level(false);
    assert!(
        (ratio - 1.0).abs() < 0.02,
        "Restart changed the note's level: {ratio:.4}"
    );
}

/// `JoMoX`'s filter tuning (Global -> Tune -> Filter): the firmware loads its "Filter Calib" patch
/// (`0x2D80`), C4 (MIDI 72) is held, and the self-oscillating filter is trimmed until it whistles
/// one octave above VCO 1.
#[test]
fn filter_calibration_patch_whistles_an_octave_above_vco_1() {
    let Some(fw) = load_fw_or_skip() else { return };
    let mut eng = boot_settled(&fw);
    let mut words: [u16; 64] = std::array::from_fn(|i| eng.preset_words(2)[i]);
    words[0x06] = 0; // VCO 1 is only there to beat against; measure the whistle alone
    eng.send_sysex_single_patch_live(0, &words);
    render(&mut eng, 22_050);
    eng.note_on(0, 72, 100);
    render(&mut eng, 22_050);
    let whistle = render(&mut eng, 44_100);
    assert!(rms(&whistle) > 1e-3, "the filter must self-oscillate");
    let rising = whistle
        .windows(2)
        .filter(|w| w[0] < 0.0 && w[1] >= 0.0)
        .count();
    let voice = (eng.bus.active_voice_mask.trailing_zeros() as usize).min(7);
    let vco = eng.bus.voices[voice].vco_freq_hz(0, 2);
    let octaves = (rising as f64 / vco).log2();
    assert!(
        (octaves - 1.0).abs() < 0.05,
        "{rising} Hz against VCO 1 at {vco:.1} Hz: {octaves:.2} octaves"
    );
}

/// CC 59 is the panel's LFO 1 Delay (manual, controller table): the LFO works at full level with
/// the knob at 0, and with Trigger on, a longer delay holds it back at the start of a note.
#[test]
fn lfo_delay_knob_holds_the_lfo_back_at_the_start_of_a_note() {
    let Some(fw) = load_fw_or_skip() else { return };
    let peak_after_note = |delay: u8| {
        let mut eng = boot_settled(&fw);
        for (cc, value) in [(88, 21), (88, 29), (29, 100), (59, delay)] {
            eng.control_change(0, cc, value);
            render(&mut eng, 2_205);
        }
        eng.note_on(0, 60, 100);
        render(&mut eng, 2_205);
        let voice = (eng.bus.active_voice_mask.trailing_zeros() as usize).min(7);
        let mut peak = 0.0f64;
        for _ in 0..8_820 {
            render(&mut eng, 1);
            peak = peak.max(eng.bus.lfo.voice_outputs(voice).0.abs());
        }
        peak
    };
    assert!(
        peak_after_note(0) > 0.9,
        "no delay must leave the LFO at full level"
    );
    assert!(
        peak_after_note(127) < 1e-3,
        "the longest delay must hold the LFO back"
    );
}

/// Runs `eng` with the MIDI clock at `bpm` from clock `first` on, and calls `look` with the number
/// of clocks since the start of the song every 16 samples.
fn play_with_clock(
    eng: &mut SunboxEngine,
    bpm: f64,
    first: i64,
    clocks: i64,
    mut look: impl FnMut(&SunboxEngine, f64),
) {
    let clocks_per_step = bpm * 24.0 / 60.0 * 16.0 / 44_100.0;
    let mut position = first as f64;
    let mut next = first;
    while position < (first + clocks) as f64 {
        if position >= next as f64 {
            eng.midi_clock(next, next == first);
            next += 1;
        }
        render(eng, 16);
        position += clocks_per_step;
        look(eng, position);
    }
}

/// Distance of `position` from the nearest multiple of `period`.
fn off_grid(position: f64, period: f64) -> f64 {
    (position - (position / period).round() * period).abs()
}

#[test]
fn clocked_lfos_restart_on_the_beat() {
    let Some(fw) = load_fw_or_skip() else { return };
    // 0 stands for 256 clocks. The song also starts and jumps to places off the grid.
    for (bpm, divider, first) in [
        (60.0, 24u8, 0),
        (133.0, 12, 0),
        (174.0, 6, 5),
        (120.0, 48, 1_003),
        (300.0, 0, 200),
        (120.0, 24, -30),
    ] {
        let period = if divider == 0 {
            256
        } else {
            i64::from(divider)
        };
        let mut eng = boot_settled(&fw);
        eng.control_change(0, 88, 18); // LFO 1: falling saw
        run_midi(&mut eng, 12);
        let mut words = eng.edit_buffer_words();
        words[0x03] = u16::from(divider) << 8;
        words[0x29] |= 0x0050; // clocked, slow range
        // About half a cycle until the clock restarts it.
        let seconds = period as f64 * 60.0 / 24.0 / bpm;
        words[0x2B] = (0.5 / seconds / 0.0285).min(128.0) as u16;
        eng.send_sysex_single_patch_live(0, &words);
        render(&mut eng, 11_025);

        let mut restarts: Vec<f64> = Vec::new();
        let mut last = eng.bus.lfo.voice_outputs(0).0;
        play_with_clock(&mut eng, bpm, first, period * 5 / 2, |eng, position| {
            let out = eng.bus.lfo.voice_outputs(0).0;
            // The output takes a few steps to follow a restart.
            let is_new = restarts.last().is_none_or(|&at| position - at > 1.0);
            if (out - last).abs() > 0.01 && is_new {
                restarts.push(position);
            }
            last = out;
        });
        // Until the first beat the LFO runs on from before.
        let first_beat = (first + period - 1).div_euclid(period) * period;
        restarts.retain(|&at| at >= first_beat as f64);
        assert!(
            (2..=3).contains(&restarts.len())
                && restarts.iter().all(|&at| off_grid(at, period as f64) < 0.3),
            "{bpm} BPM, every {period} clocks from {first}: {restarts:?}"
        );
    }
}

/// Positions in the song at which a note starts while [`play_with_clock`] runs.
fn note_starts(eng: &mut SunboxEngine, bpm: f64, first: i64, clocks: i64) -> Vec<f64> {
    let gates = |eng: &SunboxEngine| {
        let gate = |v: &sunbox_core::voice::AnalogVoice| v.latch[2] & 0x80 != 0;
        eng.bus.voices.iter().map(gate).collect::<Vec<_>>()
    };
    let mut starts = Vec::new();
    let mut before = gates(eng);
    play_with_clock(eng, bpm, first, clocks, |eng, position| {
        let now = gates(eng);
        starts.extend(
            before
                .iter()
                .zip(&now)
                .filter(|(was, is)| !**was && **is)
                .map(|_| position),
        );
        before = now;
    });
    starts
}

#[test]
fn the_arpeggiator_steps_with_the_clock() {
    let Some(fw) = load_fw_or_skip() else { return };
    // Clocks of the step lengths 1/32, 1/16, 1/16 dotted, 1/8, 1/8 dotted, 1/4 and 1/2.
    for (length, step) in (0u8..).zip([3, 6, 9, 12, 18, 24, 48]) {
        let mut eng = boot_settled(&fw);
        eng.set_arpeggiator(Arpeggiator {
            on: true,
            length,
            ..Arpeggiator::default()
        });
        render(&mut eng, 4_410);
        eng.note_on(0, 48, 100);
        eng.note_on(0, 55, 100);
        let on_grid = |starts: &[f64]| starts.iter().all(|&at| off_grid(at, step as f64) < 0.4);

        let starts = note_starts(&mut eng, 120.0, 0, step * 6);
        assert!(
            starts.len() == 6 && on_grid(&starts),
            "every {step} clocks: {starts:?}"
        );
        // The song jumps to a place off the grid.
        let starts = note_starts(&mut eng, 120.0, 1_000 * step - 2, step * 6);
        assert!(
            starts.len() == 6 && on_grid(&starts),
            "every {step} clocks: {starts:?}"
        );
        // Another key is pressed at the start of the song.
        eng.note_on(0, 60, 100);
        let starts = note_starts(&mut eng, 120.0, 0, step * 6);
        assert!(
            starts.len() == 6 && on_grid(&starts),
            "every {step} clocks: {starts:?}"
        );
    }
}

#[test]
fn arpeggiator_settings_work_like_its_menu() {
    let Some(fw) = load_fw_or_skip() else { return };
    let mut eng = boot_settled(&fw);
    let sounding = |eng: &SunboxEngine| {
        let gated = |v: &&sunbox_core::voice::AnalogVoice| v.latch[2] & 0x80 != 0;
        eng.bus.voices.iter().filter(gated).count()
    };
    let latched = Arpeggiator {
        on: true,
        latch: true,
        chord: true,
        length: 6,
        ..Arpeggiator::default()
    };
    eng.set_arpeggiator(latched);
    render(&mut eng, 4_410);
    for note in [48, 55, 60] {
        eng.note_on(0, note, 100);
    }
    play_with_clock(&mut eng, 120.0, 0, 12, |_, _| ());
    assert_eq!(sounding(&eng), 3, "a chord");
    for note in [48, 55, 60] {
        eng.note_off(0, note, 0);
    }
    play_with_clock(&mut eng, 120.0, 0, 60, |_, _| ());
    assert_eq!(sounding(&eng), 3, "held by the latch");
    eng.set_arpeggiator(Arpeggiator {
        latch: false,
        ..latched
    });
    render(&mut eng, 4_410);
    assert_eq!(sounding(&eng), 0, "released with the latch");

    eng.note_on(0, 48, 100);
    play_with_clock(&mut eng, 120.0, 0, 12, |_, _| ());
    eng.set_arpeggiator(Arpeggiator::default());
    render(&mut eng, 4_410);
    assert_eq!(sounding(&eng), 0, "switched off");
    eng.note_off(0, 48, 0);
    eng.note_on(0, 60, 100);
    render(&mut eng, 4_410);
    assert_eq!(sounding(&eng), 1, "plays as usual again");
}

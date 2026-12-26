//! Top-level Sunbox Pure-Silicon Emulator Engine (`SunboxEngine`).
//!
//! Orchestrates:
//! - Microchip PIC17C44 (`4.0 MHz` `F_cyc`) executing unmodified synth OS firmware
//! - Texas Instruments TMS320C25 (`35.38 kHz` native loop) executing embedded 759-word RCO DSP
//! - `PORTB<3>` 1-wire serial dual-LFO co-processor
//! - 8× Discrete Analog Voice Cards powered by CB-SPMP VCO 1 & VCO 2

use std::mem::take;
use std::ops::Range;
use std::time::Instant;

use crate::bus::SunboxBus;
use crate::loader::FirmwareImage;
use crate::pic17c44::{PIC_FCYC_HZ, Pic17c44};
use crate::tms320c25::RCO_NATIVE_RATE_HZ;
use crate::voice::{AnalogVoice, FAST_STEPS, Feed, FilterBank, TanhAdaa};

/// Diagnostic report returned after booting unmodified synth OS firmware on emulated silicon.
#[derive(Debug, Clone)]
pub struct BootReport {
    /// Wall-clock milliseconds spent executing the boot sequence.
    pub wall_ms: f64,
    /// Total PIC17C44 `F_cyc` (4 MHz) cycles executed during boot.
    pub pic_cycles: u64,
    /// Emulated hardware milliseconds elapsed during boot.
    pub emulated_ms: f64,
    /// Two 24-character HD44780 LCD lines rendered by the firmware during boot.
    pub lcd_lines: [String; 2],
    /// True if the `"SunSyn Panel 1.0"` boot handshake completed cleanly.
    pub panel_ok: bool,
    /// True if the TMS320C25 RCO DSP firmware was downloaded and released from reset.
    pub dsp_running: bool,
    /// Number of 13-bit CV mux strobes latched on Voice 0 during boot.
    pub voice0_cv_writes: u64,
}

/// A change to some settings of the current Single patch.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SingleEdit {
    words: [u16; 64],
    /// The bits of `words` that the edit changes.
    changed: [u16; 64],
}

impl SingleEdit {
    /// The edit that turns the patch `old` into `new`.
    #[must_use]
    pub fn between(old: &[u16; 64], new: &[u16; 64]) -> Self {
        Self {
            words: *new,
            changed: std::array::from_fn(|i| old[i] ^ new[i]),
        }
    }

    /// The whole patch after the edit.
    #[must_use]
    pub const fn words(&self) -> &[u16; 64] {
        &self.words
    }

    /// Whether the edit leaves the patch as it was.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.changed == [0; 64]
    }

    /// Adds a `later` edit.
    fn add(&mut self, later: &Self) {
        later.apply_to(&mut self.words);
        for (changed, later) in self.changed.iter_mut().zip(later.changed) {
            *changed |= later;
        }
    }

    fn apply_to(&self, words: &mut [u16; 64]) {
        for ((word, new), changed) in words.iter_mut().zip(self.words).zip(self.changed) {
            *word = (*word & !changed) | (new & changed);
        }
    }

    /// The routines of the OS that send the changed settings on, last one first.
    fn routines(&self) -> impl Iterator<Item = u16> {
        let any = |words: Range<usize>| self.changed[words].iter().any(|&bits| bits != 0);
        let [rco_octaves, rco_bank] = [0x00F0, 0xFF00].map(|bits| self.changed[0x02] & bits != 0);
        [
            (0x63A2, any(0x00..0x02) || rco_octaves), // tunes the held notes
            (0x4976, any(0x35..0x36) || any(0x3A..0x40)), // display: pan, output, name
            (0x469A, any(0x29..0x2D)),                // LFOs
            (0x691D, any(0x20..0x25)),                // switches of the voices
            (0x5257, rco_bank || any(0x08..0x0C) || any(0x27..0x29)), // RCO waves, loops, FM
            (0x0CC6, any(0x35..0x36)),                // pan
        ]
        .into_iter()
        .filter_map(|(routine, needed)| needed.then_some(routine))
    }

    /// Whether the edit leaves the levels alone that velocity and controllers modulate for each
    /// voice (low bytes of words `0x04..=0x1F`).
    fn is_for_panel(&self) -> bool {
        self.changed[0x04..0x0C]
            .iter()
            .all(|bits| bits.to_le_bytes()[0] == 0)
            && self.changed[0x0C..0x20] == [0; 0x14]
    }

    /// The bits of word `index` that the edit changes.
    #[must_use]
    pub const fn changed(&self, index: usize) -> u16 {
        self.changed[index]
    }
}

/// The registers of the OS (RAM bank, address) that hold the low and the high byte of a word of the
/// current Single patch, as its `Load Single` routine fills them (`0x0D3C..=0x0DC3`, `0x475A`).
const fn panel_registers(word: usize) -> [Option<(usize, usize)>; 2] {
    const fn both(bank: usize, low: usize, high: usize) -> [Option<(usize, usize)>; 2] {
        [Some((bank, low)), Some((bank, high))]
    }
    const fn high(bank: usize, addr: usize) -> [Option<(usize, usize)>; 2] {
        [None, Some((bank, addr))]
    }
    match word {
        0x00 => both(0, 0x35, 0x60), // RCO 1 fine, VCO 1 octave
        0x01 => both(0, 0x36, 0x61), // RCO 2 fine, VCO 2 octave
        0x02 => both(0, 0x6E, 0x3B), // key and glide mode, RCO octaves; RCO bank
        0x03 => both(0, 0xD2, 0xF0), // arpeggio and clock divider
        0x04..=0x07 => high(0, 0x45 + 2 * (word - 0x04)), // controller targets
        0x08 => high(1, 0xCB),       // RCO loop start
        0x09 => high(1, 0xCD),       // RCO sample start
        0x0A => high(1, 0xC9),       // RCO FM
        0x0B => high(1, 0xCA),       // RCO fine loop
        0x20..=0x24 => both(1, 0x42 + 2 * (word - 0x20), 0x43 + 2 * (word - 0x20)), // switches
        0x25 => both(1, 0xBE, 0x26), // morph, glide
        0x26 => both(0, 0xD1, 0x33), // VCO 2 detune, tune
        0x27 => both(0, 0x6C, 0xE6), // RCO 1 wave, loop range
        0x28 => both(0, 0x6D, 0xE7), // RCO 2 wave, loop range
        0x29 => both(0, 0xC0, 0xC1), // LFO modes
        0x2A => both(0, 0xC2, 0xC3), // LFO delays
        0x2B => both(0, 0xC5, 0xC4), // LFO 1 speed
        0x2C => both(0, 0xC7, 0xC6), // LFO 2 speed
        0x2D..=0x34 => both(0, 0xA0 + 2 * (word - 0x2D), 0xA1 + 2 * (word - 0x2D)), // velocity
        0x35 => [Some((1, 0xB6)), Some((0, 0xE8))], // output, pan
        0x36..=0x39 => both(0, 0x44 + 2 * (word - 0x36), 0x40 + (word - 0x36)), // controllers
        _ => [None, None],
    }
}

/// The arpeggiator of the OS (Global -> Arpgi), which belongs to no patch. It steps with the MIDI
/// clock ([`SunboxEngine::midi_clock`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Arpeggiator {
    pub on: bool,
    /// Keeps playing after the keys are released.
    pub latch: bool,
    /// Plays all held notes at once.
    pub chord: bool,
    /// Octaves to run through, less one (`0..=3`).
    pub octaves: u8,
    /// Length of a step (`0..=6`): 1/32, 1/16, 1/16 dotted, 1/8, 1/8 dotted, 1/4 or 1/2.
    pub length: u8,
    /// Way through the octaves (`0..=2`): up, down, or up and down.
    pub direction: u8,
    /// Variation of the way through the octaves (`0..=63`).
    pub scheme: u8,
}

/// Clocks up to and including the next one whose number divides by `period`, if clock `index` is
/// the next to come.
#[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
fn clocks_left(index: i64, period: u16) -> u16 {
    let period = i64::from(period);
    (period - (index - 1).rem_euclid(period)) as u16
}

/// Pure-silicon Sunbox synthesizer engine.
#[derive(Clone)]
pub struct SunboxEngine {
    /// Main control CPU (Microchip PIC17C44 @ 16 MHz / 4 MIPS).
    pub cpu: Pic17c44,
    /// 64K × 16-bit external bus, NVRAM, TMS320C25 DSP, Wave Flash, LFOs, and 8 Analog Voices.
    pub bus: SunboxBus,
    sample_rate_hz: f64,
    pic_cycles_per_sample: f64,
    rco_frames_per_sample: f64,
    pic_cyc_acc: f64,
    rco_phase_acc: f64,
    /// 5 Hz analog output DC-blocking high-pass state (L, R).
    dc_x_prev: [f64; 2],
    dc_y_prev: [f64; 2],
    dc_coeff: f64,
    /// ADAA1 stereo master analog summing-bus saturator (transparent below -4 dBFS, smooth glue above).
    master_adaa: [TanhAdaa; 2],
    /// Smoothed master volume gain (prevents zipper clicks on CC 7 / Master Vol sweeps).
    master_vol_s: f64,
    master_tuning_hz: f64,
    fast_modulation: bool,
    booted: bool,
    /// Stored contents of Single slot 0. The NVRAM slot itself doubles as the load buffer for
    /// live edits ([`Self::send_sysex_single_patch_live`]), which must not destroy the preset.
    preset0: [u16; 64],
    /// Single patch most recently loaded through the firmware.
    live_single: [u16; 64],
    /// What [`Self::edit_single`] still has to hand to the firmware.
    pending_edit: Option<SingleEdit>,
    arpeggiator: Option<Arpeggiator>,
    /// Whether the firmware still has to take over [`Self::arpeggiator`].
    arpeggiator_due: bool,
}

impl SunboxEngine {
    /// Creates an unbooted engine at `sample_rate_hz` (compiles and renders silence cleanly
    /// until a user-supplied synth OS image is loaded via [`Self::load_firmware`]).
    #[must_use]
    pub fn new(sample_rate_hz: f64) -> Self {
        let sr = sample_rate_hz.max(8_000.0);
        let mut eng = Self {
            cpu: Pic17c44::new(),
            bus: SunboxBus::new(sr),
            sample_rate_hz: sr,
            pic_cycles_per_sample: PIC_FCYC_HZ / sr,
            rco_frames_per_sample: RCO_NATIVE_RATE_HZ / sr,
            pic_cyc_acc: 0.0,
            rco_phase_acc: 0.0,
            dc_x_prev: [0.0; 2],
            dc_y_prev: [0.0; 2],
            dc_coeff: 0.9993,
            master_adaa: [TanhAdaa::default(); 2],
            master_vol_s: 0.56,
            master_tuning_hz: 440.0,
            fast_modulation: false,
            booted: false,
            preset0: [0; 64],
            live_single: [0; 64],
            pending_edit: None,
            arpeggiator: None,
            arpeggiator_due: false,
        };
        eng.set_sample_rate(sr);
        eng
    }

    /// Updates the host audio sample rate.
    pub fn set_sample_rate(&mut self, sample_rate_hz: f64) {
        let sr = sample_rate_hz.max(8_000.0);
        self.sample_rate_hz = sr;
        self.pic_cycles_per_sample = PIC_FCYC_HZ / sr;
        self.rco_frames_per_sample = RCO_NATIVE_RATE_HZ / sr;
        self.dc_coeff = (-std::f64::consts::TAU * 5.0 / sr).exp();
        self.bus.set_sample_rate(sr);
    }

    /// Returns the configured host audio sample rate (Hz).
    #[must_use]
    pub const fn sample_rate(&self) -> f64 {
        self.sample_rate_hz
    }

    /// Returns `true` once the unmodified synth OS firmware has booted into its main loop.
    #[must_use]
    pub const fn is_booted(&self) -> bool {
        self.booted
    }

    /// Returns the count of currently sounding voices (`0..=8`).
    #[must_use]
    pub fn active_voices(&self) -> usize {
        self.bus.voices.iter().filter(|v| v.is_sounding()).count()
    }

    /// Sets master A4 reference tuning in Hz (default `440.0`).
    pub fn set_master_tuning_hz(&mut self, a4_hz: f64) {
        self.master_tuning_hz = a4_hz.clamp(415.0, 466.0);
        self.bus.set_tuning_hz(self.master_tuning_hz);
    }

    /// Sets whether voices that modulate with an oscillator or noise compute their modulation four
    /// times per sample (default off). It takes up to twice the CPU time, and holds from the next
    /// note on.
    pub fn set_fast_modulation(&mut self, on: bool) {
        self.fast_modulation = on;
        self.bus.set_fast_modulation(on);
    }

    /// Reads the running firmware's live 64-word Single Patch edit buffer
    /// (`0x8300..=0x831F` + `0x8400..=0x841F`).
    #[must_use]
    pub fn edit_buffer_words(&self) -> [u16; 64] {
        let mut out = [0u16; 64];
        out[0..32].copy_from_slice(&self.bus.sram[0x0300..0x0320]);
        out[32..64].copy_from_slice(&self.bus.sram[0x0400..0x0420]);
        out
    }

    /// Reads a Single preset slot (`0..=255`) from external SRAM (`0x8500 + p * 0x40`).
    #[must_use]
    pub fn preset_words(&self, program: u8) -> [u16; 64] {
        if program == 0 {
            return self.preset0;
        }
        let mut out = [0u16; 64];
        let base = 0x0500 + usize::from(program) * 0x40;
        out.copy_from_slice(&self.bus.sram[base..base + 64]);
        out
    }

    /// Decodes the 12-character ASCII patch name from the active edit buffer (`0x841A..=0x841F`).
    #[must_use]
    pub fn edit_patch_name(&self) -> String {
        decode_patch_name(&self.bus.sram[0x041A..=0x041F])
    }

    /// Loads an external RCO Wave Flash binary (`1,048,576` bytes = 8 banks, or `131,072` bytes = bank 0).
    ///
    /// # Errors
    /// Returns an error if the byte length is unsupported.
    pub fn load_wave_rom_bytes(&mut self, bytes: &[u8]) -> Result<(), String> {
        const FULL_BYTES: usize = crate::cc0_rom::WAVE_BANKS * crate::cc0_rom::BANK_WORDS * 2;
        const ONE_BANK_BYTES: usize = crate::cc0_rom::BANK_WORDS * 2;
        if bytes.len() == FULL_BYTES {
            for (dst, chunk) in self
                .bus
                .wave_flash
                .banks
                .iter_mut()
                .zip(bytes.chunks_exact(2))
            {
                *dst = u16::from_le_bytes([chunk[0], chunk[1]]);
            }
            Ok(())
        } else if bytes.len() == ONE_BANK_BYTES {
            for (dst, chunk) in self.bus.wave_flash.banks[..crate::cc0_rom::BANK_WORDS]
                .iter_mut()
                .zip(bytes.chunks_exact(2))
            {
                *dst = u16::from_le_bytes([chunk[0], chunk[1]]);
            }
            Ok(())
        } else {
            Err(format!(
                "expected 1,048,576 bytes (8 banks) or 131,072 bytes (1 bank), got {} bytes",
                bytes.len()
            ))
        }
    }

    /// Restores the open-license CC0 1.0 default 8-bank RCO Wave Flash.
    pub fn reset_cc0_wave_rom(&mut self) {
        self.bus.wave_flash = crate::cc0_rom::WaveFlash::generate_cc0();
    }

    /// Reads 256 canonical forward-order samples (`[-1.0, 1.0]`) for `(bank, wave_id)` directly
    /// from the live TMS320C25 external Wave Flash.
    #[must_use]
    pub fn read_wave_samples(&self, bank: u8, wave_id: u8) -> [f32; 256] {
        self.bus.wave_flash.read_wave_samples(bank, wave_id)
    }

    /// Hot-writes one 256-sample Q15 wave page into the live TMS320C25 external Wave Flash.
    pub fn write_wave_page(&mut self, bank: u8, wave_id: u8, samples: &[i16; 256]) {
        self.bus.wave_flash.write_wave_page(bank, wave_id, samples);
    }

    /// Exports all 8 banks (`1,048,576` bytes LE) of the live external Wave Flash.
    #[must_use]
    pub fn export_wave_rom_bytes(&self) -> Vec<u8> {
        self.bus.wave_flash.to_le_bytes()
    }

    /// Reads a Multi preset slot (`0..=127`, 34 words) from external NVRAM (`0xC500 + m * 0x22`).
    #[must_use]
    pub fn multi_preset_words(&self, multi_idx: u8) -> [u16; 34] {
        let mut out = [0u16; 34];
        let base = 0x4500 + usize::from(multi_idx & 0x7F) * 0x22;
        out.copy_from_slice(&self.bus.sram[base..base + 34]);
        out
    }

    /// Stores a 64-word Single preset into battery-backed NVRAM slot `slot` (`0..=255`).
    pub fn store_single_preset_words(&mut self, slot: u8, words: &[u16; 64]) {
        if slot == 0 {
            self.preset0 = *words;
        }
        self.write_nvram_single(slot, words);
    }

    /// Stores a 34-word Multi preset into battery-backed NVRAM slot `slot` (`0..=127`).
    pub fn store_multi_preset_words(&mut self, slot: u8, words: &[u16; 34]) {
        let base = 0x4500 + usize::from(slot & 0x7F) * 0x22;
        self.bus.sram[base..base + 34].copy_from_slice(words);
    }

    /// Puts the stored Single preset 0 back into its NVRAM slot. Needed before the firmware
    /// itself reads the slot (Program Change 0, or a Multi that references Single 0).
    pub fn restore_preset0(&mut self) {
        let words = self.preset0;
        self.write_nvram_single(0, &words);
    }

    fn write_nvram_single(&mut self, slot: u8, words: &[u16; 64]) {
        let base = 0x0500 + usize::from(slot) * 0x40;
        self.bus.sram[base..base + 64].copy_from_slice(words);
    }

    /// Arms the PIC17C44 firmware's SysEx Bulk Receive gate (`0x25<7> = 1`, `0x26<3> = 0`,
    /// identical to front-panel menu routine `0x55AA..=0x55AB`) without erasing any Wave Flash bank.
    pub fn arm_sysex_bulk_receive(&mut self) {
        self.cpu.gpr[0][0x25 - 0x20] |= 0x80;
        self.cpu.gpr[0][0x26 - 0x20] &= !0x08;
    }

    /// Switches into Single mode (`0x22<0> = 0`), sets Bank A/B (`0x58<7> = slot >> 7`), and
    /// triggers the running PIC17C44 firmware's real `Load Single` (`0x48E5`) via MIDI Program
    /// Change (`0xC0 | ch, slot & 0x7F`) without overwriting NVRAM slot 0.
    pub fn select_single_preset_live(&mut self, ch: u8, slot: u8) {
        self.live_single = self.preset_words(slot);
        if slot == 0 {
            self.restore_preset0();
        }
        self.cpu.gpr[0][0x22 - 0x20] &= !0x01;
        if (slot & 0x80) != 0 {
            self.cpu.gpr[0][0x58 - 0x20] |= 0x80;
        } else {
            self.cpu.gpr[0][0x58 - 0x20] &= !0x80;
        }
        self.program_change(ch, slot & 0x7F);
    }

    /// Loads `words` through NVRAM slot 0 (`0x8500..=0x853F`; the stored preset 0 is kept) and sends a
    /// real MIDI Program Change (`0xC0 | ch, 0x00`) through the PIC17C44 USART RX FIFO so the
    /// unmodified OS v2.02 executes `0x48E5` (`Load Single`) in `< 1 ms` — unpacking all 64
    /// words into PIC RAM, TMS320C25 DSP, LFOs, and all 8 analog voice cards without triggering
    /// the 320 ms `F7` full-OS FRAM checksum stall (`0x0A09`) or erasing Wave Flash!
    pub fn send_sysex_single_patch_live(&mut self, ch: u8, words: &[u16; 64]) {
        // Ensure Single mode (0x22<0> = 0) and Bank A (0x58<7> = 0) so PC 0 loads 0x8500..0x853F.
        self.cpu.gpr[0][0x22 - 0x20] &= !0x01;
        self.cpu.gpr[0][0x58 - 0x20] &= !0x80;
        self.live_single = *words;
        self.write_nvram_single(0, words);
        self.program_change(ch, 0);
    }

    /// Makes `edit` the way the front panel does: sets the registers of the settings and calls the
    /// routines that send them on. Loading the patch instead ([`Self::send_sysex_single_patch_live`])
    /// would reset the velocity of held notes.
    ///
    /// The firmware takes the edit over after the MIDI bytes that are already waiting; a Program
    /// Change sent before that replaces it. Returns `false`, and does nothing, if the patch has to
    /// be loaded: in Multi mode, and for the levels that velocity modulates, which have CCs.
    pub fn edit_single(&mut self, edit: &SingleEdit) -> bool {
        let is_multi = self.cpu.gpr[0][0x22 - 0x20] & 0x01 != 0;
        if is_multi || !edit.is_for_panel() {
            return false;
        }
        edit.apply_to(&mut self.live_single);
        match &mut self.pending_edit {
            Some(pending) => pending.add(edit),
            none => *none = Some(edit.clone()),
        }
        true
    }

    /// Sets the arpeggiator the way its menu does. The setting survives loading another OS.
    pub fn set_arpeggiator(&mut self, arpeggiator: Arpeggiator) {
        if self.arpeggiator != Some(arpeggiator) {
            self.arpeggiator = Some(arpeggiator);
            self.arpeggiator_due = true;
        }
    }

    fn apply_arpeggiator(&mut self, arp: Arpeggiator) {
        /// Releases all notes.
        const RELEASE: u16 = 0x113E;
        /// Takes over the speed and step length, and releases all notes if the arpeggiator is off.
        const TAKE_OVER: u16 = 0x476F;
        const ON: u8 = 0x20;
        const LATCH: u8 = 0x40;
        const CHORD: u8 = 0x80;

        let flag = |set: bool, bit: u8| if set { bit } else { 0 };
        let mode = &mut self.cpu.gpr[0][0x64 - 0x20];
        let before = *mode;
        *mode = before & !(ON | LATCH | CHORD | 0x03)
            | flag(arp.on, ON)
            | flag(arp.latch, LATCH)
            | flag(arp.chord, CHORD)
            | arp.octaves.min(3);
        let is_unlatched = before & LATCH != 0 && !arp.latch;
        let is_switched = (before & ON != 0) != arp.on;

        let globals = &mut self.cpu.gpr[1];
        globals[0xC1 - 0x20] = 0; // speed: MIDI clock
        globals[0xC4 - 0x20] = arp.length.min(6);
        globals[0xC6 - 0x20] = arp.direction.min(2) << 6 | arp.scheme.min(63);

        if arp.on || is_switched {
            self.cpu.call(TAKE_OVER);
        }
        if is_unlatched && arp.on {
            self.cpu.call(RELEASE);
        }
    }

    /// Sends a MIDI Clock, the one with number `index` (24 to a quarter note, 0 at the start of
    /// the song). `starts` marks the first one after the song started or jumped.
    ///
    /// A MIDI cable carries no song position, so on the hardware the LFOs and the arpeggiator
    /// count from wherever the clock began. Here their counters follow the position, which puts
    /// them on the beat after a jump or a change of the divider too.
    #[allow(clippy::cast_possible_truncation)]
    pub fn midi_clock(&mut self, index: i64, starts: bool) {
        const CLOCK: u8 = 0xF8;
        if !self.cpu.is_midi_pending(CLOCK) {
            let globals = &mut self.cpu.gpr[0];
            let lfo_period = match globals[0xF0 - 0x20] {
                0 => 256,
                clocks => u16::from(clocks),
            };
            globals[0xF1 - 0x20] = clocks_left(index, lfo_period) as u8;
            if starts {
                globals[0x24 - 0x20] &= 0x7F;
            }
            let arp = &mut self.cpu.gpr[1];
            arp[0xC2 - 0x20] = clocks_left(index, 3) as u8;
            if starts {
                // Begin with the first note, as at a MIDI Start (`0x09EC`), on the next step.
                arp[0xC0 - 0x20] = 1;
                arp[0xC7 - 0x20] = 0;
                let step = u16::from(arp[0xC5 - 0x20]) + 1; // in 1/32 notes
                let next = (index + 2).div_euclid(3);
                arp[0xC3 - 0x20] = clocks_left(next, step) as u8;
            }
        }
        self.send_midi(&[CLOCK]);
    }

    /// Runs the PIC17C44 for `cycles` and hands the pending edit and arpeggiator settings over on
    /// the way, at the first point of its main loop with no MIDI or patch load left to handle.
    fn run_cycles_and_hand_over(&mut self, cycles: u64) {
        /// In the main loop, where RAM bank 0 has just been selected.
        const MAIN_LOOP: u16 = 0x4005;

        let end = self.cpu.cycles + cycles;
        while self.cpu.cycles < end {
            let load_due = self.cpu.gpr[0][0] & 0x04 != 0;
            if self.cpu.pc == MAIN_LOOP && !load_due && self.cpu.pending_midi_rx() == 0 {
                if let Some(edit) = self.pending_edit.take() {
                    self.make_edit(&edit);
                }
                if take(&mut self.arpeggiator_due)
                    && let Some(arpeggiator) = self.arpeggiator
                {
                    self.apply_arpeggiator(arpeggiator);
                }
                self.cpu.run_cycles(end - self.cpu.cycles, &mut self.bus);
                return;
            }
            self.cpu.step(&mut self.bus);
        }
    }

    fn make_edit(&mut self, edit: &SingleEdit) {
        let mut words = self.edit_buffer_words();
        edit.apply_to(&mut words);
        self.bus.sram[0x0300..0x0320].copy_from_slice(&words[..0x20]);
        self.bus.sram[0x0400..0x0420].copy_from_slice(&words[0x20..]);

        for (i, (word, changed)) in edit.words.iter().zip(edit.changed).enumerate() {
            let bytes = word.to_le_bytes().into_iter().zip(changed.to_le_bytes());
            for ((byte, changed), register) in bytes.zip(panel_registers(i)) {
                if let Some((bank, addr)) = register
                    && changed != 0
                {
                    self.cpu.gpr[bank][addr - 0x20] = byte;
                }
            }
        }
        // The OS keeps the speed of the panning apart as well (`0x0D9E`).
        let [_, pan_changed] = edit.changed[0x35].to_le_bytes();
        if pan_changed != 0 {
            let [_, pan] = edit.words[0x35].to_le_bytes();
            self.cpu.gpr[0][0x5D - 0x20] = pan >> 3;
        }
        for routine in edit.routines() {
            self.cpu.call(routine);
        }
    }

    /// Switches Single/Multi mode (`0x22<0>`) and, when `enabled` is true, updates Multi NVRAM
    /// slot `multi_idx` (`0xC500 + m * 0x22`) and triggers the running PIC17C44 firmware's
    /// real `Load Multi` routine (`0x49AE`) via MIDI Program Change (`0xC0 | ch, multi_idx`).
    pub fn apply_multi_mode(
        &mut self,
        ch: u8,
        enabled: bool,
        multi_idx: u8,
        multi_words: &[u16; 34],
    ) {
        let m = multi_idx & 0x7F;
        self.store_multi_preset_words(m, multi_words);
        if enabled {
            self.restore_preset0();
            self.cpu.gpr[0][0x22 - 0x20] |= 0x01;
            self.program_change(ch, m);
        } else {
            let words = self.live_single;
            self.send_sysex_single_patch_live(ch, &words);
        }
    }

    /// Loads unmodified synth OS firmware into FRAM, seeds factory-clean NVRAM, resets both
    /// CPUs, and runs the genuine BIOS v1.00 -> OS v2.02 boot sequence until the OS enters its
    /// playable main loop (`0x4003..=0x402A`) and finishes its initial 32-channel CV mux scan.
    ///
    /// # Errors
    /// Returns an error if the firmware fails to reach OS ready state within the cycle budget.
    pub fn load_firmware(&mut self, fw: &FirmwareImage) -> Result<BootReport, String> {
        /// Boot budget: 15 emulated seconds.
        const MAX_BOOT_CYCLES: u64 = 60_000_000;
        const CHUNK: u64 = 5_000;

        let t0 = Instant::now();
        self.booted = false;
        self.pending_edit = None;
        self.pic_cyc_acc = 0.0;
        self.rco_phase_acc = 0.0;
        self.dc_x_prev = [0.0; 2];
        self.dc_y_prev = [0.0; 2];
        self.master_adaa = [TanhAdaa::default(); 2];
        self.master_vol_s = 0.56;

        // Load unmodified OS words into FRAM and seed clean factory NVRAM/calibration.
        self.bus.fram.copy_from_slice(&fw.words[..]);
        self.bus.seed_factory_nvram();
        self.preset0.copy_from_slice(&self.bus.sram[0x0500..0x0540]);
        self.live_single = self.preset0;
        self.bus.dsp = crate::tms320c25::Tms320c25::new();
        self.bus.lfo = crate::lfo::LfoCoProc::new();
        self.bus.lcd = crate::bus::Hd44780Lcd::default();
        self.bus.mmio_writes = 0;
        self.bus.active_voice_mask = 0;
        for (i, v) in self.bus.voices.iter_mut().enumerate() {
            *v = AnalogVoice::new(i, self.sample_rate_hz);
        }
        self.bus.filters = FilterBank::new(&self.bus.voices);
        self.bus.set_tuning_hz(self.master_tuning_hz);
        self.bus.set_fast_modulation(self.fast_modulation);
        self.cpu.reset();

        // Execute genuine BIOS + OS boot.
        let mut reached_main_loop = false;
        while self.cpu.cycles < MAX_BOOT_CYCLES {
            self.cpu.run_cycles(CHUNK, &mut self.bus);
            if !self.bus.dsp.held_in_reset {
                // Step TMS320C25 through its init (`0x0020..0x0045`) and into main loop.
                self.bus.dsp.run_one_frame(&self.bus.wave_flash);
            }
            if self.cpu.os_active()
                && self.bus.panel_handshake_done()
                && (0x4003..=0x402A).contains(&self.cpu.pc)
                && self.bus.voices[0].cv_write_count >= 32
            {
                reached_main_loop = true;
                break;
            }
        }

        if !reached_main_loop {
            return Err(format!(
                "synth OS boot did not reach ready state within {MAX_BOOT_CYCLES} cycles \
                 (PC=0x{:04X}, os_active={}, panel_ok={}, dsp_reset={}, cv_writes={}, lcd={:?})",
                self.cpu.pc,
                self.cpu.os_active(),
                self.bus.panel_handshake_done(),
                self.bus.dsp.held_in_reset,
                self.bus.voices[0].cv_write_count,
                self.bus.lcd.lines()
            ));
        }

        // Run one extra 32-channel CV scan + Master Vol ramp settling (~80 ms emulated)
        // so Master Vol (`0x8002` ch 8) reaches target and all 8 voice CVs are settled.
        let settle_end = self.cpu.cycles + 320_000;
        while self.cpu.cycles < settle_end {
            self.cpu.run_cycles(2_000, &mut self.bus);
            if !self.bus.dsp.held_in_reset {
                self.bus.dsp.run_one_frame(&self.bus.wave_flash);
            }
        }

        self.booted = true;
        self.arpeggiator_due = self.arpeggiator.is_some();
        #[allow(clippy::cast_precision_loss)]
        let emulated_ms = (self.cpu.cycles as f64) * 1_000.0 / PIC_FCYC_HZ;
        Ok(BootReport {
            wall_ms: t0.elapsed().as_secs_f64() * 1_000.0,
            pic_cycles: self.cpu.cycles,
            emulated_ms,
            lcd_lines: self.bus.lcd.lines(),
            panel_ok: self.bus.panel_handshake_done(),
            dsp_running: !self.bus.dsp.held_in_reset && self.bus.dsp.frame_count > 0,
            voice0_cv_writes: self.bus.voices[0].cv_write_count,
        })
    }

    /// Sends raw MIDI bytes (Note On/Off, CC, Program Change, Pitch Bend, SysEx, Clock)
    /// into the PIC17C44 hardware USART RX FIFO at 31,250 bps.
    pub fn send_midi(&mut self, bytes: &[u8]) {
        self.cpu.enqueue_midi(bytes);
    }

    /// Helper: sends a MIDI Note On (`0x90 | ch, note, vel`) through the hardware USART.
    pub fn note_on(&mut self, ch: u8, note: u8, velocity: u8) {
        self.send_midi(&[0x90 | (ch & 0x0F), note & 0x7F, velocity & 0x7F]);
    }

    /// Helper: sends a MIDI Note Off (`0x80 | ch, note, vel`) through the hardware USART.
    pub fn note_off(&mut self, ch: u8, note: u8, velocity: u8) {
        self.send_midi(&[0x80 | (ch & 0x0F), note & 0x7F, velocity & 0x7F]);
    }

    /// Helper: sends a MIDI Control Change (`0xB0 | ch, cc, val`) through the hardware USART.
    pub fn control_change(&mut self, ch: u8, cc: u8, value: u8) {
        self.send_midi(&[0xB0 | (ch & 0x0F), cc & 0x7F, value & 0x7F]);
    }

    /// Helper: sends a MIDI Program Change (`0xC0 | ch, program`) through the hardware USART.
    /// It replaces an edit that is still waiting ([`Self::edit_single`]).
    pub fn program_change(&mut self, ch: u8, program: u8) {
        self.pending_edit = None;
        self.send_midi(&[0xC0 | (ch & 0x0F), program & 0x7F]);
    }

    /// Sends the live Sunbox Wave Bank Select SysEx (`F0 31 0D 79 <bank> F7`),
    /// verified at `0x0AE5 -> 0x0B21`: selects RCO Wave Bank (`0..=7`) in PIC17C44 RAM `0x3B`
    /// and arms bulk SysEx receive (`0x25<7> = 1`) on `F7` (`0x0A56`).
    pub fn send_sysex_wave_bank(&mut self, bank: u8) {
        self.send_midi(&[0xF0, 0x31, 0x0D, 0x79, bank & 0x07, 0xF7]);
    }

    /// Sends a Sunbox Preset Bank / NVRAM Bulk Dump SysEx (`F0 31 40 66 <ch> ... F7`),
    /// preceded by the arming SysEx (`F0 31 0D 79 <bank> F7`) so `0x25<7>` is set by the
    /// running PIC17C44 firmware (`0x0A74..=0x0AE4`), writing words sequentially starting at
    /// `0x8500` (Single preset bank 0)!
    pub fn send_sysex_preset_dump(&mut self, ch: u8, wave_bank: u8, words: &[u16]) {
        self.send_sysex_wave_bank(wave_bank);
        let mut msg = Vec::with_capacity(6 + words.len() * 4);
        msg.extend_from_slice(&[0xF0, 0x31, 0x40, 0x66, ch & 0x0F]);
        for &w in words {
            // Verified at `0x0AC7..=0x0ACE`:
            // - 0x2b: lo_msb, 0x2c: lo_lsb -> TABLATL (low byte)
            // - 0x2d: hi_msb, 0x2e: hi_lsb -> TABLATH (high byte)
            let lo = (w & 0xFF) as u8;
            let hi = (w >> 8) as u8;
            msg.push(lo >> 7);
            msg.push(lo & 0x7F);
            msg.push(hi >> 7);
            msg.push(hi & 0x7F);
        }
        msg.push(0xF7);
        self.send_midi(&msg);
    }

    /// Encodes and sends a Sunbox Direct External SRAM SysEx message
    /// (`F0 31 3E 66 <ch> <addr_hi> <addr_lo> ... F7`) verified at `0x0AF0..=0x0B20`.
    pub fn send_sysex_sram_write(&mut self, ch: u8, bus_addr: u16, words: &[u16]) {
        let offset = bus_addr.saturating_sub(0x8000);
        let addr_hi = ((offset >> 7) & 0x7F) as u8;
        let addr_lo = (offset & 0x7F) as u8;
        let mut msg = Vec::with_capacity(8 + words.len() * 4);
        msg.extend_from_slice(&[0xF0, 0x31, 0x3E, 0x66, ch & 0x0F, addr_hi, addr_lo]);
        for &w in words {
            let hi = (w >> 8) as u8;
            let lo = (w & 0xFF) as u8;
            // Verified at `0x0A71` + `0x0B17`: byte 0x2b must be 0x31 (bit 0 = 1 -> hi<7>=1).
            msg.push(0x31);
            msg.push(hi & 0x3F);
            msg.push(lo >> 7);
            msg.push(lo & 0x7F);
        }
        msg.push(0xF7);
        self.send_midi(&msg);
    }

    /// Renders `left.len().min(right.len())` stereo audio frames from the emulated silicon
    /// (PIC17C44 + TMS320C25 + LFO co-processor + 8× CB-SPMP voice cards).
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    pub fn render_stereo(&mut self, left: &mut [f32], right: &mut [f32]) {
        let n = left.len().min(right.len());
        if !self.booted {
            left[..n].fill(0.0);
            right[..n].fill(0.0);
            return;
        }

        let sr = self.sample_rate_hz;
        let dt = 1.0 / sr;
        let dc_a = self.dc_coeff;

        for i in 0..n {
            // 1. Advance PIC17C44 at exact 4.000 MHz `F_cyc` ratio (~90.7 cycles/sample @ 44.1 kHz).
            self.pic_cyc_acc += self.pic_cycles_per_sample;
            let cyc_todo = self.pic_cyc_acc as u64;
            if cyc_todo > 0 {
                self.pic_cyc_acc -= cyc_todo as f64;
                if self.pending_edit.is_none() && !self.arpeggiator_due {
                    self.cpu.run_cycles(cyc_todo, &mut self.bus);
                } else {
                    self.run_cycles_and_hand_over(cyc_todo);
                }
            }

            // 2. Advance TMS320C25 RCO DSP at exact 35,381.4 Hz native loop rate.
            let mut rco = [[0.0; FAST_STEPS]; 16];
            for quarter in 0..FAST_STEPS {
                self.rco_phase_acc += self.rco_frames_per_sample / FAST_STEPS as f64;
                while self.rco_phase_acc >= 1.0 {
                    self.rco_phase_acc -= 1.0;
                    self.bus.dsp.run_one_frame(&self.bus.wave_flash);
                }
                let way = self.rco_phase_acc as f32;
                let dsp = &self.bus.dsp;
                for ((rco, from), to) in rco.iter_mut().zip(dsp.dac_prev).zip(dsp.dac_out) {
                    rco[quarter] = f64::from(from + way * (to - from));
                }
            }

            // 3. Advance 16-channel LFO co-processor.
            self.bus.lfo.step_sample(dt);

            // 4. Sum the active Discrete Analog Voice Cards.
            let SunboxBus {
                voices,
                filters,
                active_voice_mask,
                lfo,
                ..
            } = &mut self.bus;
            let (sum_l, sum_r) =
                AnalogVoice::step_all(voices, filters, active_voice_mask, |v| Feed {
                    rco: [rco[2 * v], rco[2 * v + 1]],
                    lfo: lfo.voice_outputs(v).into(),
                });

            // 5. Analog Master Output Stage (Smoothed Master Vol `0x8002` ch 8 + 5 Hz DC block + ADAA1 bus glue).
            let master_target = f64::from(self.bus.master_vol) * (1.0 / 255.0) * 0.56;
            self.master_vol_s += (dt * 500.0).min(1.0) * (master_target - self.master_vol_s);
            let master = self.master_vol_s;
            let raw_l = sum_l * master;
            let raw_r = sum_r * master;

            let y_l = raw_l - self.dc_x_prev[0] + dc_a * self.dc_y_prev[0];
            let y_r = raw_r - self.dc_x_prev[1] + dc_a * self.dc_y_prev[1];
            self.dc_x_prev = [raw_l, raw_r];
            self.dc_y_prev = [y_l, y_r];

            left[i] = self.master_adaa[0].step(y_l) as f32;
            right[i] = self.master_adaa[1].step(y_r) as f32;
        }
    }
}

fn decode_patch_name(words: &[u16]) -> String {
    let mut s = String::with_capacity(words.len() * 2);
    for &w in words {
        let hi = (w >> 8) as u8;
        let lo = (w & 0xFF) as u8;
        for b in [hi, lo] {
            if (0x20..=0x7E).contains(&b) {
                s.push(b as char);
            } else {
                s.push(' ');
            }
        }
    }
    let trimmed = s.trim();
    if trimmed.is_empty() {
        "Init Single".to_owned()
    } else {
        trimmed.to_owned()
    }
}

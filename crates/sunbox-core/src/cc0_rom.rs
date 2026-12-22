//! CC0 1.0 Public Domain 8-Bank External RCO Wave Flash Generator.
//!
//! Hardware layout (Sunbox TMS320C25 RCO external data memory):
//! - 8 banks (`0..=7`), selected via `PA0` (`0x3B<2:0>`).
//! - Each bank has `65,536 × 16-bit` signed Q15 words (`0x0000..=0xFFFF`).
//! - Waves `0..=251` occupy 256-word pages at `0x0400..=0xFFFF` (`(wave_id + 4) << 8`).
//!
//! Because `SUNOS_202.MID` contains zero audio wave data, this module synthesizes
//! an open-license (CC0 1.0) 8-bank wavetable set in RAM so the emulated TMS320C25
//! RCO DSP reads genuine band-limited 16-bit signed wave data immediately at startup,
//! while allowing users to import original Sunbox `.syx`/`.mid` wave dumps or custom
//! `.wav` waves into any bank at runtime.

use std::f64::consts::TAU;

/// Number of hardware RCO Wave Flash banks.
pub const WAVE_BANKS: usize = 8;
/// Words per bank (64K × 16-bit).
pub const BANK_WORDS: usize = 65_536;
/// Number of 256-word waves per bank (`0x0400..=0xFFFF`).
pub const WAVES_PER_BANK: usize = 252;
/// Samples per single-cycle wave page.
pub const WAVE_LEN: usize = 256;

/// External 8-bank RCO Wave Flash (`512K × 16-bit` = 1 MB) with JEDEC AM29F040/SST39SF040
/// sector-erase & byte-program state machine (`0x5555<-0xAA, 0x2AAA<-0x55, ...`).
#[derive(Clone)]
pub struct WaveFlash {
    /// Flat backing storage `[bank * 65536 + addr]`.
    pub banks: Box<[u16; WAVE_BANKS * BANK_WORDS]>,
    /// JEDEC Flash command unlock sequence state (`0..=5`).
    cmd_state: u8,
}

impl Default for WaveFlash {
    fn default() -> Self {
        Self::generate_cc0()
    }
}

impl WaveFlash {
    /// Generates the default CC0 1.0 Public Domain 8-bank RCO wavetable ROM.
    #[must_use]
    #[allow(clippy::cast_possible_truncation, clippy::cast_precision_loss)]
    pub fn generate_cc0() -> Self {
        let banks = vec![0u16; WAVE_BANKS * BANK_WORDS].into_boxed_slice();
        let banks: Box<[u16; WAVE_BANKS * BANK_WORDS]> =
            banks.try_into().expect("exact wave flash length");
        let mut flash = Self { banks, cmd_state: 0 };

        let mut buf = [0.0f64; WAVE_LEN];
        for bank in 0..WAVE_BANKS {
            for wave_id in 0..WAVES_PER_BANK {
                let page_addr = (wave_id + 4) << 8;
                let t = wave_id as f64 / (WAVES_PER_BANK - 1) as f64;
                synthesize_wave(bank, wave_id, t, &mut buf);

                // Remove DC and normalize peak to ~0.92 full-scale signed Q15
                let mean = buf.iter().sum::<f64>() / WAVE_LEN as f64;
                let mut peak = 1e-9f64;
                for s in &mut buf {
                    *s -= mean;
                    peak = peak.max(s.abs());
                }
                let scale = (0.92 * 32_767.0) / peak;
                let base = bank * BANK_WORDS + page_addr;
                for i in 0..WAVE_LEN {
                    // TMS320C25 reads `(phase_hi & 0x00FF) + wave_base` (opcode 0x4E = AND),
                    // traversing index 0..=255 in canonical forward playback order.
                    let v = (buf[i] * scale).clamp(-32_767.0, 32_767.0) as i16;
                    flash.banks[base + i] = v as u16;
                }
            }
        }
        flash
    }

    /// Reads one 16-bit word from `bank & 7` at 16-bit address `addr`.
    #[inline(always)]
    #[must_use]
    pub fn read(&self, bank: u8, addr: u16) -> u16 {
        let idx = (usize::from(bank & 7) << 16) | usize::from(addr);
        self.banks[idx]
    }

    /// Returns a direct reference to the 64K-word slice for `bank & 7` (zero bounds check
    /// when indexed by any `u16` address).
    #[inline(always)]
    #[must_use]
    pub fn bank_slice(&self, bank: u8) -> &[u16; BANK_WORDS] {
        &self.banks.as_chunks::<BANK_WORDS>().0[usize::from(bank & 7)]
    }

    /// Reads wave `wave_id` (`0..=251`) from `bank & 7` in canonical forward playback order
    /// as normalized `f32` samples in `[-1.0, 1.0]`.
    #[must_use]
    #[allow(clippy::cast_possible_wrap, clippy::cast_precision_loss)]
    pub fn read_wave_samples(&self, bank: u8, wave_id: u8) -> [f32; WAVE_LEN] {
        let mut out = [0.0f32; WAVE_LEN];
        let wid = usize::from(wave_id.min((WAVES_PER_BANK - 1) as u8));
        let base = (usize::from(bank & 7) << 16) + ((wid + 4) << 8);
        for (i, dst) in out.iter_mut().enumerate() {
            let raw = self.banks[base + i] as i16;
            *dst = f32::from(raw) / 32_768.0;
        }
        out
    }

    /// Writes 256 signed Q15 samples into wave `wave_id` (`0..=251`) of `bank & 7` in
    /// canonical forward hardware page layout (`(phase_hi & 0x00FF) + wave_base`).
    #[allow(clippy::cast_sign_loss)]
    pub fn write_wave_page(&mut self, bank: u8, wave_id: u8, samples: &[i16; WAVE_LEN]) {
        let wid = usize::from(wave_id.min((WAVES_PER_BANK - 1) as u8));
        let base = (usize::from(bank & 7) << 16) + ((wid + 4) << 8);
        for (i, &s) in samples.iter().enumerate() {
            self.banks[base + i] = s as u16;
        }
    }

    /// Exports all 8 banks (`1,048,576` bytes, 16-bit little-endian) for saving custom Wave ROMs.
    #[must_use]
    pub fn to_le_bytes(&self) -> Vec<u8> {
        let mut out = Vec::with_capacity(WAVE_BANKS * BANK_WORDS * 2);
        for &w in self.banks.iter() {
            out.extend_from_slice(&w.to_le_bytes());
        }
        out
    }

    /// Writes one 16-bit word into `bank & 7` at 16-bit address `addr` (supports JEDEC
    /// `0x5555/0x2AAA` sector-erase `0x30` & single-word program `0xA0` used by synth OS
    /// `0x01F4..=0x0295`).
    #[inline]
    pub fn write(&mut self, bank: u8, addr: u16, val: u16) {
        let cmd = (val & 0xFF) as u8;
        match self.cmd_state {
            0 if addr == 0x5555 && cmd == 0xAA => {
                self.cmd_state = 1;
                return;
            }
            1 if addr == 0x2AAA && cmd == 0x55 => {
                self.cmd_state = 2;
                return;
            }
            2 if addr == 0x5555 && cmd == 0x80 => {
                self.cmd_state = 3;
                return;
            }
            2 if addr == 0x5555 && cmd == 0xA0 => {
                self.cmd_state = 6; // Program next word
                return;
            }
            3 if addr == 0x5555 && cmd == 0xAA => {
                self.cmd_state = 4;
                return;
            }
            4 if addr == 0x2AAA && cmd == 0x55 => {
                self.cmd_state = 5;
                return;
            }
            5 if cmd == 0x30 => {
                // Erase entire 64K bank to 0xFFFF (sets DQ7 = 1 so PIC poll at 0x023D finishes immediately!)
                let start = usize::from(bank & 7) << 16;
                self.banks[start..start + BANK_WORDS].fill(0xFFFF);
                self.cmd_state = 0;
                return;
            }
            6 => {
                // Program single word
                let idx = (usize::from(bank & 7) << 16) | usize::from(addr);
                self.banks[idx] = val;
                self.cmd_state = 0;
                return;
            }
            _ => {
                self.cmd_state = 0;
            }
        }
        let idx = (usize::from(bank & 7) << 16) | usize::from(addr);
        self.banks[idx] = val;
    }
}

#[allow(clippy::cast_precision_loss)]
fn synthesize_wave(bank: usize, wave_id: usize, t: f64, out: &mut [f64; WAVE_LEN]) {
    for (i, sample) in out.iter_mut().enumerate() {
        let ph = (i as f64 / WAVE_LEN as f64) * TAU;
        *sample = match bank {
            // Bank 0: Analog / Additive morphs (wave 0=sine, 1=tri, 2=warm saw, 3=square, 4..=rich morphs)
            0 => match wave_id {
                0 => ph.sin(),
                1 => {
                    // Band-limited triangle
                    let mut s = 0.0;
                    for k in 0..8 {
                        let n = (2 * k + 1) as f64;
                        let sign = if k % 2 == 0 { 1.0 } else { -1.0 };
                        s += sign * (n * ph).sin() / (n * n);
                    }
                    s
                }
                2 => {
                    // Classic rising warm sawtooth (Init Single default RCO wave, phase-aligned with VCOs)
                    let mut s = 0.0;
                    for n in 1..=20 {
                        let nf = n as f64;
                        s -= (nf * ph).sin() / nf;
                    }
                    s
                }
                3 => {
                    // Band-limited square
                    let mut s = 0.0;
                    for k in 0..10 {
                        let n = (2 * k + 1) as f64;
                        s += (n * ph).sin() / n;
                    }
                    s
                }
                _ => {
                    // Morphing PWM / harmonic tilt spectrum
                    let tilt = 0.4 + 1.8 * (1.0 - t);
                    let duty = 0.1 + 0.4 * (t * 3.0).fract();
                    let mut s = 0.0;
                    for n in 1..=16 {
                        let nf = n as f64;
                        let amp = (nf * duty * std::f64::consts::PI).sin() / nf.powf(tilt);
                        s += amp * (nf * ph).sin();
                    }
                    s
                }
            },
            // Bank 1: PPG / Vocal Formant wavetables
            1 => {
                let f1 = 2.0 + 7.0 * t;
                let f2 = 5.0 + 14.0 * (1.0 - (2.0 * t - 1.0).abs());
                let mut s = 0.6 * ph.sin();
                for n in 2..=22 {
                    let nf = n as f64;
                    let g1 = (-0.35 * (nf - f1).powi(2)).exp();
                    let g2 = 0.65 * (-0.25 * (nf - f2).powi(2)).exp();
                    s += (g1 + g2) * (nf * ph).sin();
                }
                s
            }
            // Bank 2: FM / Metallic / Brass spectra
            2 => {
                let ratio = 1.0 + ((wave_id % 7) as f64);
                let idx = 0.5 + 4.5 * t;
                (ph + idx * (ratio * ph).sin()).sin()
            }
            // Bank 3: Hard-Sync / Resonant-Sweep wavetables
            3 => {
                let sync_ratio = 1.0 + 9.0 * t;
                let window = 0.5 - 0.5 * ph.cos();
                let sync_ph = (ph * sync_ratio) % TAU;
                (1.0 - 2.0 * (sync_ph / TAU)) * (0.35 + 0.65 * window)
            }
            // Bank 4: Organ / Drawbar / Reed harmonics
            4 => {
                let mut s = 0.0;
                for n in 1..=12 {
                    let nf = n as f64;
                    let phase_sel = t * TAU * 2.0 + nf * 0.7;
                    let amp = (0.5 + 0.5 * phase_sel.cos()) / nf.sqrt();
                    s += amp * (nf * ph).sin();
                }
                s
            }
            // Bank 5: Glass / Bell / Chime partials
            5 => {
                let mut s = 0.8 * ph.sin();
                let partials = [2.0, 3.0, 5.0, 7.0, 11.0, 13.0, 17.0, 19.0];
                for (k, &p) in partials.iter().enumerate() {
                    let w = (1.0 - (t * 8.0 - k as f64).abs().min(1.0)) * 0.6 + 0.15;
                    s += w * (p * ph).sin() / (1.0 + 0.15 * p);
                }
                s
            }
            // Bank 6: Bit-crushed / Gritty Digital / Percussive waves
            6 => {
                let raw = (ph + 2.5 * t * (3.0 * ph).sin()).sin()
                    + 0.4 * (5.0 * ph).cos() * (1.0 - t);
                let steps = (3.0 + 12.0 * (1.0 - t)).round();
                (raw * steps).round() / steps
            }
            // Bank 7: Smooth Evolving Spectral Pad waves
            _ => {
                let mut s = 0.0;
                for n in 1..=14 {
                    let nf = n as f64;
                    let env = (-0.18 * (nf - (1.0 + 10.0 * t)).powi(2)).exp();
                    s += (env + 0.12 / nf) * (nf * ph + 0.4 * nf * t).sin();
                }
                s
            }
        };
    }
}

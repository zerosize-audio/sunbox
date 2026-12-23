//! `PORTB<3>` 1-Wire Serial Dual-LFO Co-Processor (`0x0DC4` / `0x0DEE`).
//!
//! Decodes the exact bit-banged 1-wire serial stream driven by the PIC17C44 on `PORTB<3>`
//! using exact `F_cyc = 4.0 MHz` cycle timestamps, and synthesizes 16 independent LFOs
//! (LFO 1 & LFO 2 × 8 voices) with 5 waveforms (saw down, saw up, triangle, square,
//! S&H) and a delay that holds each LFO back after a key trigger.

/// Longest delay (seconds) and the shortest one that is not zero (manual, LFO chapter).
const DELAY_MAX_S: f64 = 5.0;
const DELAY_MIN_S: f64 = 0.015;

/// 1-wire receiver state machine synchronized to PIC17C44 `F_cyc` (4 MHz).
#[derive(Debug, Clone)]
enum RxState {
    Idle,
    StartLow {
        fall_cycle: u64,
    },
    Receiving {
        rise_cycle: u64,
        bit_idx: u8,
        cmd: u8,
        data: u16,
        expect_data: bool,
    },
}

/// One hardware LFO channel (2 per voice × 8 voices = 16 channels).
#[derive(Debug, Clone)]
struct LfoChannel {
    /// Waveform in panel order: 0 = saw down, 1 = saw up, 2 = triangle, 3 = square, 4 = S&H.
    waveform: u8,
    /// Raw 16-bit speed register (written by cmd `0x03`/`0x04`).
    speed_raw: u16,
    /// Delay after a key trigger (seconds).
    delay_s: f64,
    /// What is left of the delay; the LFO rests at zero until it has run out.
    wait_s: f64,
    /// Cached frequency (Hz) derived from `speed_raw`.
    freq_hz: f64,
    /// Phase in `[0.0, 1.0)`.
    phase: f64,
    /// Current S&H latched value in `[-1.0, 1.0]`.
    sh_val: f64,
    /// Per-channel deterministic PRNG for S&H.
    rng: u64,
    /// Cached output sample in `[-1.0, 1.0]` (after gentle 0.4 ms analog output RC slew).
    out: f64,
}

impl LfoChannel {
    fn new(seed: u64) -> Self {
        let mut ch = Self {
            waveform: 2, // until the firmware writes one
            speed_raw: 0x0080,
            delay_s: 0.0,
            wait_s: 0.0,
            freq_hz: 0.0,
            phase: 0.0,
            sh_val: 0.0,
            rng: seed ^ 0x9E37_79B9_7F4A_7C15,
            out: 0.0,
        };
        ch.sh_val = ch.next_rand();
        ch.set_speed(0x0080);
        ch
    }

    #[inline(always)]
    fn set_speed(&mut self, raw: u16) {
        self.speed_raw = raw;
        // Verified against `SUNOS_202.MID` `0x5190..0x51D6` & `Init Single` (`0x0080` = 128):
        // - SLOW mode (`0xC0<4> == 1`): `raw ∈ 1..=128`, manual: up to 3.5 Hz
        // - FAST mode (`0xC0<4> == 0`): `raw ∈ 0..=4080`, manual: up to 121 Hz
        // One step size cannot meet both figures exactly; this one is within 5 % of each.
        let r = f64::from(raw.max(1));
        self.freq_hz = 0.0285 * r;
    }

    /// Takes the inverted Delay knob: `0xFF` is no delay. The manual gives only the range of the
    /// knob; the exponential travel between its ends is an estimate.
    fn set_delay(&mut self, raw: u8) {
        self.delay_s = match 255 - raw {
            0 => 0.0,
            knob => {
                let travel = f64::from(knob - 1) * (1.0 / 254.0);
                DELAY_MIN_S * (DELAY_MAX_S / DELAY_MIN_S).powf(travel)
            }
        };
    }

    #[inline]
    fn next_rand(&mut self) -> f64 {
        let mut x = self.rng;
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        self.rng = x;
        #[allow(clippy::cast_precision_loss)]
        let u = (x >> 11) as f64 * (1.0 / ((1u64 << 53) as f64));
        2.0 * u - 1.0
    }

    #[inline(always)]
    fn step(&mut self, dt: f64) {
        let target = if self.wait_s > 0.0 {
            self.wait_s -= dt;
            0.0
        } else {
            let mut p = self.freq_hz.mul_add(dt, self.phase);
            if p >= 1.0 {
                p -= p.floor();
                if self.waveform >= 4 {
                    self.sh_val = self.next_rand();
                }
            }
            self.phase = p;
            // Triangle and rising saw start at a rising zero crossing, the others at the top.
            match self.waveform {
                0 => 1.0 - 2.0 * p,
                1 => 2.0 * if p < 0.5 { p } else { p - 1.0 },
                2 => {
                    let q = if p < 0.75 { p } else { p - 1.0 };
                    1.0 - 4.0 * (q - 0.25).abs()
                }
                3 => {
                    if p < 0.5 {
                        1.0
                    } else {
                        -1.0
                    }
                }
                _ => self.sh_val,
            }
        };
        // ~0.4 ms analog output DAC smoothing so saw, square and S&H edges never click when
        // routed to Filter Cutoff, Resonance, VCO FM, or VCA AM.
        let alpha = (dt * 2_500.0).min(1.0);
        self.out += alpha * (target - self.out);
    }

    fn reset_phase(&mut self) {
        self.phase = 0.0;
        self.sh_val = self.next_rand();
    }

    /// Key trigger: restarts the cycle once the delay is over.
    fn trigger(&mut self) {
        self.reset_phase();
        self.wait_s = self.delay_s;
    }
}

/// Emulated Sunbox 1-wire serial dual-LFO co-processor bank (8 voices × 2 LFOs).
#[derive(Debug, Clone)]
pub struct LfoCoProc {
    rx: RxState,
    line_high: bool,
    channels: [LfoChannel; 16],
    /// Count of decoded serial frames (diagnostic telemetry).
    pub frames_decoded: u64,
}

impl Default for LfoCoProc {
    fn default() -> Self {
        Self::new()
    }
}

impl LfoCoProc {
    /// Creates a fresh LFO co-processor with 16 channels (LFO 1 & 2 × 8 voices).
    #[must_use]
    pub fn new() -> Self {
        Self {
            rx: RxState::Idle,
            line_high: true,
            channels: std::array::from_fn(|i| LfoChannel::new((i as u64 + 1) * 0x517C_C1B7)),
            frames_decoded: 0,
        }
    }

    /// Returns `true` when the 1-wire serial receiver is idle (fast-path guard).
    #[inline(always)]
    #[must_use]
    pub const fn is_serial_idle(&self) -> bool {
        matches!(self.rx, RxState::Idle)
    }

    /// Returns the next PIC17C44 cycle at which the 1-wire serial receiver needs a sample
    /// (`u64::MAX` when idle).
    #[inline(always)]
    #[must_use]
    pub const fn next_serial_cycle(&self) -> u64 {
        match self.rx {
            RxState::Idle => u64::MAX,
            RxState::StartLow { fall_cycle } => fall_cycle + 13,
            RxState::Receiving {
                rise_cycle,
                bit_idx,
                ..
            } => {
                if bit_idx < 8 {
                    rise_cycle + 17 + 8 * (bit_idx as u64)
                } else {
                    rise_cycle + 85 + 9 * ((bit_idx - 8) as u64)
                }
            }
        }
    }

    /// Advances the 1-wire serial sampler up to `cycle` (before applying a line edge at `cycle`).
    pub fn advance_serial(&mut self, cycle: u64) {
        loop {
            let sample_cycle = match self.rx {
                RxState::Idle => return,
                RxState::StartLow { fall_cycle } => {
                    if cycle > fall_cycle + 12 {
                        self.rx = RxState::Idle;
                    }
                    return;
                }
                RxState::Receiving {
                    rise_cycle,
                    bit_idx,
                    ..
                } => {
                    if bit_idx < 8 {
                        rise_cycle + 17 + 8 * u64::from(bit_idx)
                    } else {
                        rise_cycle + 85 + 9 * u64::from(bit_idx - 8)
                    }
                }
            };

            if cycle < sample_cycle {
                return;
            }

            let bit = u16::from(self.line_high);
            let done_frame = match &mut self.rx {
                RxState::Receiving {
                    bit_idx,
                    cmd,
                    data,
                    expect_data,
                    ..
                } => {
                    if *bit_idx < 8 {
                        *cmd = (*cmd << 1) | (bit as u8);
                        *bit_idx += 1;
                        if *bit_idx == 8 {
                            // Original bit 3 == 1 means 8-bit command only (sync/reset).
                            *expect_data = (*cmd & 0x08) == 0;
                            if *expect_data {
                                None
                            } else {
                                Some((*cmd, 0u16))
                            }
                        } else {
                            None
                        }
                    } else {
                        *data = (*data << 1) | bit;
                        *bit_idx += 1;
                        if *bit_idx == 24 {
                            Some((*cmd, *data))
                        } else {
                            None
                        }
                    }
                }
                _ => None,
            };

            if let Some((cmd, data)) = done_frame {
                self.rx = RxState::Idle;
                self.apply_command(cmd, data);
            }
        }
    }

    /// Called by the PIC17C44 whenever `PORTB<3>` is written at `cycle`.
    /// Note: `0x0DC4` ends with `PORTB<3>` left at the last transmitted bit (which is `0` for
    /// any even data word like `0x0080`), so the next `0DC8: BCF PORTB, 3` writes `0` while
    /// `prev` is already `false`. Triggering `StartLow` on ANY `high == false` write while
    /// idle captures 100% of frames!
    pub fn on_portb3_write(&mut self, cycle: u64, high: bool) {
        self.advance_serial(cycle);
        let prev = self.line_high;
        self.line_high = high;

        match self.rx {
            RxState::Idle => {
                if !high {
                    self.rx = RxState::StartLow { fall_cycle: cycle };
                }
            }
            RxState::StartLow { fall_cycle } => {
                if !prev && high {
                    let low_len = cycle.saturating_sub(fall_cycle);
                    if (2..=6).contains(&low_len) {
                        self.rx = RxState::Receiving {
                            rise_cycle: cycle,
                            bit_idx: 0,
                            cmd: 0,
                            data: 0,
                            expect_data: false,
                        };
                    } else {
                        self.rx = RxState::Idle;
                    }
                } else if !high {
                    // Refresh start-pulse fall timestamp if another low write occurs before rise.
                    self.rx = RxState::StartLow { fall_cycle: cycle };
                }
            }
            RxState::Receiving { .. } => {}
        }
    }

    fn apply_command(&mut self, cmd: u8, data: u16) {
        self.frames_decoded = self.frames_decoded.wrapping_add(1);
        let hi = usize::from((cmd >> 4) & 0x0F);
        let op = cmd & 0x0F;

        // Verified against EVERY caller of `0x0DC4` in `SUNOS_202.MID`
        // (`0x1AC1..0x1B1D`, `0x46AA..0x46F6`, `0x516D..0x5255`, `0x668C..0x66C4`):
        // - `op = 0x00` (24-bit): Per-channel 16-bit Speed for channel `hi` (0..15)
        // - `op = 0x01` (24-bit): Per-channel 8-bit Delay (inverted) for channel `hi` (0..15)
        // - `op = 0x03` (24-bit): Broadcast LFO 1 Speed to all 8 even channels (0, 2, .., 14)
        // - `op = 0x04` (24-bit): Broadcast LFO 2 Speed to all 8 odd channels (1, 3, .., 15)
        // - `op = 0x05` (24-bit): Broadcast LFO 1 Delay (inverted) to all 8 even channels
        // - `op = 0x06` (24-bit): Broadcast LFO 2 Delay (inverted) to all 8 odd channels
        // - `op = 0x08..=0x0C` (8-bit): Set Waveform `op & 7` (0..4) for channel `hi` (0..15)
        // - `op = 0x0E` (8-bit): MIDI clock sync, `op = 0x0F`: key trigger, for channel `hi` (0..15)
        match op {
            0x00 => {
                self.channels[hi].set_speed(data);
            }
            0x01 => {
                self.channels[hi].set_delay((data & 0xFF) as u8);
            }
            0x03 => {
                for v in 0..8 {
                    self.channels[v * 2].set_speed(data);
                }
            }
            0x04 => {
                for v in 0..8 {
                    self.channels[v * 2 + 1].set_speed(data);
                }
            }
            0x05 => {
                let d = (data & 0xFF) as u8;
                for v in 0..8 {
                    self.channels[v * 2].set_delay(d);
                }
            }
            0x06 => {
                let d = (data & 0xFF) as u8;
                for v in 0..8 {
                    self.channels[v * 2 + 1].set_delay(d);
                }
            }
            0x08..=0x0C => {
                let wave = op & 0x07;
                self.channels[hi].waveform = wave;
            }
            0x0E => self.channels[hi].reset_phase(),
            0x0F => self.channels[hi].trigger(),
            _ => {}
        }
    }

    /// Steps all 16 LFOs by one host audio sample (`dt = 1.0 / fs`).
    #[inline(always)]
    pub fn step_sample(&mut self, dt: f64) {
        for ch in &mut self.channels {
            ch.step(dt);
        }
    }

    /// Returns `(lfo1, lfo2)` in `[-1.0, 1.0]` for `voice` (`0..8`).
    #[inline(always)]
    #[must_use]
    pub fn voice_outputs(&self, voice: usize) -> (f64, f64) {
        (
            self.channels[voice * 2].out,
            self.channels[voice * 2 + 1].out,
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn top_speeds_match_the_manual() {
        let mut ch = LfoChannel::new(1);
        for (raw, manual_hz) in [(4080, 121.0), (128, 3.5)] {
            ch.set_speed(raw);
            let ratio = ch.freq_hz / manual_hz;
            assert!(
                (0.95..1.05).contains(&ratio),
                "speed {raw}: {} Hz",
                ch.freq_hz
            );
        }
    }

    const FS: f64 = 44_100.0;

    /// Output of LFO 1 of voice 1 at 1.14 Hz (slow against the output smoothing), sampled
    /// `seconds` after a key trigger.
    fn after_trigger(wave: u8, delay: u16, seconds: &[f64]) -> Vec<f64> {
        let mut lfo = LfoCoProc::new();
        lfo.apply_command(0x00, 40);
        lfo.apply_command(0x01, delay);
        lfo.apply_command(0x08 | wave, 0);
        for _ in 0..12_345 {
            lfo.step_sample(1.0 / FS);
        }
        lfo.apply_command(0x0F, 0);
        let mut now = 0;
        seconds
            .iter()
            .map(|s| {
                while now < (s * FS) as usize {
                    lfo.step_sample(1.0 / FS);
                    now += 1;
                }
                lfo.voice_outputs(0).0
            })
            .collect()
    }

    /// Order of the panel's LEDs, which is the number the firmware sends. Triangle and rising
    /// saw restart at a rising zero crossing (manual, LFO chapter).
    #[test]
    fn shapes_follow_the_panel_order() {
        let period = 1.0 / (0.0285 * 40.0);
        let at = [0.05, 0.25, 0.45, 0.55, 0.75, 0.95].map(|p| p * period);
        for (wave, want) in [
            (0, [0.9, 0.5, 0.1, -0.1, -0.5, -0.9]), // saw down
            (1, [0.1, 0.5, 0.9, -0.9, -0.5, -0.1]), // saw up
            (2, [0.2, 1.0, 0.2, -0.2, -1.0, -0.2]), // triangle
            (3, [1.0, 1.0, 1.0, -1.0, -1.0, -1.0]), // square
        ] {
            for (got, want) in after_trigger(wave, 0xFF, &at).into_iter().zip(want) {
                assert!(
                    (got - want).abs() < 0.03,
                    "shape {wave}: {got:.3}, expected {want}"
                );
            }
        }
        let held = after_trigger(4, 0xFF, &at);
        assert!(
            held.iter().all(|v| (v - held[0]).abs() < 1e-3),
            "S/H must hold: {held:?}"
        );
    }

    /// The firmware sends the inverted Delay knob: `0xFF` is no delay, not "no LFO".
    #[test]
    fn delay_holds_the_lfo_back_after_a_trigger_only() {
        assert!(
            after_trigger(3, 0xFF, &[0.01])[0] > 0.99,
            "no delay: full level at once"
        );
        let longest = after_trigger(3, 0x00, &[0.5, 4.9, 5.1]);
        assert!(
            longest[0].abs() < 1e-9 && longest[1].abs() < 1e-9 && longest[2] > 0.99,
            "{longest:?}"
        );

        // Without a trigger the LFO runs free, whatever the delay.
        let mut lfo = LfoCoProc::new();
        lfo.apply_command(0x01, 0x00);
        lfo.apply_command(0x0B, 0);
        for _ in 0..1_000 {
            lfo.step_sample(1.0 / FS);
        }
        assert!(lfo.voice_outputs(0).0.abs() > 0.8);
    }
}

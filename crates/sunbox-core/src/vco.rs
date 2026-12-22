//! Sunbox VCO 1 & VCO 2 on the CB-SPMP v3 oscillator (`cb-spmp`, referenced through Cargo).
//!
//! `cb-spmp` projects the continuous waveform onto 16 Legendre moments per tick and filters
//! those moments with a 32-tick Kaiser kernel. Both steps are linear, so a voice mixes the
//! moments of its two VCOs at their mixer levels and runs one [`SpmpKernel`] for the pair.
//!
//! The kernel's output is used at the 2x rate, where the VCF and VCA run. The crate's own
//! halfband decimator is therefore not in the path; the voice decimates after the VCA.
//!
//! Wraps and pulse edges are added as steps with closed-form Legendre moments, which costs a
//! fraction of a general projection. The crate's `project_tick` renders everything else
//! (hard sync, a pulse width moving faster than the phase) and is the reference in the tests.

use std::sync::OnceLock;

use cb_spmp::TzSyncMode;
use cb_spmp::exact::{
    MOMENTS, Moments, PhasePoly, RING_TICKS, Shape, V3Filter, project_tick, sync_events,
};
use cb_spmp::simd::ring_dot;

/// Level of each waveform when saw and pulse sound together.
const DUAL_WAVE_GAIN: f64 = 0.68;

static FILTER: OnceLock<V3Filter> = OnceLock::new();

/// Moments of the two 2x ticks in one host sample.
pub type MomentPair = [Moments; 2];

/// An empty [`MomentPair`] to accumulate oscillators into.
pub const SILENT_PAIR: MomentPair = [[0.0; MOMENTS]; 2];

/// The CB-SPMP projection kernel of one voice. Delay: 16 ticks (8 host samples).
#[derive(Clone)]
pub struct SpmpKernel {
    filter: &'static V3Filter,
    ring: [Moments; RING_TICKS],
    pos: usize,
}

impl Default for SpmpKernel {
    fn default() -> Self {
        Self {
            filter: FILTER.get_or_init(V3Filter::new),
            ring: [[0.0; MOMENTS]; RING_TICKS],
            pos: 0,
        }
    }
}

impl SpmpKernel {
    /// Clears the moment history (a voice waking from idle must not replay its last note).
    pub fn reset(&mut self) {
        self.ring = [[0.0; MOMENTS]; RING_TICKS];
    }

    /// Filters one host sample's moments into two band-limited samples at the 2x rate.
    #[inline]
    pub fn push_pair(&mut self, moments: &MomentPair) -> (f64, f64) {
        (self.push(&moments[0]), self.push(&moments[1]))
    }

    #[inline]
    fn push(&mut self, moments: &Moments) -> f64 {
        self.ring[self.pos] = *moments;
        let y = ring_dot(&self.filter.b, &self.ring, self.pos);
        self.pos = (self.pos + 1) % RING_TICKS;
        y
    }
}

/// What a hard-sync follower needs to know about its leader's tick.
#[derive(Debug, Clone, Copy, Default)]
pub struct SyncTick {
    phase: PhasePoly,
    /// The leader wrapped during the tick or exactly at its end.
    wrapped: bool,
    /// The wrap fell exactly on the tick's end, which `sync_events` leaves out.
    at_end: bool,
}

/// One Sunbox analog VCO, rendered by CB-SPMP.
#[derive(Clone)]
pub struct SpmpVco {
    /// Phase in `[0, 1)` cycles.
    phase: f64,
    /// Cycles per 2x tick at the end of the last host sample; `None` before the first one.
    rate: Option<f64>,
    /// Pulse width at the end of the last host sample; `None` before the first one.
    duty: Option<f64>,
    /// Duration of one 2x tick in seconds.
    tick_s: f64,
    /// Mean of the saw over the last host sample (`[-1, 1]`): the undelayed routing source.
    pub raw_out: f64,
    /// Mean of the pulse over the last host sample, kept up to date while `sense_pulse` is set.
    pub raw_pulse: f64,
    /// Whether a routing element taps the pulse, whichever waveform the mixer receives.
    pub sense_pulse: bool,
    /// The last host sample's two ticks, for a hard-sync follower.
    pub sync_out: [SyncTick; 2],
    /// Scratch for this VCO's own sync events; never grows past its initial capacity.
    sync_events: Vec<(f64, f64)>,
}

impl SpmpVco {
    /// Creates a VCO and warms up the crate's per-thread buffers, so that rendering on this
    /// thread does not allocate.
    #[must_use]
    pub fn new(host_sample_rate_hz: f64) -> Self {
        let mut vco = Self {
            phase: 0.0,
            rate: None,
            duty: None,
            tick_s: 0.0,
            raw_out: 0.0,
            raw_pulse: 0.0,
            sense_pulse: false,
            sync_out: [SyncTick::default(); 2],
            sync_events: Vec::with_capacity(8),
        };
        vco.set_host_sample_rate(host_sample_rate_hz);

        let wrap = PhasePoly::unit([0.75, 0.5, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]);
        sync_events(&[wrap], 0.0, TzSyncMode::RisingEdgeOnly, &mut vco.sync_events);
        let _ = project_tick(&[wrap], &Shape::Saw, &vco.sync_events);
        vco.sync_events.clear();
        vco
    }

    /// Sets the 2x tick duration for a new host sample rate.
    pub fn set_host_sample_rate(&mut self, host_sample_rate_hz: f64) {
        self.tick_s = 1.0 / (host_sample_rate_hz * 2.0).max(16_000.0);
        self.rate = None;
    }

    /// Phase of the rising saw's zero crossing, where the front panel's Restart begins.
    pub const ZERO_CROSSING: f64 = 0.5;

    /// Jumps to `phase` (`[0, 1)` cycles).
    pub fn set_phase(&mut self, phase: f64) {
        self.phase = phase;
    }

    /// Advances one host sample (two ticks) and adds this VCO's moments, scaled by `gain`,
    /// to `mix`.
    ///
    /// Frequency and pulse width ramp linearly from their previous values, so audio-rate FM
    /// and PWM have no steps at the host rate. With `leader` set, the phase resets at the
    /// leader's exact wrap times.
    #[inline]
    pub fn step_host(
        &mut self,
        freq_hz: f64,
        pw_norm: f64,
        saw_on: bool,
        pulse_on: bool,
        leader: Option<&[SyncTick; 2]>,
        gain: f64,
        mix: &mut MomentPair,
    ) {
        let rate_end = freq_hz.clamp(8.0, 22_000.0) * self.tick_s;
        let duty_end = pw_norm.clamp(0.0, 1.0).mul_add(0.84, 0.08);
        let rate_start = self.rate.replace(rate_end).unwrap_or(rate_end);
        let duty_start = self.duty.replace(duty_end).unwrap_or(duty_end);
        let rates = [rate_start, 0.5 * (rate_start + rate_end), rate_end];
        let duties = [duty_start, 0.5 * (duty_start + duty_end), duty_end];

        let gain = if saw_on && pulse_on { gain * DUAL_WAVE_GAIN } else { gain };
        let saw_gain = if saw_on { gain } else { 0.0 };
        let pulse_gain = if pulse_on { gain } else { 0.0 };

        let mut saw_mean = 0.0;
        self.raw_pulse = 0.0;
        for (i, moments) in mix.iter_mut().enumerate() {
            saw_mean += self.tick(
                i,
                [rates[i], rates[i + 1]],
                [duties[i], duties[i + 1]],
                leader.map(|ticks| &ticks[i]),
                saw_gain,
                pulse_gain,
                moments,
            );
        }
        self.raw_out = 0.5 * saw_mean;
    }

    /// Renders tick `index` of the host sample and returns the saw's mean over it.
    #[inline]
    fn tick(
        &mut self,
        index: usize,
        rate: [f64; 2],
        duty: [f64; 2],
        leader: Option<&SyncTick>,
        saw_gain: f64,
        pulse_gain: f64,
        mix: &mut Moments,
    ) -> f64 {
        let start = self.phase;
        let curve = 0.5 * (rate[1] - rate[0]);
        let end = start + rate[0] + curve;
        let phase = PhasePoly::unit([start, rate[0], curve, 0.0, 0.0, 0.0, 0.0, 0.0]);
        let leader = leader.filter(|l| l.wrapped);

        let saw_mean = if end < 2.0 && leader.is_none() {
            let mut saw = [0.0; MOMENTS];
            saw[..3].copy_from_slice(&eventless_saw_moments(start, rate[0], curve));
            let wrap = (end >= 1.0).then(|| rising_root(start - 1.0, rate[0], curve));
            if let Some(u) = wrap {
                add_step(&mut saw, u, -2.0);
            }
            add_scaled(mix, &saw, saw_gain);
            if self.sense_pulse {
                let mut pulse = [0.0; MOMENTS];
                add_pulse(&mut pulse, &phase, end, duty, wrap, 1.0);
                self.raw_pulse += 0.5 * pulse[0];
                add_scaled(mix, &pulse, pulse_gain);
            } else if pulse_gain != 0.0 {
                add_pulse(mix, &phase, end, duty, wrap, pulse_gain);
            }
            self.phase = if wrap.is_some() { end - 1.0 } else { end };
            saw[0]
        } else {
            self.sync_events.clear();
            if let Some(l) = leader {
                sync_events(&[l.phase], 0.0, TzSyncMode::RisingEdgeOnly, &mut self.sync_events);
            }
            let (saw, phase_end) = project_tick(&[phase], &Shape::Saw, &self.sync_events);
            add_scaled(mix, &saw, saw_gain);
            if self.sense_pulse || pulse_gain != 0.0 {
                let (pulse, _) = project_tick(&[phase], &pulse_shape(duty), &self.sync_events);
                self.raw_pulse += 0.5 * pulse[0];
                add_scaled(mix, &pulse, pulse_gain);
            }
            self.phase = if leader.is_some_and(|l| l.at_end) {
                0.0
            } else {
                phase_end - phase_end.floor()
            };
            saw[0]
        };

        self.sync_out[index] = SyncTick {
            phase,
            wrapped: end >= 1.0,
            at_end: end >= 1.0 && end.fract() == 0.0,
        };
        saw_mean
    }
}

/// Moments of `2 (p + w u + c u²) − 1` on `u ∈ [0, 1]`: the saw before any wrap.
/// All higher moments are zero.
#[inline]
fn eventless_saw_moments(p: f64, w: f64, c: f64) -> [f64; 3] {
    [
        2.0 * (p + 0.5 * w + c / 3.0) - 1.0,
        (w + c) / 3.0,
        c / 15.0,
    ]
}

/// Root in `[0, 1]` of `a + b u + c u²`, rising through zero on the tick (`a ≤ 0`).
#[inline]
fn rising_root(a: f64, b: f64, c: f64) -> f64 {
    let disc = b.mul_add(b, -4.0 * a * c).max(0.0);
    (-2.0 * a / (b + disc.sqrt())).clamp(0.0, 1.0)
}

/// Adds the exact moments of a step of `height` at `u`, held to the end of the tick:
/// `∫_u^1 P_d(2t − 1) dt = (P_{d−1}(x) − P_{d+1}(x)) / (2 (2d + 1))` with `x = 2u − 1`.
#[inline]
fn add_step(mu: &mut Moments, u: f64, height: f64) {
    /// `P_{d+1} = A[d] x P_d − B[d] P_{d−1}` and the integral's scale `S[d]`.
    const RECURRENCE: [[f64; 3]; MOMENTS] = {
        let mut t = [[0.0; 3]; MOMENTS];
        let mut d = 0;
        while d < MOMENTS {
            let n = d as f64;
            t[d] = [(2.0 * n + 1.0) / (n + 1.0), n / (n + 1.0), 0.5 / (2.0 * n + 1.0)];
            d += 1;
        }
        t
    };
    let x = 2.0 * u - 1.0;
    // the d = 0 integral is (1 − x) / 2, which the formula gives with P_{−1} = 1
    let (mut below, mut p) = (1.0, 1.0);
    for (m, [a, b, scale]) in mu.iter_mut().zip(RECURRENCE) {
        let above = (a * x).mul_add(p, -b * below);
        *m += height * scale * (below - above);
        (below, p) = (p, above);
    }
}

/// Adds a tick of the `±1` pulse with no sync reset. `wrap` is the time of the phase wrap.
#[inline]
fn add_pulse(
    mix: &mut Moments,
    phase: &PhasePoly,
    end: f64,
    duty: [f64; 2],
    wrap: Option<f64>,
    gain: f64,
) {
    let [start, rate, curve, ..] = phase.c;
    let slew = duty[1] - duty[0];
    if slew >= rate.min(rate + 2.0 * curve) {
        // the duty moves faster than the phase, so the comparator can also switch back
        let (pulse, _) = project_tick(&[*phase], &pulse_shape(duty), &[]);
        add_scaled(mix, &pulse, gain);
        return;
    }
    mix[0] += if start < duty[0] { gain } else { -gain };
    // the falling edge of this cycle, and of the next one if the phase gets that far
    for cycle in [0.0, 1.0] {
        let offset = start - cycle - duty[0];
        if offset < 0.0 && end - cycle > duty[1] {
            add_step(mix, rising_root(offset, rate - slew, curve), -2.0 * gain);
        }
    }
    if let Some(u) = wrap {
        add_step(mix, u, 2.0 * gain);
    }
}

/// `±1` pulse, high while the phase is below a duty that ramps across the tick.
fn pulse_shape(duty: [f64; 2]) -> Shape {
    Shape::Pulse {
        duty: PhasePoly::unit([duty[0], duty[1] - duty[0], 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
        pam: PhasePoly::unit([1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
        dc_balanced: false,
    }
}

#[inline]
fn add_scaled(mix: &mut Moments, moments: &Moments, gain: f64) {
    for (m, x) in mix.iter_mut().zip(moments) {
        *m = gain.mul_add(*x, *m);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::{PI, TAU};

    const SR: f64 = 44_100.0;
    const N: usize = 4096;

    /// One VCO's settings in a test render.
    struct Osc {
        hz: f64,
        pw: f64,
        saw: bool,
        pulse: bool,
    }

    /// `N` samples at the 2x rate after a warm-up of `N` samples.
    fn render(sr: f64, osc: &Osc, leader_hz: Option<f64>) -> Vec<f64> {
        let mut leader = SpmpVco::new(sr);
        let mut vco = SpmpVco::new(sr);
        let mut kernel = SpmpKernel::default();
        let mut out = Vec::with_capacity(2 * N);
        while out.len() < 2 * N {
            if let Some(hz) = leader_hz {
                let mut unheard = SILENT_PAIR;
                leader.step_host(hz, 0.5, true, false, None, 1.0, &mut unheard);
            }
            let sync = leader_hz.map(|_| &leader.sync_out);
            let mut mix = SILENT_PAIR;
            vco.step_host(osc.hz, osc.pw, osc.saw, osc.pulse, sync, 1.0, &mut mix);
            let (a, b) = kernel.push_pair(&mix);
            out.extend([a, b]);
        }
        out.split_off(N)
    }

    /// Amplitude of DFT bin `k`.
    fn amplitude(x: &[f64], k: usize) -> f64 {
        let (mut re, mut im) = (0.0, 0.0);
        for (i, v) in x.iter().enumerate() {
            let turn = ((k * i) % x.len()) as f64 / x.len() as f64;
            let (s, c) = (TAU * turn).sin_cos();
            re += v * c;
            im += v * s;
        }
        2.0 * re.hypot(im) / x.len() as f64
    }

    /// Loudest bin up to 20 kHz that is not a multiple of `fundamental`.
    fn worst_alias(x: &[f64], fundamental: usize) -> f64 {
        (1..(20_000.0 / (2.0 * SR) * N as f64) as usize)
            .filter(|k| k % fundamental != 0)
            .map(|k| amplitude(x, k))
            .fold(0.0, f64::max)
    }

    fn bin_hz(bin: usize) -> f64 {
        bin as f64 * 2.0 * SR / N as f64
    }

    #[test]
    fn saw_matches_its_fourier_series_without_aliasing() {
        let bin = 337; // 7.26 kHz
        let osc = Osc { hz: bin_hz(bin), pw: 0.5, saw: true, pulse: false };
        let x = render(SR, &osc, None);
        for h in 1..=2 {
            let ideal = 2.0 / (PI * h as f64);
            assert!((amplitude(&x, h * bin) - ideal).abs() < 1e-6, "partial {h}");
        }
        let alias = worst_alias(&x, bin);
        assert!(alias < 1e-8, "saw alias {alias:e}");
    }

    #[test]
    fn pulse_has_the_exact_duty_without_aliasing() {
        let bin = 337;
        let pw = 0.3;
        let duty = 0.08 + 0.84 * pw;
        let osc = Osc { hz: bin_hz(bin), pw, saw: false, pulse: true };
        let x = render(SR, &osc, None);
        let mean = x.iter().sum::<f64>() / x.len() as f64;
        assert!((mean - (2.0 * duty - 1.0)).abs() < 1e-8, "pulse mean {mean}");
        let ideal = 4.0 / PI * (PI * duty).sin();
        assert!((amplitude(&x, bin) - ideal).abs() < 1e-6);
        let alias = worst_alias(&x, bin);
        assert!(alias < 1e-8, "pulse alias {alias:e}");
    }

    #[test]
    fn hard_sync_locks_the_follower_to_the_leader_period() {
        for (saw, pulse) in [(true, false), (false, true), (true, true)] {
            let osc = Osc { hz: bin_hz(101) * 2.618, pw: 0.4, saw, pulse };
            let x = render(SR, &osc, Some(bin_hz(101)));
            let alias = worst_alias(&x, 101);
            assert!(alias < 1e-8, "sync alias {alias:e} (saw {saw}, pulse {pulse})");
            assert!(amplitude(&x, 101) > 0.01, "synced output lost the leader's pitch");
        }
    }

    #[test]
    fn hard_sync_catches_wraps_that_land_on_a_tick_boundary() {
        // 1024 Hz at 65536 ticks/s: a leader period is exactly 64 ticks in binary, so every
        // wrap falls between two ticks
        let osc = Osc { hz: 1024.0 * 1.37, pw: 0.5, saw: true, pulse: false };
        let x = render(32_768.0, &osc, Some(1024.0));
        let drift = x
            .iter()
            .zip(&x[64..])
            .map(|(a, b)| (a - b).abs())
            .fold(0.0, f64::max);
        assert!(drift < 1e-8, "follower is not periodic with its leader: {drift:e}");
    }

    /// Runs `osc(sample) -> (hz, pw)` and compares every tick with the crate's own
    /// `project_tick` on the same phase polynomial.
    fn assert_matches_projection(saw: bool, osc: impl Fn(f64) -> (f64, f64)) {
        let mut vco = SpmpVco::new(SR);
        let shape_gain = if saw { 1.0 } else { 0.5 };
        for i in 0..20_000 {
            let (hz, pw) = osc(f64::from(i) / SR);
            let duty1 = 0.08 + 0.84 * pw;
            let duty0 = vco.duty.unwrap_or(duty1);
            let mut mix = SILENT_PAIR;
            vco.step_host(hz, pw, saw, !saw, None, shape_gain, &mut mix);
            let duties = [duty0, 0.5 * (duty0 + duty1), duty1];
            for k in 0..2 {
                let shape = if saw { Shape::Saw } else { pulse_shape([duties[k], duties[k + 1]]) };
                let (exact, end) = project_tick(&[vco.sync_out[k].phase], &shape, &[]);
                for (d, (x, y)) in exact.iter().zip(&mix[k]).enumerate() {
                    let err = (x * shape_gain - y).abs();
                    assert!(err < 1e-12, "sample {i} tick {k} moment {d}: off by {err:e}");
                }
                let next = if k == 0 { vco.sync_out[1].phase.c[0] } else { vco.phase };
                assert!((end - end.floor() - next).abs() < 1e-12, "sample {i} tick {k}: phase");
            }
        }
    }

    #[test]
    fn every_tick_matches_the_crate_projection() {
        for saw in [true, false] {
            // steady, low to the 22 kHz limit (where one tick can hold three pulse edges)
            for hz in [55.0, 1_234.5, 7_000.0, 21_999.0] {
                assert_matches_projection(saw, |_| (hz, 0.02));
            }
            // audio-rate FM and PWM
            assert_matches_projection(saw, |t| {
                (
                    3_000.0 + 2_900.0 * (TAU * 1_234.5 * t).sin(),
                    0.5 + 0.45 * (TAU * 987.6 * t).sin(),
                )
            });
            // PWM faster than the phase: the comparator switches back within a cycle
            assert_matches_projection(saw, |t| (60.0, 0.5 + 0.45 * (TAU * 2_000.0 * t).sin()));
        }
    }
}

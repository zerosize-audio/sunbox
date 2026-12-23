//! Sunbox VCO 1 & VCO 2 on the CB-SPMP v3 oscillator (`cb-spmp`, referenced through Cargo).
//!
//! `cb-spmp` describes the continuous waveform of a tick exactly: a phase polynomial, and the
//! times at which the phase wraps or is reset. A VCO here draws that waveform on a [`Canvas`] as
//! a smooth curve plus steps at their exact times.
//!
//! In a voice the canvas is the [`Excitation`] of the filter, which runs on the continuous
//! waveform itself. Nothing is band-limited before the filter; one projection behind the VCA
//! does it for the whole voice. The other canvas is the crate's own 16 Legendre moments per
//! tick, which [`SpmpKernel`] filters, for listening to a VCO alone.
//!
//! The crate's `project_tick` is the reference for every tick in the tests.

use std::sync::OnceLock;

use cb_spmp::TzSyncMode;
use cb_spmp::exact::{MOMENTS, Moments, PhasePoly, RING_TICKS, V3Filter, sync_events};
use cb_spmp::simd::ring_dot;
use exco::{Edge, Excitation};

/// Level of each waveform when saw and pulse sound together.
const DUAL_WAVE_GAIN: f64 = 0.68;

static FILTER: OnceLock<V3Filter> = OnceLock::new();

/// One tick (`0 <= u <= 1`) that waveforms are added to.
pub trait Canvas {
    /// Adds `c0 + c1 u + c2 u^2`.
    fn curve(&mut self, c: [f64; 3]);
    /// Adds a step of `height` at `u`, held to the end of the tick.
    fn step(&mut self, u: f64, height: f64);
}

impl Canvas for Excitation {
    #[inline]
    fn curve(&mut self, [a, b, c]: [f64; 3]) {
        self.add_smooth([a, b, c, 0.0]);
    }

    #[inline]
    fn step(&mut self, u: f64, height: f64) {
        self.add_edge(Edge {
            t: u,
            jump: height,
            bend: 0.0,
        });
    }
}

impl Canvas for Moments {
    #[inline]
    fn curve(&mut self, [a, b, c]: [f64; 3]) {
        self[0] += a + 0.5 * b + c / 3.0;
        self[1] += (b + c) / 6.0;
        self[2] += c / 30.0;
    }

    #[inline]
    fn step(&mut self, u: f64, height: f64) {
        add_step(self, u, height);
    }
}

/// A waveform on its way to the canvas: scaled by its level, and with its mean noted for the
/// routing sources, which hear it at full level even when the mixer does not.
struct Tap<'a, C> {
    canvas: &'a mut C,
    gain: f64,
    mean: f64,
}

impl<'a, C: Canvas> Tap<'a, C> {
    #[inline]
    fn new(canvas: &'a mut C, gain: f64) -> Self {
        Self {
            canvas,
            gain,
            mean: 0.0,
        }
    }

    #[inline]
    fn curve(&mut self, [a, b, c]: [f64; 3]) {
        self.mean += a + 0.5 * b + c / 3.0;
        if self.gain != 0.0 {
            self.canvas.curve([a, b, c].map(|x| x * self.gain));
        }
    }

    #[inline]
    fn step(&mut self, u: f64, height: f64) {
        self.mean += height * (1.0 - u);
        // a silent step would only cut the filter's tick in two
        if self.gain != 0.0 {
            self.canvas.step(u, height * self.gain);
        }
    }
}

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
        sync_events(
            &[wrap],
            0.0,
            TzSyncMode::RisingEdgeOnly,
            &mut vco.sync_events,
        );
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

    /// Advances one host sample (two ticks) and adds this VCO's waveforms, scaled by `gain`,
    /// to `mix`.
    ///
    /// Frequency and pulse width ramp linearly from their previous values, so audio-rate FM
    /// and PWM have no steps at the host rate. With `leader` set, the phase resets at the
    /// leader's exact wrap times.
    #[inline]
    #[allow(clippy::too_many_arguments)]
    pub fn step_host<C: Canvas>(
        &mut self,
        freq_hz: f64,
        pw_norm: f64,
        saw_on: bool,
        pulse_on: bool,
        leader: Option<&[SyncTick; 2]>,
        gain: f64,
        mix: &mut [C; 2],
    ) {
        let rate_end = freq_hz.clamp(8.0, 22_000.0) * self.tick_s;
        let duty_end = pw_norm.clamp(0.0, 1.0).mul_add(0.84, 0.08);
        let rate_start = self.rate.replace(rate_end).unwrap_or(rate_end);
        let duty_start = self.duty.replace(duty_end).unwrap_or(duty_end);
        let rates = [rate_start, 0.5 * (rate_start + rate_end), rate_end];
        let duties = [duty_start, 0.5 * (duty_start + duty_end), duty_end];

        let gain = if saw_on && pulse_on {
            gain * DUAL_WAVE_GAIN
        } else {
            gain
        };
        let saw_gain = if saw_on { gain } else { 0.0 };
        let pulse_gain = if pulse_on { gain } else { 0.0 };

        let mut saw_mean = 0.0;
        self.raw_pulse = 0.0;
        for (i, canvas) in mix.iter_mut().enumerate() {
            saw_mean += self.tick(
                i,
                [rates[i], rates[i + 1]],
                [duties[i], duties[i + 1]],
                leader.map(|ticks| &ticks[i]),
                saw_gain,
                pulse_gain,
                canvas,
            );
        }
        self.raw_out = 0.5 * saw_mean;
    }

    /// Renders tick `index` of the host sample and returns the saw's mean over it.
    #[inline]
    #[allow(clippy::too_many_arguments)]
    fn tick<C: Canvas>(
        &mut self,
        index: usize,
        rate: [f64; 2],
        duty: [f64; 2],
        leader: Option<&SyncTick>,
        saw_gain: f64,
        pulse_gain: f64,
        canvas: &mut C,
    ) -> f64 {
        let start = self.phase;
        let curve = 0.5 * (rate[1] - rate[0]);
        let end = start + rate[0] + curve;
        let phase = [start, rate[0], curve];
        let leader = leader.filter(|l| l.wrapped);

        self.sync_events.clear();
        if let Some(l) = leader {
            sync_events(
                &[l.phase],
                0.0,
                TzSyncMode::RisingEdgeOnly,
                &mut self.sync_events,
            );
        }
        let mut saw = Tap::new(canvas, saw_gain);
        let phase_end = draw_saw(&mut saw, phase, &self.sync_events);
        let saw_mean = saw.mean;
        if self.sense_pulse || pulse_gain != 0.0 {
            let mut pulse = Tap::new(canvas, pulse_gain);
            let slew = duty[1] - duty[0];
            // a duty that moves faster than the phase can also switch the comparator back
            if self.sync_events.is_empty() && end < 2.0 && slew < rate[0].min(rate[1]) {
                draw_pulse(&mut pulse, phase, end, duty);
            } else {
                draw_any_pulse(&mut pulse, phase, duty, &self.sync_events);
            }
            if self.sense_pulse {
                self.raw_pulse += 0.5 * pulse.mean;
            }
        }
        self.phase = if leader.is_some_and(|l| l.at_end) {
            0.0
        } else {
            phase_end
        };

        self.sync_out[index] = SyncTick {
            phase: PhasePoly::unit([start, rate[0], curve, 0.0, 0.0, 0.0, 0.0, 0.0]),
            wrapped: end >= 1.0,
            at_end: end >= 1.0 && end.fract() == 0.0,
        };
        saw_mean
    }
}

/// Draws `2 frac(phase) − 1` for a rising phase `p + w u + c u²` that jumps to the given values
/// at the `sync` times. Returns the phase at the end, in `[0, 1)`.
#[inline]
fn draw_saw<C: Canvas>(out: &mut Tap<C>, [p, w, c]: [f64; 3], sync: &[(f64, f64)]) -> f64 {
    out.curve([2.0 * p - 1.0, 2.0 * w, 2.0 * c]);
    let at = |u: f64| (c * u + w) * u;
    // the phase is `offset + w u + c u²`
    let mut offset = p;
    for &(until, reset) in sync.iter().chain([&(1.0, f64::NAN)]) {
        while offset + at(until) >= 1.0 {
            out.step(rising_root(offset - 1.0, w, c), -2.0);
            offset -= 1.0;
        }
        if !reset.is_nan() {
            out.step(until, 2.0 * (reset - offset - at(until)));
            offset = reset - at(until);
        }
    }
    offset + at(1.0)
}

/// Draws a `±1` pulse, high while the phase is below a duty that ramps across the tick, for a
/// phase that outruns the duty and wraps at most once.
#[inline]
fn draw_pulse<C: Canvas>(out: &mut Tap<C>, [p, w, c]: [f64; 3], end: f64, duty: [f64; 2]) {
    let slew = duty[1] - duty[0];
    out.curve([if p < duty[0] { 1.0 } else { -1.0 }, 0.0, 0.0]);
    // the falling edge of this cycle, and of the next one if the phase gets that far
    for cycle in [0.0, 1.0] {
        let offset = p - cycle - duty[0];
        if offset < 0.0 && end - cycle > duty[1] {
            out.step(rising_root(offset, w - slew, c), -2.0);
        }
    }
    if end >= 1.0 {
        out.step(rising_root(p - 1.0, w, c), 2.0);
    }
}

/// [`draw_pulse`] for any duty and with hard sync: collects every time at which the comparator
/// could switch and looks at its state between them.
fn draw_any_pulse<C: Canvas>(
    out: &mut Tap<C>,
    [p, w, c]: [f64; 3],
    duty: [f64; 2],
    sync: &[(f64, f64)],
) {
    const MOST: usize = 24;
    let slew = duty[1] - duty[0];
    let at = |u: f64| (c * u + w) * u;
    let mut level = f64::NAN;
    let (mut from, mut offset) = (0.0, p);
    for &(until, reset) in sync.iter().chain([&(1.0, f64::NAN)]) {
        // wraps, and the crossings of phase and duty in each cycle
        let mut cuts = [until; MOST];
        let mut n = 0;
        let mut cut = |u: f64| {
            if u > from && u < until && n < MOST {
                cuts[n] = u;
                n += 1;
            }
        };
        let mut cycle = (offset + at(from)).floor();
        while cycle <= offset + at(until) {
            cut(rising_root(offset - cycle, w, c));
            let (a, b) = (offset - cycle - duty[0], w - slew);
            let root = (b * b - 4.0 * a * c).max(0.0).sqrt();
            // both roots, in the form that does not cancel
            let q = -0.5 * (b + root.copysign(b));
            cut(q / c);
            cut(a / q);
            cycle += 1.0;
        }
        cuts[..n].sort_unstable_by(f64::total_cmp);
        let mut left = from;
        for right in cuts[..n].iter().copied().chain([until]) {
            if right > left {
                let mid = 0.5 * (left + right);
                let phase = offset + at(mid);
                let now = if phase - phase.floor() < slew.mul_add(mid, duty[0]) {
                    1.0
                } else {
                    -1.0
                };
                if level.is_nan() {
                    out.curve([now, 0.0, 0.0]);
                } else if now.to_bits() != level.to_bits() {
                    out.step(left, now - level);
                }
                level = now;
                left = right;
            }
        }
        from = until;
        offset = reset - at(until);
    }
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
            t[d] = [
                (2.0 * n + 1.0) / (n + 1.0),
                n / (n + 1.0),
                0.5 / (2.0 * n + 1.0),
            ];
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

#[cfg(test)]
mod tests {
    use super::*;
    use cb_spmp::exact::{Shape, project_tick};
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
        let osc = Osc {
            hz: bin_hz(bin),
            pw: 0.5,
            saw: true,
            pulse: false,
        };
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
        let osc = Osc {
            hz: bin_hz(bin),
            pw,
            saw: false,
            pulse: true,
        };
        let x = render(SR, &osc, None);
        let mean = x.iter().sum::<f64>() / x.len() as f64;
        assert!(
            (mean - (2.0 * duty - 1.0)).abs() < 1e-8,
            "pulse mean {mean}"
        );
        let ideal = 4.0 / PI * (PI * duty).sin();
        assert!((amplitude(&x, bin) - ideal).abs() < 1e-6);
        let alias = worst_alias(&x, bin);
        assert!(alias < 1e-8, "pulse alias {alias:e}");
    }

    #[test]
    fn hard_sync_locks_the_follower_to_the_leader_period() {
        for (saw, pulse) in [(true, false), (false, true), (true, true)] {
            let osc = Osc {
                hz: bin_hz(101) * 2.618,
                pw: 0.4,
                saw,
                pulse,
            };
            let x = render(SR, &osc, Some(bin_hz(101)));
            let alias = worst_alias(&x, 101);
            assert!(
                alias < 1e-8,
                "sync alias {alias:e} (saw {saw}, pulse {pulse})"
            );
            assert!(
                amplitude(&x, 101) > 0.01,
                "synced output lost the leader's pitch"
            );
        }
    }

    #[test]
    fn hard_sync_catches_wraps_that_land_on_a_tick_boundary() {
        // 1024 Hz at 65536 ticks/s: a leader period is exactly 64 ticks in binary, so every
        // wrap falls between two ticks
        let osc = Osc {
            hz: 1024.0 * 1.37,
            pw: 0.5,
            saw: true,
            pulse: false,
        };
        let x = render(32_768.0, &osc, Some(1024.0));
        let drift = x
            .iter()
            .zip(&x[64..])
            .map(|(a, b)| (a - b).abs())
            .fold(0.0, f64::max);
        assert!(
            drift < 1e-8,
            "follower is not periodic with its leader: {drift:e}"
        );
    }

    /// `±1` pulse, high while the phase is below a duty that ramps across the tick.
    fn pulse_shape(duty: [f64; 2]) -> Shape {
        Shape::Pulse {
            duty: PhasePoly::unit([duty[0], duty[1] - duty[0], 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
            pam: PhasePoly::unit([1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
            dc_balanced: false,
        }
    }

    /// Runs `osc(sample) -> (hz, pw)`, optionally synced to a leader, and compares every tick
    /// with the crate's own `project_tick` on the same phase polynomial and resets.
    fn assert_matches_projection(
        saw: bool,
        leader_hz: Option<f64>,
        osc: impl Fn(f64) -> (f64, f64),
    ) {
        let mut leader = SpmpVco::new(SR);
        let mut vco = SpmpVco::new(SR);
        let shape_gain = if saw { 1.0 } else { 0.5 };
        for i in 0..20_000 {
            let (hz, pw) = osc(f64::from(i) / SR);
            let duty1 = 0.08 + 0.84 * pw;
            let duty0 = vco.duty.unwrap_or(duty1);
            if let Some(hz) = leader_hz {
                let mut unheard = SILENT_PAIR;
                leader.step_host(hz, 0.5, false, false, None, 0.0, &mut unheard);
            }
            let sync = leader_hz.map(|_| &leader.sync_out);
            let mut mix = SILENT_PAIR;
            vco.step_host(hz, pw, saw, !saw, sync, shape_gain, &mut mix);
            let duties = [duty0, 0.5 * (duty0 + duty1), duty1];
            for k in 0..2 {
                let shape = if saw {
                    Shape::Saw
                } else {
                    pulse_shape([duties[k], duties[k + 1]])
                };
                let mut resets = vec![];
                if let Some(l) = sync.map(|s| s[k]).filter(|l| l.wrapped) {
                    sync_events(&[l.phase], 0.0, TzSyncMode::RisingEdgeOnly, &mut resets);
                }
                let (exact, end) = project_tick(&[vco.sync_out[k].phase], &shape, &resets);
                for (d, (x, y)) in exact.iter().zip(&mix[k]).enumerate() {
                    let err = (x * shape_gain - y).abs();
                    assert!(
                        err < 1e-12,
                        "sample {i} tick {k} moment {d}: off by {err:e}"
                    );
                }
                let next = if k == 0 {
                    vco.sync_out[1].phase.c[0]
                } else {
                    vco.phase
                };
                assert!(
                    (end - end.floor() - next).abs() < 1e-12,
                    "sample {i} tick {k}: phase"
                );
            }
        }
    }

    #[test]
    fn every_tick_matches_the_crate_projection() {
        for saw in [true, false] {
            // steady, low to the 22 kHz limit (where one tick can hold three pulse edges)
            for hz in [55.0, 1_234.5, 7_000.0, 21_999.0] {
                assert_matches_projection(saw, None, |_| (hz, 0.02));
            }
            // audio-rate FM and PWM
            assert_matches_projection(saw, None, |t| {
                (
                    3_000.0 + 2_900.0 * (TAU * 1_234.5 * t).sin(),
                    0.5 + 0.45 * (TAU * 987.6 * t).sin(),
                )
            });
            // PWM faster than the phase: the comparator switches back within a cycle
            assert_matches_projection(saw, None, |t| {
                (60.0, 0.5 + 0.45 * (TAU * 2_000.0 * t).sin())
            });
            // hard sync, alone and with FM and PWM at audio rate
            for leader in [441.7, 3_001.3, 17_003.0] {
                assert_matches_projection(saw, Some(leader), |_| (5_678.9, 0.3));
                assert_matches_projection(saw, Some(leader), |t| {
                    (
                        9_000.0 + 8_000.0 * (TAU * 1_234.5 * t).sin(),
                        0.5 + 0.45 * (TAU * 1_987.6 * t).sin(),
                    )
                });
            }
        }
    }
}

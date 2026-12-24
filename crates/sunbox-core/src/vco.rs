//! Sunbox VCO 1 & VCO 2 on the CB-SPMP v3 oscillator (`cb-spmp`, referenced through Cargo).
//!
//! `cb-spmp` describes the continuous waveform of a tick exactly: a phase polynomial, and the
//! times at which the phase wraps or is reset. A VCO here draws that waveform on a [`Canvas`] as
//! a smooth curve plus corners at their exact times.
//!
//! The VCOs are not ideal: the ramp takes time to fall back, its threshold is a little noisy and
//! the pitch drifts slowly ([`Circuit`]).
//!
//! In a voice the canvas is the [`Excitation`] of the filter, which runs on the continuous
//! waveform itself. Nothing is band-limited before the filter; one projection behind the VCA
//! does it for the whole voice. The other canvas is the crate's own 16 Legendre moments per
//! tick, which [`SpmpKernel`] filters, for listening to a VCO alone.
//!
//! The crate's `AnalogCore` is the reference for every tick in the tests.

use std::sync::OnceLock;

use cb_spmp::analog::Drift;
use cb_spmp::exact::{MOMENTS, Moments, RING_TICKS, V3Filter};
use cb_spmp::simd::ring_dot;
use exco::{Edge, Excitation};

/// Level of each waveform when saw and pulse sound together.
const DUAL_WAVE_GAIN: f64 = 0.68;

static FILTER: OnceLock<V3Filter> = OnceLock::new();

/// One tick (`0 <= u <= 1`) that waveforms are added to.
pub trait Canvas {
    /// Adds `c0 + c1 u + c2 u^2`.
    fn curve(&mut self, c: [f64; 3]);
    /// Adds a corner at `u`: a step of `jump` and a change of slope by `bend`, both held to the
    /// end of the tick.
    fn corner(&mut self, u: f64, jump: f64, bend: f64);
}

impl Canvas for Excitation {
    #[inline]
    fn curve(&mut self, [a, b, c]: [f64; 3]) {
        self.add_smooth([a, b, c, 0.0]);
    }

    #[inline]
    fn corner(&mut self, t: f64, jump: f64, bend: f64) {
        self.add_edge(Edge { t, jump, bend });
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
    fn corner(&mut self, u: f64, jump: f64, bend: f64) {
        add_corner(self, u, jump, bend);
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
        self.corner(u, height, 0.0);
    }

    #[inline]
    fn corner(&mut self, u: f64, jump: f64, bend: f64) {
        let rest = 1.0 - u;
        self.mean += (0.5 * bend).mul_add(rest, jump) * rest;
        // a silent corner would only cut the filter's tick in two
        if self.gain != 0.0 {
            self.canvas.corner(u, jump * self.gain, bend * self.gain);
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

/// How far a VCO's circuit is from the ideal one.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Circuit {
    /// Time the ramp takes to fall back over its full height, in seconds.
    pub reset_s: f64,
    /// Noise of the threshold at which it does, in cycles: each cycle ends up to twice this early.
    pub jitter: f64,
    /// RMS size of the slow pitch drift, in cents.
    pub drift_cents: f64,
}

impl Circuit {
    /// A perfect VCO.
    pub const IDEAL: Self = Self {
        reset_s: 0.0,
        jitter: 0.0,
        drift_cents: 0.0,
    };

    /// The VCOs of a voice card. Chosen by ear, not measured on a SunSyn.
    pub const SUNBOX: Self = Self {
        reset_s: 5e-6,
        jitter: 1e-4,
        drift_cents: 1.0,
    };
}

/// Most stretches in a tick: the fastest VCO wraps once in three ticks, and so does its leader.
const MOST: usize = 12;

/// A stretch of the tick, up to `until`, on which the core phase is `c0 + c1 u + c2 u²`.
#[derive(Debug, Clone, Copy, Default)]
struct Stretch {
    until: f64,
    c: [f64; 3],
}

/// A short list on the stack; what does not fit is dropped.
#[derive(Debug, Clone, Copy)]
pub struct Few<T, const N: usize> {
    items: [T; N],
    len: usize,
}

impl<T: Copy + Default, const N: usize> Default for Few<T, N> {
    fn default() -> Self {
        Self {
            items: [T::default(); N],
            len: 0,
        }
    }
}

impl<T: Copy, const N: usize> Few<T, N> {
    #[inline]
    fn push(&mut self, item: T) {
        if let Some(slot) = self.items.get_mut(self.len) {
            *slot = item;
            self.len += 1;
        }
    }
}

impl<T, const N: usize> std::ops::Deref for Few<T, N> {
    type Target = [T];
    #[inline]
    fn deref(&self) -> &[T] {
        &self.items[..self.len]
    }
}

/// The times at which a VCO wrapped during a tick, `0 < u <= 1`: a hard-sync follower's resets.
pub type SyncTick = Few<f64, 4>;

/// One Sunbox analog VCO, rendered by CB-SPMP.
#[derive(Clone)]
pub struct SpmpVco {
    /// Phase of the core: `0..=1`, from the bottom of the ramp to the threshold.
    phase: f64,
    /// Where this cycle's ramp ends.
    threshold: f64,
    /// Ticks until the ramp is back at 0, while it falls.
    falling: f64,
    circuit: Circuit,
    /// Duration of a full reset in ticks.
    reset_ticks: f64,
    drift: Drift,
    /// Seconds of drift so far, and the frequency factor it gives.
    drift_time: f64,
    drift_ratio: f64,
    /// Host samples until the drift is looked up again.
    drift_wait: u32,
    rng: u64,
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
}

impl SpmpVco {
    /// Creates a VCO. `seed` starts its drift and jitter.
    #[must_use]
    pub fn new(host_sample_rate_hz: f64, circuit: Circuit, seed: u64) -> Self {
        let mut vco = Self {
            phase: 0.0,
            threshold: 1.0,
            falling: 0.0,
            circuit,
            reset_ticks: 0.0,
            drift: Drift::new(seed, circuit.drift_cents),
            drift_time: 0.0,
            drift_ratio: 1.0,
            drift_wait: 0,
            rng: seed | 1,
            rate: None,
            duty: None,
            tick_s: 0.0,
            raw_out: 0.0,
            raw_pulse: 0.0,
            sense_pulse: false,
            sync_out: [SyncTick::default(); 2],
        };
        vco.threshold = vco.next_threshold();
        vco.set_host_sample_rate(host_sample_rate_hz);
        vco
    }

    /// Sets the 2x tick duration for a new host sample rate.
    pub fn set_host_sample_rate(&mut self, host_sample_rate_hz: f64) {
        self.tick_s = 1.0 / (host_sample_rate_hz * 2.0).max(16_000.0);
        self.reset_ticks = self.circuit.reset_s / self.tick_s;
        self.rate = None;
    }

    /// Same generator as the library's `AnalogCore`, against which the tests hold this one.
    #[inline]
    #[allow(clippy::cast_precision_loss)]
    fn next_threshold(&mut self) -> f64 {
        if self.circuit.jitter <= 0.0 {
            return 1.0;
        }
        self.rng ^= self.rng << 13;
        self.rng ^= self.rng >> 7;
        self.rng ^= self.rng << 17;
        let r = (self.rng >> 11) as f64 / (1u64 << 52) as f64 - 1.0;
        self.circuit.jitter.mul_add(-(1.0 + r), 1.0)
    }

    /// The rate, in cycles per tick, that the ramp has to rise at for `hz`: faster than the
    /// pitch, since tuning makes up for the time that the reset takes.
    #[inline]
    fn ramp_rate(&mut self, hz: f64) -> f64 {
        /// Host samples per look at the drift, whose fastest part takes a sixth of a second.
        const EVERY: u32 = 32;
        if self.circuit.drift_cents > 0.0 {
            if self.drift_wait == 0 {
                self.drift_wait = EVERY;
                self.drift_ratio = self.drift.ratio(self.drift_time);
                self.drift_time += 2.0 * self.tick_s * f64::from(EVERY);
            }
            self.drift_wait -= 1;
        }
        let rate = (hz * self.drift_ratio).clamp(8.0, 22_000.0) * self.tick_s;
        let reset = self.reset_ticks * (1.0 - self.circuit.jitter);
        rate / (1.0 - (rate * reset).min(0.5))
    }

    /// Phase of the rising saw's zero crossing, where the front panel's Restart begins.
    pub const ZERO_CROSSING: f64 = 0.5;

    /// Jumps to `phase` (`[0, 1)` cycles).
    pub fn set_phase(&mut self, phase: f64) {
        self.phase = phase;
        self.falling = 0.0;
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
        let rate_end = self.ramp_rate(freq_hz);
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
        let (path, wraps) = self.run_core(rate, leader.map_or(&[], |l| l));
        self.sync_out[index] = wraps;
        let mut saw = Tap::new(canvas, saw_gain);
        draw_saw(&mut saw, &path);
        let saw_mean = saw.mean;
        if self.sense_pulse || pulse_gain != 0.0 {
            let mut pulse = Tap::new(canvas, pulse_gain);
            draw_pulse(&mut pulse, &path, duty);
            if self.sense_pulse {
                self.raw_pulse += 0.5 * pulse.mean;
            }
        }
        saw_mean
    }

    /// Moves the core by one tick, resetting at the `sync` times too. Returns its phase over the
    /// tick and the times at which it reached its threshold.
    #[inline]
    fn run_core(&mut self, rate: [f64; 2], sync: &[f64]) -> (Few<Stretch, MOST>, SyncTick) {
        let steady = 1.0 - self.circuit.jitter;
        let (w, c) = (rate[0] * steady, 0.5 * (rate[1] - rate[0]) * steady);
        let at = |u: f64| (c * u + w) * u;
        let mut path = Few::default();
        let mut wraps = SyncTick::default();
        let mut sync = sync;
        let mut from = 0.0;
        while from < 1.0 {
            if self.falling > 0.0 {
                let until = (from + self.falling).min(1.0);
                let len = until - from;
                self.falling = if until < 1.0 { 0.0 } else { self.falling - len };
                let slope = -1.0 / self.reset_ticks;
                // the drive's curvature stays in, bent back so that both ends are exact: too
                // small to hear over a reset, and corners then describe the whole waveform
                let c1 = slope - c * (from + until);
                path.push(Stretch {
                    until,
                    c: [self.phase - (c * from + c1) * from, c1, c],
                });
                self.phase = if self.falling > 0.0 {
                    slope.mul_add(len, self.phase)
                } else {
                    0.0
                };
                // the switch is already closed for a pulse that comes now
                while let [u, rest @ ..] = sync
                    && *u < until
                {
                    sync = rest;
                }
                from = until;
                continue;
            }
            let offset = self.phase - at(from);
            let stop = sync.first().copied().unwrap_or(1.0);
            let end = offset + at(stop);
            let wrapped = end >= self.threshold;
            let mut synced = false;
            let until = if wrapped {
                rising_root(offset - self.threshold, w, c).clamp(from, stop)
            } else {
                stop
            };
            path.push(Stretch {
                until,
                c: [offset, w, c],
            });
            if wrapped {
                wraps.push(until);
                self.phase = self.threshold;
                self.threshold = self.next_threshold();
            } else {
                self.phase = end;
            }
            if let [u, rest @ ..] = sync
                && *u <= until
            {
                sync = rest;
                synced = true;
            }
            if wrapped || synced {
                self.falling = self.reset_ticks * self.phase;
                if self.falling <= 0.0 {
                    self.phase = 0.0;
                }
            }
            from = until;
        }
        (path, wraps)
    }
}

/// Draws the ramp, `2 phase − 1`.
#[inline]
fn draw_saw<C: Canvas>(out: &mut Tap<C>, path: &[Stretch]) {
    out.curve([
        2.0 * path[0].c[0] - 1.0,
        2.0 * path[0].c[1],
        2.0 * path[0].c[2],
    ]);
    for pair in path.windows(2) {
        let (u, bend) = (pair[0].until, pair[1].c[1] - pair[0].c[1]);
        let jump = bend.mul_add(u, pair[1].c[0] - pair[0].c[0]);
        if u < 1.0 {
            out.corner(u, 2.0 * jump, 2.0 * bend);
        }
    }
}

/// Draws a `±1` pulse, high while the core's phase is below a duty that ramps across the tick.
#[inline]
fn draw_pulse<C: Canvas>(out: &mut Tap<C>, path: &[Stretch], duty: [f64; 2]) {
    let slew = duty[1] - duty[0];
    let mut level = f64::NAN;
    let mut from = 0.0;
    for &Stretch {
        until,
        c: [p, w, c],
    } in path
    {
        // where phase and duty meet: twice at most, in the form that does not cancel
        let (a, b) = (p - duty[0], w - slew);
        let root = (b * b - 4.0 * a * c).max(0.0).sqrt();
        let q = -0.5 * (b + root.copysign(b));
        let (one, two) = (a / q, q / c);
        let mut left = from;
        for right in [one.min(two), one.max(two), until] {
            if !(right > left && right <= until) {
                continue;
            }
            let mid = 0.5 * (left + right);
            let now = if (c * mid + b).mul_add(mid, a) < 0.0 {
                1.0
            } else {
                -1.0
            };
            if level.is_nan() {
                out.curve([now, 0.0, 0.0]);
            } else if (now - level).abs() > 1.0 {
                out.step(left, now - level);
            }
            level = now;
            left = right;
        }
        from = until;
    }
}

/// Root in `[0, 1]` of `a + b u + c u²`, rising through zero on the tick (`a ≤ 0`).
#[inline]
fn rising_root(a: f64, b: f64, c: f64) -> f64 {
    let disc = b.mul_add(b, -4.0 * a * c).max(0.0);
    (-2.0 * a / (b + disc.sqrt())).clamp(0.0, 1.0)
}

/// Adds the exact moments of a corner at `u`: a step of `jump` and a ramp of slope `bend`, held to
/// the end of the tick. The step has
/// `∫_u^1 P_d(2t − 1) dt = (P_{d−1}(x) − P_{d+1}(x)) / (2 (2d + 1))` with `x = 2u − 1`.
///
/// and the ramp is the integral of steps at every later time, which the same formula gives again.
#[inline]
fn add_corner(mu: &mut Moments, u: f64, jump: f64, bend: f64) {
    /// `P_{d+1} = A[d] x P_d − B[d] P_{d−1}` and the integral's scale `S[d]`.
    const RECURRENCE: [[f64; 3]; MOMENTS + 1] = {
        let mut t = [[0.0; 3]; MOMENTS + 1];
        let mut d = 0;
        while d <= MOMENTS {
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
    let mut steps = [0.0; MOMENTS + 1];
    // the d = 0 integral is (1 − x) / 2, which the formula gives with P_{−1} = 1
    let (mut below, mut p) = (1.0, 1.0);
    for (m, [a, b, scale]) in steps.iter_mut().zip(RECURRENCE) {
        let above = (a * x).mul_add(p, -b * below);
        *m = scale * (below - above);
        (below, p) = (p, above);
    }
    for (d, m) in mu.iter_mut().enumerate() {
        let ramp = if d == 0 {
            0.5 * (1.0 - u) * (1.0 - u)
        } else {
            RECURRENCE[d][2] * (steps[d - 1] - steps[d + 1])
        };
        *m += jump.mul_add(steps[d], bend * ramp);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use cb_spmp::analog::{AnalogCore, CoreParams, CoreWave};
    use cb_spmp::exact::PhasePoly;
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
        let mut leader = SpmpVco::new(sr, Circuit::IDEAL, 1);
        let mut vco = SpmpVco::new(sr, Circuit::IDEAL, 1);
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

    const ANALOG: Circuit = Circuit {
        reset_s: 18e-6,
        jitter: 2e-3,
        drift_cents: 0.0,
    };

    /// Runs `osc(sample) -> (hz, pw)`, optionally synced to a leader, and compares every tick
    /// with the library's own analog core on the same drive.
    fn assert_matches_core(
        saw: bool,
        circuit: Circuit,
        leader_hz: Option<f64>,
        tolerance: f64,
        osc: impl Fn(f64) -> (f64, f64),
    ) {
        let mut leader = SpmpVco::new(SR, circuit, 7);
        let mut vco = SpmpVco::new(SR, circuit, 9);
        let params = CoreParams {
            jitter: circuit.jitter,
            ..CoreParams::IDEAL
        }
        .with_reset_seconds(circuit.reset_s, 2.0 * SR);
        let mut core = AnalogCore::new(params, 9);
        let line = |a: f64, b: f64, c: f64| PhasePoly::unit([a, b, c, 0.0, 0.0, 0.0, 0.0, 0.0]);
        let gain = if saw { 1.0 } else { 0.5 };
        for i in 0..20_000 {
            let (hz, pw) = osc(f64::from(i) / SR);
            let duty1 = 0.08 + 0.84 * pw;
            let duty0 = vco.duty.unwrap_or(duty1);
            let rate0 = vco.rate;
            if let Some(hz) = leader_hz {
                let mut unheard = SILENT_PAIR;
                leader.step_host(hz, 0.5, false, false, None, 0.0, &mut unheard);
            }
            let sync = leader_hz.map(|_| &leader.sync_out);
            let mut mix = SILENT_PAIR;
            vco.step_host(hz, pw, saw, !saw, sync, gain, &mut mix);
            let rate1 = vco.rate.unwrap();
            let rate0 = rate0.unwrap_or(rate1);
            let ramp = [rate0, 0.5 * (rate0 + rate1), rate1];
            let duties = [duty0, 0.5 * (duty0 + duty1), duty1];
            for k in 0..2 {
                let drive = line(0.0, ramp[k], 0.5 * (ramp[k + 1] - ramp[k]));
                core.tick(&[drive], sync.map_or(&[], |s| &s[k]));
                let wave = if saw {
                    CoreWave::Saw
                } else {
                    CoreWave::Pulse {
                        duty: line(duties[k], duties[k + 1] - duties[k], 0.0),
                    }
                };
                let mut exact = [0.0; MOMENTS];
                core.project(&wave, &mut exact);
                for (d, (x, y)) in exact.iter().zip(&mix[k]).enumerate() {
                    let err = (x * gain - y).abs();
                    assert!(
                        err < tolerance,
                        "saw {saw} sample {i} tick {k} moment {d}: off by {err:e}"
                    );
                }
            }
            let phase_err = (core.phase() - vco.phase).abs();
            assert!(phase_err < 1e-9, "sample {i}: phase off by {phase_err:e}");
        }
    }

    #[test]
    fn every_tick_matches_the_analog_core_of_the_library() {
        for (circuit, fm_tolerance) in [(Circuit::IDEAL, 1e-9), (ANALOG, 2e-3)] {
            for saw in [true, false] {
                // steady, low to the 22 kHz limit
                for hz in [55.0, 1_234.5, 7_000.0, 21_999.0] {
                    assert_matches_core(saw, circuit, None, 1e-9, |_| (hz, 0.02));
                }
                // PWM faster than the phase: the comparator switches back within a cycle
                assert_matches_core(saw, circuit, None, 1e-9, |t| {
                    (60.0, 0.5 + 0.45 * (TAU * 2_000.0 * t).sin())
                });
                // audio-rate FM and PWM
                assert_matches_core(saw, circuit, None, fm_tolerance, |t| {
                    (
                        3_000.0 + 2_900.0 * (TAU * 1_234.5 * t).sin(),
                        0.5 + 0.45 * (TAU * 987.6 * t).sin(),
                    )
                });
                // hard sync, alone and with FM and PWM at audio rate
                for leader in [441.7, 3_001.3, 17_003.0] {
                    assert_matches_core(saw, circuit, Some(leader), 1e-9, |_| (5_678.9, 0.3));
                    assert_matches_core(saw, circuit, Some(leader), 2.0 * fm_tolerance, |t| {
                        (
                            9_000.0 + 8_000.0 * (TAU * 1_234.5 * t).sin(),
                            0.5 + 0.45 * (TAU * 1_987.6 * t).sin(),
                        )
                    });
                }
            }
        }
    }

    #[test]
    fn an_analog_vco_is_in_tune() {
        for hz in [65.4, 440.0, 4_000.0] {
            let mut vco = SpmpVco::new(SR, ANALOG, 3);
            let mut cycles = 0;
            for _ in 0..441_000 {
                vco.step_host(hz, 0.5, true, false, None, 1.0, &mut SILENT_PAIR.clone());
                cycles += vco.sync_out[0].len() + vco.sync_out[1].len();
            }
            assert!(
                (cycles as f64 / 10.0 - hz).abs() < 0.3,
                "{hz} Hz: {cycles} cycles"
            );
        }
    }
}

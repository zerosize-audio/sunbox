//! The X-Pole VCF and the VCA behind it, both on the continuous waveform.
//!
//! The circuit is solved by the `exco` crate: four saturating OTA-C poles, each a low-pass or a
//! high-pass with its own cutoff, in a saturating resonance loop. It hears the oscillators' edges
//! at their exact times, and the VCA's saturation acts on its continuous output. One projection
//! turns the result into one sample per tick, so nothing before it can alias, and cutoff,
//! resonance and level may all move at audio rate.
//!
//! Each voice card has a [`Vcf`] with its parts and its controls. The [`FilterBank`] solves four of
//! them at a time.

use exco::{Circuit, Controls, Excitation, Mix, Pole, Quartet, Vca, per_tick};

use crate::voice::{AnalogVoice, NUM_VOICES, fast_exp2};

/// Filter pole frequency (Hz) with every cutoff CV at 0. Trimmed as JoMoX tunes the filter: with
/// the firmware's "Filter Calib" patch (`0x2D80`, cutoff and poles at `0x80`) and note 72 held,
/// the self-oscillating filter whistles one octave above VCO 1.
pub(crate) const FILTER_BASE_HZ: f64 = 7.7834;
/// How far a pole's own CV moves it (octaves).
const POLE_OCT: f64 = 4.5;
/// Highest pole frequency (octaves above [`FILTER_BASE_HZ`]), 20.3 kHz.
const TOP_OCT: f64 = 11.35;
/// Resonance loop gain at full CV. Factory presets whose only sound source is the whistling filter
/// ("Voltage 01/02", with pole 1 far above the others) need about 7; four equal poles need 4. The
/// cubic taper keeps the onset near the top of the range, as the manual describes.
const RESO_LOOP_GAIN: f64 = 7.5;
/// Limits the loop gain with one low-pass and three high-pass poles to 1 plus this many times the
/// fastest pole's frequency over the low-pass's. That is 4 for equal poles.
///
/// Such a loop can run away up to `gain - 1` times as fast as its low-pass, near 48 kHz with the
/// poles at the top, and following it there takes several times the work of any other mode. It
/// starts to whistle well below the limit, at 3.3 for equal poles, so nothing goes missing.
const RUNAWAY: f64 = 3.0;
/// Input gain per unit of loop gain, which makes up for the level that negative feedback takes.
const RESO_MAKEUP: f64 = 0.36;
/// Thermal noise (−105 dB), so that the filter starts to whistle with all oscillators muted.
const THERMAL_NOISE: f64 = 5.0e-6;
/// How much of the whistle's pitch sag to take out (`exco::Circuit::pitch_hold`). The hardware has
/// none of it, so its tuning procedure and factory presets expect 0.
const PITCH_HOLD: f64 = 0.0;

/// Limits of the discrete VCA (LM13700 / CA3080): its input pair and its output stage.
const VCA_IN: f64 = 1.45;
const VCA_OUT: f64 = 1.45;

/// `±1` noise that is always the same for the same seed.
fn next_unit(state: &mut u64) -> f64 {
    *state ^= *state << 13;
    *state ^= *state >> 7;
    *state ^= *state << 17;
    ((*state >> 11) as f64) * (2.0 / ((1u64 << 53) as f64)) - 1.0
}

/// The VCA, with a subtle transistor mismatch per voice (±0.025..0.042).
fn seeded_vca(seed: u64) -> Vca {
    let u = next_unit(&mut (seed ^ 0x5643_4153_4154_3031));
    Vca::new(VCA_IN, VCA_OUT, 0.025_f64.copysign(u) + 0.017 * u)
}

/// Longest step of the solver (radians that the fastest pole turns). `exco`'s default is a quarter of
/// this, for up to twice the time. Measured errors stay 150 dB below the signal, and 50 dB below it
/// for a single low-pass whistling at the top of the range.
const MAX_ANGLE: f64 = 1.0;

/// The solver behind all eight filters and VCAs: voices 1 to 4 are computed together, and 5 to 8.
///
/// Three voices of a quartet take as long as four. One or two take less, because it then computes each
/// by itself, so a voice has to sleep as soon as it is silent.
#[derive(Debug, Clone)]
pub struct FilterBank {
    /// For the cards that take one step per host sample, and for those that take several. A
    /// quartet runs its voices in lockstep, so the two kinds cannot share one.
    ///
    /// They are too large for the small stacks that some hosts give their threads.
    pub(crate) slow: Box<Solvers>,
    pub(crate) fast: Box<Solvers>,
}

/// Solvers for all cards that take their steps together.
#[derive(Debug, Clone)]
pub(crate) struct Solvers {
    quartets: [Quartet; NUM_VOICES / LANES],
}

/// Voices in a [`Quartet`].
const LANES: usize = 4;

impl FilterBank {
    /// The solver for these voice cards, with empty capacitors.
    #[must_use]
    pub fn new(cards: &[AnalogVoice; NUM_VOICES]) -> Self {
        let slow = Box::new(Solvers::new(cards));
        Self {
            fast: slow.clone(),
            slow,
        }
    }
}

impl Solvers {
    fn new(cards: &[AnalogVoice; NUM_VOICES]) -> Self {
        Self {
            quartets: std::array::from_fn(|q| {
                let mut quartet = Quartet::new(
                    std::array::from_fn(|l| cards[LANES * q + l].vcf.circuit),
                    std::array::from_fn(|l| cards[LANES * q + l].vcf.poles),
                );
                quartet.set_max_angle(MAX_ANGLE);
                // The proof of every step's accuracy would take a third to a half of the time.
                quartet.set_max_error(f64::INFINITY);
                quartet
            }),
        }
    }

    /// Runs one step of `TICKS` ticks of the cards in `sounding` (bit `v` is card `v`) through
    /// their filters and VCAs. Returns a band-limited sample per tick for each, 16 ticks late.
    /// The other cards sleep, and their capacitors keep their charge.
    pub(crate) fn process<const TICKS: usize>(
        &mut self,
        cards: &mut [AnalogVoice; NUM_VOICES],
        sounding: u8,
    ) -> [[f64; TICKS]; NUM_VOICES] {
        let mut out = [[0.0; TICKS]; NUM_VOICES];
        let quartets = self
            .quartets
            .iter_mut()
            .zip(cards.as_chunks_mut::<LANES>().0);
        for (q, ((quartet, cards), out)) in quartets.zip(out.as_chunks_mut::<LANES>().0).enumerate()
        {
            for (l, card) in cards.iter_mut().enumerate() {
                let sounds = sounding >> (LANES * q + l) & 1 == 1;
                if !sounds {
                    if quartet.is_awake(l) {
                        quartet.sleep(l);
                    }
                    continue;
                }
                if std::mem::take(&mut card.vcf.fresh) || !quartet.is_awake(l) {
                    quartet.wake(l);
                }
                quartet.set_poles(l, card.vcf.poles);
            }
            *out = quartet.process(
                cards.each_ref().map(|c| c.vcf.ticks()),
                &cards.each_ref().map(|c| c.vcf.controls),
                &cards.each_ref().map(|c| &c.vcf.vca),
            );
        }
        out
    }
}

/// One voice's filter and VCA: their parts, controls and input. [`FilterBank`] solves them.
#[derive(Debug, Clone)]
pub(crate) struct Vcf {
    circuit: Circuit,
    poles: [Pole; 4],
    vca: Vca,
    /// The filter's input over the ticks of a step, of which there are one or two.
    pub input: [Excitation; 2],
    /// The next step starts at its own controls instead of gliding there.
    fresh: bool,
    /// Per-voice component spread of the four cutoffs.
    tolerance: [f64; 4],
    /// Filter ticks per second.
    tick_rate: f64,
    /// The CVs that `controls` was computed from.
    cv: Option<Cv>,
    controls: Controls,
    /// The noise at the end of the last tick.
    noise: f64,
}

/// Everything that sets the filter's controls.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct Cv {
    /// Cutoff in octaves above [`FILTER_BASE_HZ`].
    pub cutoff_oct: f64,
    /// Per-pole offsets, `0..=1`.
    pub poles: [f64; 4],
    /// Resonance, `0..=1`.
    pub resonance: f64,
    /// Latch `0x43`: bits 0..=3 make a pole a low-pass, bit 4 taps the output behind pole 2.
    pub switches: u8,
}

impl Vcf {
    pub(crate) fn new_seeded(filter_seed: u64, vca_seed: u64, host_sample_rate_hz: f64) -> Self {
        let mut state = filter_seed ^ 0x5850_4F4C_4556_4346;
        let mut tolerance = [1.0; 4];
        let mut offset = [0.0; 4];
        for p in 0..4 {
            tolerance[p] = 1.0 + 0.0055 * next_unit(&mut state);
            // Alternating-bias discrete BJT mismatch (0.015..0.038) for warm even-order color
            let sign = if p % 2 == 0 { 1.0 } else { -1.0 };
            offset[p] = sign * (0.022 + 0.014 * next_unit(&mut state));
        }
        let circuit = Circuit {
            // The factory presets play melodies on the whistling filter, so its own level must
            // not drive the cells far enough to pull the pitch down.
            headroom: 2.0,
            offset,
            input_ceiling: 2.4,
            feedback_ceiling: 0.35,
            output_ceiling: 2.1,
            pitch_hold: PITCH_HOLD,
            ..Circuit::default()
        };
        Self {
            circuit,
            poles: [Pole::Low; 4],
            vca: seeded_vca(vca_seed),
            input: Default::default(),
            fresh: true,
            tolerance,
            tick_rate: 2.0 * host_sample_rate_hz,
            cv: None,
            controls: Controls::default(),
            noise: 0.0,
        }
    }

    pub(crate) fn set_tick_rate(&mut self, hz: f64) {
        self.tick_rate = hz;
        self.cv = None;
        self.fresh = true;
    }

    /// A voice waking from idle must not replay its last note, nor glide to its new settings.
    /// The capacitors keep their charge.
    pub(crate) fn wake(&mut self) {
        self.fresh = true;
        self.vca.jump_to(0.0);
    }

    /// The input of a step of `TICKS` ticks.
    #[inline]
    fn ticks<const TICKS: usize>(&self) -> &[Excitation; TICKS] {
        self.input.first_chunk().expect("one or two ticks")
    }

    /// The same, to draw on.
    #[inline]
    pub(crate) fn ticks_mut<const TICKS: usize>(&mut self) -> &mut [Excitation; TICKS] {
        self.input.first_chunk_mut().expect("one or two ticks")
    }

    /// Sets where the controls arrive at the end of this step.
    #[inline]
    #[allow(clippy::float_cmp)] // only a CV that is exactly the same needs no work
    pub(crate) fn set_cv(&mut self, cv: Cv) {
        if self.cv == Some(cv) {
            return;
        }
        let same_poles = self
            .cv
            .is_some_and(|old| old.cutoff_oct == cv.cutoff_oct && old.poles == cv.poles);
        if !same_poles {
            let mut shared = (f64::NAN, 0.0);
            for p in 0..4 {
                if cv.poles[p] != shared.0 {
                    let oct = (cv.cutoff_oct + cv.poles[p] * POLE_OCT).clamp(0.0, TOP_OCT);
                    let hz = FILTER_BASE_HZ * fast_exp2(oct).max(1.8);
                    shared = (cv.poles[p], per_tick(hz, self.tick_rate));
                }
                self.controls.pole[p] = shared.1 * self.tolerance[p];
            }
        }
        let poles = std::array::from_fn(|p| {
            if cv.switches >> p & 1 == 1 {
                Pole::Low
            } else {
                Pole::High
            }
        });
        self.poles = poles;
        // The 2-pole switch only moves the output behind pole 2; the resonance runs round all four
        // poles in both modes (manual, 3-6).
        self.controls.mix = Mix::behind(if cv.switches & 0x10 == 0 { 4 } else { 2 });
        // Four equal poles start to whistle at about 0.81.
        let resonance = RESO_LOOP_GAIN * cv.resonance * cv.resonance * cv.resonance;
        let mut low = (0..4).filter(|p| poles[*p] == Pole::Low);
        self.controls.resonance = if let (Some(low), None) = (low.next(), low.next()) {
            let pole = self.controls.pole;
            let fastest = pole.into_iter().fold(0.0, f64::max);
            resonance.min(RUNAWAY.mul_add(fastest / pole[low], 1.0))
        } else {
            resonance
        };
        // Poles that are all alike have negative feedback, mixtures have positive.
        let alike = poles.iter().all(|p| *p == poles[0]);
        self.controls.gain = if alike {
            RESO_MAKEUP.mul_add(resonance, 1.0)
        } else {
            1.0
        };
        self.cv = Some(cv);
    }

    /// Completes the input with thermal noise, from a `±1` value per tick, and sets where the VCA's gain
    /// arrives at the end of this step.
    #[inline]
    pub(crate) fn finish_input<const TICKS: usize>(&mut self, noise: [f64; TICKS], vca_gain: f64) {
        for (tick, noise) in self.input.iter_mut().zip(noise) {
            let noise = THERMAL_NOISE * noise;
            tick.add_line(self.noise, noise);
            self.noise = noise;
        }
        self.vca.ramp_to(vca_gain);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use exco::{Edge, Effort, Voice};

    const SR: f64 = 44_100.0;

    fn cv(cutoff_oct: f64, poles: [f64; 4], switches: u8, resonance: f64) -> Cv {
        Cv {
            cutoff_oct,
            poles,
            resonance,
            switches,
        }
    }

    /// One card in the bank, with its neighbours asleep.
    struct Lone {
        cards: [AnalogVoice; NUM_VOICES],
        bank: FilterBank,
    }

    impl Lone {
        const CARD: usize = 5;

        fn new() -> Self {
            let cards = std::array::from_fn(|v| AnalogVoice::new(v, SR));
            Self {
                bank: FilterBank::new(&cards),
                cards,
            }
        }

        fn vcf(&mut self) -> &mut Vcf {
            &mut self.cards[Self::CARD].vcf
        }

        fn process(&mut self, vca_gain: f64) -> [f64; 2] {
            self.vcf().finish_input([0.0; 2], vca_gain);
            self.bank.slow.process(&mut self.cards, 1 << Self::CARD)[Self::CARD]
        }

        fn effort(&self) -> Effort {
            self.bank.slow.quartets[Self::CARD / LANES].effort(Self::CARD % LANES)
        }
    }

    /// Filter alone (the VCA wide open would colour it): `n` host samples at the 2x rate for the
    /// input `x(sample at the 2x rate)`, joined by lines.
    fn filter_only(cv_: Cv, seed: u64, n: usize, x: impl Fn(usize) -> f64) -> Vec<f64> {
        let mut vcf = Vcf::new_seeded(seed, 0, SR);
        vcf.set_cv(cv_);
        let c = vcf.controls;
        let mut voice = Voice::new(vcf.circuit, vcf.poles);
        let mut input = [Excitation::default()];
        (0..2 * n)
            .map(|i| {
                input[0].clear();
                input[0].add_line(x(i), x(i + 1));
                let [y] = voice.process(&input, &c, &());
                y
            })
            .collect()
    }

    /// Pitch (Hz) and level of the whistle after a kick.
    fn whistle(cv_: Cv) -> (f64, f64, Vec<f64>) {
        let y = filter_only(cv_, 42, 88_200, |i| f64::from(u8::from(i == 1)));
        let tail = y[88_200..].to_vec();
        let crossings: Vec<f64> = tail
            .windows(2)
            .enumerate()
            .filter(|(_, w)| w[0] <= 0.0 && w[1] > 0.0)
            .map(|(i, w)| i as f64 - w[0] / (w[1] - w[0]))
            .collect();
        let hz = 2.0 * SR * (crossings.len().max(2) - 1) as f64
            / (crossings.last().unwrap_or(&f64::MAX) - crossings.first().unwrap_or(&0.0));
        let rms = (tail.iter().map(|v| v * v).sum::<f64>() / tail.len() as f64).sqrt();
        (hz, rms, tail)
    }

    fn dft_mag(samples: &[f64], freq_hz: f64, sr: f64) -> f64 {
        let w = std::f64::consts::TAU * freq_hz / sr;
        let (re, im) = samples
            .iter()
            .enumerate()
            .fold((0.0, 0.0), |(re, im), (i, x)| {
                let (s, c) = (w * i as f64).sin_cos();
                (re + x * c, im - x * s)
            });
        2.0 * re.hypot(im) / samples.len() as f64
    }

    /// Manual, 3-6: the 2-pole switch only moves the output tap; the resonance still runs round
    /// all four poles, so the filter whistles at the same pitch in both modes.
    #[test]
    fn two_pole_mode_keeps_the_four_pole_resonance() {
        let whistle_hz = |mode: u8| {
            let (hz, rms, _) = whistle(cv(6.0, [0.0, 0.0, 0.15, 0.15], mode, 1.0));
            assert!(rms > 0.05, "mode {mode:#04x} does not whistle: {rms:.4}");
            hz
        };
        let (four, two) = (whistle_hz(0x0F), whistle_hz(0x1F));
        assert!(
            (four - two).abs() < 0.01,
            "4-pole {four} Hz, 2-pole {two} Hz"
        );
    }

    #[test]
    fn the_filter_self_oscillates_cleanly_in_4pole_lp_hp_bp_and_2pole_modes() {
        // Just above the onset: a louder whistle drives the cells and goes flat, which the
        // filter calibration at full resonance trims out.
        let base_oct = 6.0;
        let expected_hz = FILTER_BASE_HZ * 2.0_f64.powf(base_oct);
        // Modes: 4-pole LP (0x0F), 4-pole HP (0x00), 4-pole BP (0x03 = LP LP HP HP),
        // 3-LP+1-HP (0x07), 2-pole tap on LP LP HP HP (0x13), HP (0x10) and LP HP HP HP (0x11).
        for (l43, label, check_pitch) in [
            (0x0Fu8, "4P-LP", true),
            (0x00u8, "4P-HP", true),
            (0x03u8, "4P-BP", true),
            (0x07u8, "4P-3L1H", false),
            (0x13u8, "2P-LP", true),
            (0x10u8, "2P-HP", true),
            (0x11u8, "2P-1L3H", false),
        ] {
            let (hz, rms, _) = whistle(cv(base_oct, [0.0; 4], l43, 0.86));
            println!(
                "[VCF-OSC] {label:8} RMS={rms:.4} freq={hz:.1} Hz (expected {expected_hz:.1} Hz)"
            );
            assert!(
                rms > 0.14 && rms < 1.6,
                "{label} self-oscillation RMS out of range: {rms:.4}"
            );
            if check_pitch {
                let ratio = hz / expected_hz;
                assert!(
                    (0.80..=1.15).contains(&ratio),
                    "{label} drifted: {hz:.1} Hz, not {expected_hz:.1} Hz"
                );
            }
        }
    }

    #[test]
    fn the_filter_remains_stable_with_staggered_poles_and_hot_drive() {
        for l43 in 0..32 {
            let wave =
                |i: usize| 2.0 * (std::f64::consts::TAU * 220.0 * i as f64 / (2.0 * SR)).sin();
            let y = filter_only(cv(4.5, [0.0, 0.333, 0.667, 1.0], l43, 1.0), 99, 4_000, wave);
            // the output stage clips at 2.1; band-limiting its corners may overshoot by a tenth
            assert!(
                y.iter().all(|y| y.abs() < 2.1 * 1.1),
                "staggered mode 0x{l43:02X} is unstable"
            );
        }
    }

    /// The factory presets play melodies on the self-oscillating filter, and the manual calls it
    /// a sine: full resonance must neither pull it far off pitch nor distort it.
    #[test]
    fn full_resonance_whistle_stays_in_tune_and_close_to_a_sine() {
        let (hz, _, y) = whistle(cv(6.6, [0.0; 4], 0x0F, 1.0));
        let sag = 12.0 * (hz / (FILTER_BASE_HZ * 6.6_f64.exp2())).log2();
        assert!(
            sag > -3.5,
            "whistle sags {sag:.2} semitones at full resonance"
        );
        let h3 = dft_mag(&y, 3.0 * hz, 2.0 * SR) / dft_mag(&y, hz, 2.0 * SR);
        assert!(h3 < 0.08, "third harmonic {:.1} dB", 20.0 * h3.log10());
    }

    #[test]
    fn vcf_and_vca_generate_warm_analog_2nd_and_3rd_harmonics_under_drive() {
        // 10 cycles in 2048 host samples: no DFT leakage
        const N: usize = 2048;
        let w = std::f64::consts::TAU * 10.0 / (2 * N) as f64;
        let run_chain = |amp: f64| {
            let mut card = Lone::new();
            // Open filter (fc ~ 4 kHz) so 2nd & 3rd harmonics pass cleanly
            card.vcf().set_cv(cv(9.0, [0.0; 4], 0x0F, 0.15));
            let mut out = vec![];
            for n in 0..N + N / 2 {
                for (k, x) in card.vcf().input.iter_mut().enumerate() {
                    let i = (2 * n + k) as f64;
                    x.clear();
                    x.add_line(amp * (w * i).sin(), amp * (w * (i + 1.0)).sin());
                }
                let [a, b] = card.process(1.0);
                out.extend([a, b]);
            }
            let y = &out[N..];
            [1.0, 2.0, 3.0].map(|h| dft_mag(y, h * 10.0, (2 * N) as f64))
        };
        let [h1, h2, h3] = run_chain(0.25);
        let thd = h2.hypot(h3) / h1;
        assert!(
            thd < 0.025,
            "soft drive should stay clean, got THD={thd:.4}"
        );
        let [h1, h2, h3] = run_chain(1.50);
        let thd = h2.hypot(h3) / h1;
        assert!(
            thd > 0.05,
            "hot drive should saturate warmly, got THD={thd:.4}"
        );
        assert!(
            h2 / h1 > 0.002 && h3 / h1 > 0.03,
            "expected both 2nd (BJT mismatch) & 3rd (OTA tanh) harmonics: H2/H1={:.4}, H3/H1={:.4}",
            h2 / h1,
            h3 / h1
        );
    }

    /// One low-pass and three high-pass poles at full resonance: they must still whistle, wherever
    /// the low-pass sits, without many more solver steps than other modes need with their poles at
    /// the top.
    #[test]
    fn a_single_low_pass_whistles_at_a_bounded_cost() {
        for low in 0..4 {
            for poles in [[0.0; 4], [0.2, 0.0, 0.1, 0.1], [0.0, 0.2, 0.1, 0.1]] {
                let (_, rms, _) = whistle(cv(6.0, poles, 1 << low, 1.0));
                assert!(
                    rms > 0.05,
                    "low-pass at pole {low}, poles {poles:?}: {rms:.4}"
                );
            }
            let mut card = Lone::new();
            card.vcf().set_cv(cv(TOP_OCT, [0.0; 4], 1 << low, 1.0));
            card.vcf().input[0].add_line(0.0, 1.0);
            for _ in 0..2_000 {
                card.process(1.0);
                card.vcf().input.iter_mut().for_each(Excitation::clear);
            }
            let effort = card.effort();
            assert!(
                effort.steps <= 3 * 4_000,
                "low-pass at pole {low}: {effort:?}"
            );
        }
    }

    /// Cutoff, resonance and level all jump by their full range between host samples, with edges
    /// in the input. That must neither click beyond the rails nor cost more than a few steps.
    #[test]
    fn full_scale_modulation_at_the_host_rate_is_harmless() {
        for l43 in 0..32 {
            let mut card = Lone::new();
            for n in 0..2_000 {
                let odd = n % 2 == 1;
                card.vcf().set_cv(cv(
                    if odd { 10.0 } else { 0.0 },
                    [0.0, 0.3, 0.0, 0.3],
                    l43,
                    f64::from(u8::from(odd)),
                ));
                for x in &mut card.vcf().input {
                    x.clear();
                    x.add_line(-1.0, 1.0);
                    x.add_edge(Edge {
                        t: 0.61,
                        jump: -2.0,
                        bend: 0.0,
                    });
                }
                let [a, b] = card.process(f64::from(u8::from(odd)));
                assert!(
                    a.abs() < 2.0 && b.abs() < 2.0,
                    "mode 0x{l43:02X}, sample {n}: {a}, {b}"
                );
            }
            let effort = card.effort();
            assert_eq!(effort.guarded, 0);
            assert!(effort.steps < 16 * 4_000, "mode 0x{l43:02X}: {effort:?}");
        }
    }
}

//! Sunbox Discrete Analog Voice Card (`× 8` voices) with CB-SPMP VCOs.
//!
//! Hardware interface driven exclusively by the running PIC17C44 firmware:
//! - 32-channel 13-bit S&H CV Multiplexer (`0x8040 + v*8 + 0`, strobed via `0x43<5>`).
//! - 10-byte Digital Control Latches (`0x8040 + v*8 + 1..5`, Bank1 `0x42..=0x4B` per voice).
//! - VCO 1 & VCO 2 rendered by `cb-spmp` ([`crate::vco`]): exact Legendre moments of each
//!   waveform, mixed per voice and filtered by one 32-tick kernel at 2× host rate.
//! - 4-Pole Morphable X-Pole Analog VCF (per-pole LP/HP switch + per-pole cutoff offset).
//! - 2 Analog RC Envelopes (Env 1 -> Filter/Routing, Env 2 -> VCA/Routing).
//! - 4 Analog Routing Elements: `(Src1 + Src2) * Mod * RnAMT -> Dest`.
//! - Analog VCA & Stereo Pan (driven by Global CV Mux `0x8002` ch `0..7`).

use std::sync::OnceLock;

use crate::vco::{SILENT_PAIR, SpmpKernel, SpmpVco};

/// Number of analog voices.
pub const NUM_VOICES: usize = 8;

/// Static 256-entry equal-power stereo pan LUT `(cos(pan * pi/2), sin(pan * pi/2))`.
static PAN_LUT: OnceLock<[(f64, f64); 256]> = OnceLock::new();

#[inline(always)]
fn pan_lut() -> &'static [(f64, f64); 256] {
    PAN_LUT.get_or_init(|| {
        let mut t = [(0.0f64, 0.0f64); 256];
        for (i, slot) in t.iter_mut().enumerate() {
            let angle = (i as f64) * (std::f64::consts::FRAC_PI_2 / 255.0);
            *slot = (angle.cos(), angle.sin());
        }
        t
    })
}

/// 32-channel CV Multiplexer channel indices (verified from `0x2526` / `0x0EA6`).
pub mod cv {
    pub const VC1PI: usize = 0x00;
    pub const VC2PI: usize = 0x01;
    pub const RC1PI: usize = 0x02;
    pub const RC2PI: usize = 0x03;
    pub const VC1PW: usize = 0x04;
    pub const VC2PW: usize = 0x05;
    pub const VC1LV: usize = 0x06;
    pub const VC2LV: usize = 0x07;
    pub const NOILV: usize = 0x08;
    pub const RC1LV: usize = 0x09;
    pub const RC2LV: usize = 0x0A;
    pub const E1ATT: usize = 0x0B;
    pub const E1DEC: usize = 0x0C;
    pub const E1SUS: usize = 0x0D;
    pub const E1REL: usize = 0x0E;
    pub const E2ATT: usize = 0x0F;
    pub const E2DEC: usize = 0x10;
    pub const E2SUS: usize = 0x11;
    pub const E2REL: usize = 0x12;
    pub const CUTOF: usize = 0x13;
    pub const POLE1: usize = 0x14;
    pub const POLE2: usize = 0x15;
    pub const POLE3: usize = 0x16;
    pub const POLE4: usize = 0x17;
    pub const FEAMT: usize = 0x18;
    pub const RESON: usize = 0x19;
    pub const VEAMT: usize = 0x1A;
    pub const R1AMT: usize = 0x1B;
    pub const R2AMT: usize = 0x1C;
    pub const R3AMT: usize = 0x1D;
    pub const R4AMT: usize = 0x1F;
    pub const KYTRC: usize = 0x1E;
}

/// Sunbox reference VCO frequency at `oct = 1 (16')`, MIDI note 36 (C2 -> C1 = `32.7032 Hz`),
/// verified against `0x2000..=0x200F` (`0xEEE0`, `0x7770`, `0x3BB8`) and RCO table `0x2026`.
const VCO_REF_HZ: f64 = 32.703_195_662_574_83;
/// Nominal 13-bit DAC value for `oct = 1 (16')` (`0x0F36 >> 3 = 486.75`).
const VCO_REF_RANGE_DAC13: f64 = 486.75;
/// 13-bit DAC steps per octave in exponential pitch CV (`48 coarse × 32`).
const VCO_EXPO_STEPS_PER_OCT: f64 = 1_536.0;

/// 6-section elliptic polyphase half-band IIR decimator (`2× -> 1×`, 3 + 3 first-order
/// all-pass sections, 6 FMAs per host sample, `0.000000 dB` passband ripple to `0.425 * fs`
/// (~18.74 kHz @ 44.1 kHz, ~20.4 kHz @ 48 kHz), `-92.5 dB` stopband attenuation).
#[derive(Debug, Clone, Default)]
struct PolyphaseHalfBandDecimator {
    x0: [f64; 3],
    y0: [f64; 3],
    x1: [f64; 3],
    y1: [f64; 3],
}

impl PolyphaseHalfBandDecimator {
    // Exact Ansari/Renfors-Saramäki elliptic half-band coefficients (transition = 0.075):
    // H(z) = 0.5 * (A0(z^2) + z^-1 * A1(z^2))
    const A0: [f64; 3] = [
        0.047_267_509_684_948_0,
        0.347_345_969_757_530_7,
        0.717_454_447_932_492_1,
    ];
    const A1: [f64; 3] = [
        0.174_345_022_681_705_3,
        0.533_874_410_531_109_2,
        0.901_404_443_585_987_3,
    ];

    /// Decimates one consecutive 2× pair `(older = x[2n], newer = x[2n+1])` to one 1× sample.
    #[inline(always)]
    fn decimate(&mut self, older: f64, newer: f64) -> f64 {
        // Branch A0 sees newer sample x[2n+1]; Branch A1 (z^-1) sees older sample x[2n].
        let mut v0 = newer;
        for i in 0..3 {
            let y = Self::A0[i].mul_add(v0 - self.y0[i], self.x0[i]);
            self.x0[i] = v0;
            self.y0[i] = y;
            v0 = y;
        }
        let mut v1 = older;
        for i in 0..3 {
            let y = Self::A1[i].mul_add(v1 - self.y1[i], self.x1[i]);
            self.x1[i] = v1;
            self.y1[i] = y;
            v1 = y;
        }
        0.5 * (v0 + v1)
    }
}

/// High-accuracy zero-`libm` `tanh(x)`: division-free Chebyshev degree-11 for `|x| <= 0.65`
/// (`< 3.5e-9`, covers ~90% of OTA cell voltages with zero divisions), and branchless
/// Padé `[5/4]` + angle doubling above (`< 9e-6` everywhere, strictly monotonic).
#[inline(always)]
pub(crate) fn fast_tanh_hi(x: f64) -> f64 {
    const P0: f64 = 9.999_999_938_484_44e-1;
    const P1: f64 = -3.333_322_825_276_861e-1;
    const P2: f64 = 1.333_039_599_723_321_6e-1;
    const P3: f64 = -5.366_401_975_872_648e-2;
    const P4: f64 = 2.041_179_989_876_155_3e-2;
    const P5: f64 = -5.465_067_507_765_295e-3;

    if x.abs() <= 0.65 {
        let s = x * x;
        x * s.mul_add(
            s.mul_add(s.mul_add(s.mul_add(s.mul_add(P5, P4), P3), P2), P1),
            P0,
        )
    } else {
        let u = 0.5 * x.clamp(-9.0, 9.0);
        let u2 = u * u;
        let num = u * u2.mul_add(u2 + 105.0, 945.0);
        let den = u2.mul_add(u2.mul_add(15.0, 420.0), 945.0);
        (2.0 * num * den) / den.mul_add(den, num * num)
    }
}

/// 4-lane `fast_tanh_hi` for the 4 OTA-C filter cells: takes a single zero-division
/// SIMD-vectorizable Chebyshev path whenever all 4 differential voltages are inside `[-0.65, 0.65]`.
#[inline(always)]
fn fast_tanh_4(x: [f64; 4]) -> [f64; 4] {
    const P0: f64 = 9.999_999_938_484_44e-1;
    const P1: f64 = -3.333_322_825_276_861e-1;
    const P2: f64 = 1.333_039_599_723_321_6e-1;
    const P3: f64 = -5.366_401_975_872_648e-2;
    const P4: f64 = 2.041_179_989_876_155_3e-2;
    const P5: f64 = -5.465_067_507_765_295e-3;

    let max_ax = x[0].abs().max(x[1].abs()).max(x[2].abs()).max(x[3].abs());
    if max_ax <= 0.65 {
        let mut out = [0.0; 4];
        for i in 0..4 {
            let xi = x[i];
            let s = xi * xi;
            out[i] = xi
                * s.mul_add(
                    s.mul_add(s.mul_add(s.mul_add(s.mul_add(P5, P4), P3), P2), P1),
                    P0,
                );
        }
        out
    } else {
        [
            fast_tanh_hi(x[0]),
            fast_tanh_hi(x[1]),
            fast_tanh_hi(x[2]),
            fast_tanh_hi(x[3]),
        ]
    }
}

/// Zero-`libm`, overflow-safe first antiderivative of `tanh(x)`: `F1(x) = ln(cosh(x))`
/// (`< 6.5e-11` accuracy across `(-∞, +∞)`).
#[inline(always)]
pub(crate) fn fast_ln_cosh(x: f64) -> f64 {
    const S0: f64 = 4.999_999_998_105_998e-1;
    const S1: f64 = -8.333_329_538_786_61e-2;
    const S2: f64 = 2.222_098_130_102_535e-2;
    const S3: f64 = -6.731_045_533_241_395e-3;
    const S4: f64 = 2.103_723_500_043_273_3e-3;
    const S5: f64 = -5.167_854_115_282_626e-4;

    const C0: f64 = 9.999_999_999_124_185e-1;
    const C1: f64 = -4.999_999_628_013_585e-1;
    const C2: f64 = 3.333_307_189_530_299e-1;
    const C3: f64 = -2.499_292_930_694_683e-1;
    const C4: f64 = 1.990_474_883_623_737_4e-1;
    const C5: f64 = -1.595_339_250_214_178_3e-1;
    const C6: f64 = 1.119_035_091_392_478_2e-1;
    const C7: f64 = -4.724_066_893_670_836e-2;

    let ax = x.abs();
    if ax < 0.6 {
        let s = ax * ax;
        s * s.mul_add(
            s.mul_add(s.mul_add(s.mul_add(s.mul_add(S5, S4), S3), S2), S1),
            S0,
        )
    } else if ax >= 18.0 {
        ax - std::f64::consts::LN_2
    } else {
        // u = exp(-2 * ax) = 2^(-2 * ax * LOG2_E)
        let u = fast_exp2(-2.0 * std::f64::consts::LOG2_E * ax);
        let lp = u * u.mul_add(
            u.mul_add(
                u.mul_add(
                    u.mul_add(u.mul_add(u.mul_add(u.mul_add(C7, C6), C5), C4), C3),
                    C2,
                ),
                C1,
            ),
            C0,
        );
        ax + lp - std::f64::consts::LN_2
    }
}

/// First-order Antiderivative Anti-Aliasing (ADAA1) saturator for `tanh(x)`.
/// Strictly bounded in `(-1, 1)` by the Mean Value Theorem, zero-`libm`, alias-suppressed.
#[derive(Debug, Clone, Copy, Default)]
pub(crate) struct TanhAdaa {
    prev_x: f64,
    prev_f1: f64,
}

impl TanhAdaa {
    #[inline(always)]
    pub(crate) fn step(&mut self, x: f64) -> f64 {
        let f1 = fast_ln_cosh(x);
        let dx = x - self.prev_x;
        // Below this step the midpoint is exact to 1e-7, and the quotient would only amplify
        // the approximation error of `fast_ln_cosh`.
        let y = if dx.abs() > 1e-3 {
            (f1 - self.prev_f1) / dx
        } else {
            fast_tanh_hi(0.5 * (x + self.prev_x))
        };
        self.prev_x = x;
        self.prev_f1 = f1;
        y
    }
}

/// Fast `2^x` using IEEE-754 exponent scaling + degree-6 Chebyshev polynomial on `[-0.5, 0.5]`
/// (relative error `< 3e-9`, zero `libm::powf` calls on the audio hot path). [`TanhAdaa`]
/// divides differences of this function by small steps, so it must not jump between octaves.
#[inline(always)]
fn fast_exp2(x: f64) -> f64 {
    let x = x.clamp(-64.0, 64.0);
    let nearest = (x + 0.5).floor();
    #[allow(clippy::cast_possible_truncation)]
    let k = nearest as i64;
    let f = x - nearest;
    let poly = 1.546_144_469_856_913e-4_f64
        .mul_add(f, 1.340_042_817_761_583_8e-3)
        .mul_add(f, 9.618_056_678_524_637e-3)
        .mul_add(f, 5.550_327_226_670_302e-2)
        .mul_add(f, 2.402_265_092_228_875_7e-1)
        .mul_add(f, 6.931_472_067_028_326e-1)
        .mul_add(f, 1.0);
    let pow2_k = f64::from_bits(((k + 1023) as u64) << 52);
    pow2_k * poly
}

/// Fast rational `tan(x)` for `x ∈ [0, 1.42]` (cutoff `0..0.45 * fs`), accurate to `< 2e-5`.
#[inline(always)]
fn fast_tan(x: f64) -> f64 {
    let x2 = x * x;
    x * (135_135.0 - x2 * (17_325.0 - 378.0 * x2))
        / (135_135.0 - x2 * (62_370.0 - x2 * (3_150.0 - 28.0 * x2)))
}

/// Fast `1 - exp(-dt / tau)` using Padé `[2/2]` on `u = dt / tau` (accurate for all audio rates).
#[inline(always)]
fn fast_one_minus_exp_neg(u: f64) -> f64 {
    if u >= 12.0 {
        return 1.0;
    }
    let u2 = u * u;
    let num = 12.0 * u - 6.0 * u2;
    let den = 12.0 + 6.0 * u + u2;
    (num / den).clamp(0.0, 1.0)
}

/// Filter pole frequency (Hz) with every cutoff CV at 0. Trimmed as JoMoX tunes the filter: with
/// the firmware's "Filter Calib" patch (`0x2D80`, cutoff and poles at `0x80`) and note 72 held,
/// the self-oscillating filter whistles one octave above VCO 1.
const FILTER_BASE_HZ: f64 = 7.7834;
/// Range of the cutoff CV (octaves).
const CUTOFF_OCT: f64 = 10.0;
/// Filter sweep (octaves) of Envelope 1 at full amount. Nothing in the firmware states it; the
/// envelope is taken to drive the cutoff node over the same range as the cutoff CV. A narrower
/// sweep leaves many factory basses that start from cutoff 0 below their own fundamental. The
/// amount follows a square law: "Snarussel" (amount 122) recorded from the hardware starts about
/// as bright as a sweep of 2.4 octaves, half of what a straight line gives.
const FILTER_ENV_OCT: f64 = 10.0;
/// Resonance loop gain at full CV. Factory presets whose only sound source is the whistling filter
/// ("Voltage 01/02", with pole 1 far above the others) need about 7; four equal poles need 4. The
/// cubic taper keeps the onset near the top of the range, as the manual describes.
const RESO_LOOP_GAIN: f64 = 7.5;
/// VCO pitch sweep (octaves) of a full-scale routing source at full amount. The firmware's
/// envelope tuning needs more than 2.6 (`0x06ED`: from C4 to a period below `0x0A00`).
const VCO_FM_OCT: f64 = 3.0;
/// Level of the routing sources that swing both ways (oscillators, noise, LFOs) against the
/// envelopes and key voltages, which run from 0 to 1: every source spans the same range.
const BIPOLAR: f64 = 0.5;
/// What a full-scale routing source does at full amount: pulse width, resonance and filter input
/// (in their own units) and VCA gain. Estimates; cutoff moves over [`CUTOFF_OCT`]. The VCA depth
/// is fitted to a recording of "Snarussel", which shows no trace of its full-amount routings.
const ROUTING_PW: f64 = 0.9;
/// Chosen by ear: twice this buries the sample of "WhaleWatch" under whistling bursts, half of it
/// leaves the routing barely audible in about half the factory presets that use one.
const ROUTING_RESO: f64 = 0.55;
const ROUTING_VCF_IN: f64 = 0.84;
const ROUTING_VCA: f64 = 0.045;

/// Gain of a routing element at amount `amt` (0..=1). Of the 630-odd routings in the factory
/// presets none uses an amount below 28 of 255, so the element is shut there. The square law above
/// is an estimate: a straight line would give string presets (amount 98) vibratos of an octave.
#[inline(always)]
fn routing_gain(amt: f64) -> f64 {
    const SHUT: f64 = 28.0 / 255.0;
    let x = ((amt - SHUT) * (1.0 / (1.0 - SHUT))).max(0.0);
    x * x
}

/// Envelope time constants (seconds) at CV 0. The firmware trims every unit until attack `0xA0`
/// and decay or release `0x80` take 1 s each (`0x05CE..0x0736`), which fixes both values; the
/// four-decade span of [`env_cv_to_coeff`] is an estimate.
const ENV_ATTACK_TAU0: f64 = 1.46e-3;
const ENV_FALL_TAU0: f64 = 3.70e-3;

/// Maps 13-bit CV (`0..=8191`, nominal 8-bit `0..=255 * 32`) to the per-sample RC coefficient of
/// a stage whose time constant at CV 0 is `tau0`.
#[inline]
fn env_cv_to_coeff(cv13: u16, tau0: f64, dt: f64) -> f64 {
    let x = (f64::from(cv13) * (1.0 / 8160.0)).clamp(0.0, 1.0);
    fast_one_minus_exp_neg(dt / (tau0 * fast_exp2(13.287_712_38 * x)))
}

/// Analog RC ADSR Envelope Generator (Env 1 / Env 2 per voice) with precomputed RC coeffs.
#[derive(Debug, Clone)]
struct AnalogEnvelope {
    stage: EnvStage,
    level: f64,
    a_att: f64,
    a_dec: f64,
    a_rel: f64,
    a_sus: f64,
    sus_level: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum EnvStage {
    Idle,
    Attack,
    Decay,
    Sustain,
    Release,
}

impl Default for AnalogEnvelope {
    fn default() -> Self {
        let dt = 1.0 / 44_100.0;
        Self {
            stage: EnvStage::Idle,
            level: 0.0,
            a_att: env_cv_to_coeff(0, ENV_ATTACK_TAU0, dt),
            a_dec: env_cv_to_coeff(0, ENV_FALL_TAU0, dt),
            a_rel: env_cv_to_coeff(0, ENV_FALL_TAU0, dt),
            a_sus: fast_one_minus_exp_neg(dt * 333.333_333),
            sus_level: 0.0,
        }
    }
}

impl AnalogEnvelope {
    fn refresh_all(&mut self, att: u16, dec: u16, sus: u16, rel: u16, dt: f64) {
        self.a_att = env_cv_to_coeff(att, ENV_ATTACK_TAU0, dt);
        self.a_dec = env_cv_to_coeff(dec, ENV_FALL_TAU0, dt);
        self.a_rel = env_cv_to_coeff(rel, ENV_FALL_TAU0, dt);
        self.a_sus = fast_one_minus_exp_neg(dt * 333.333_333);
        self.sus_level = (f64::from(sus) * (1.0 / 8160.0)).clamp(0.0, 1.0);
    }

    #[inline(always)]
    fn step(&mut self, gate: bool, gate_rose: bool) -> f64 {
        if gate && gate_rose {
            self.stage = EnvStage::Attack;
        } else if !gate && self.stage != EnvStage::Idle {
            self.stage = EnvStage::Release;
        }

        match self.stage {
            EnvStage::Idle => {
                self.level = 0.0;
            }
            EnvStage::Attack => {
                // Charge toward 1.15 V overshoot (authentic analog comparator snap at 1.0).
                self.level += self.a_att * (1.15 - self.level);
                if self.level >= 1.0 {
                    self.level = 1.0;
                    self.stage = EnvStage::Decay;
                }
            }
            EnvStage::Decay => {
                self.level += self.a_dec * (self.sus_level - self.level);
                if (self.level - self.sus_level).abs() < 1e-4 {
                    self.level = self.sus_level;
                    self.stage = EnvStage::Sustain;
                }
            }
            EnvStage::Sustain => {
                if self.level.to_bits() != self.sus_level.to_bits() {
                    self.level += self.a_sus * (self.sus_level - self.level);
                }
            }
            EnvStage::Release => {
                self.level -= self.a_rel * self.level;
                if self.level < 1e-5 {
                    self.level = 0.0;
                    self.stage = EnvStage::Idle;
                }
            }
        }
        self.level
    }
}

/// 4-Pole Morphable X-Pole Discrete Analog OTA-C VCF running natively at 2× host rate
/// (`88.2 kHz` @ 44.1 kHz, `96 kHz` @ 48 kHz).
///
/// Circuit topology:
/// - ADAA1 input summing-stage soft drive (`V_in = 2.4`) + `-105 dB` thermal noise seed so
///   self-oscillation ignites organically even with all oscillators muted.
/// - 4 independent nonlinear bipolar differential-pair OTA-C integrator cells:
///   `v_p = s_p + g_p * (tanh(u_p - v_p + eps_p) - tanh(eps_p))`, each with individual cutoff
///   offset (`POLE1..POLE4`), individual LP/HP switch (`0x43<0:3>`), per-voice deterministic
///   component tolerance (`±0.6%` cutoff spread), and subtle BJT emitter mismatch `eps_p`
///   producing warm analog 2nd + 3rd harmonics without any DC offset.
/// - Simultaneous Zero-Delay Feedback (ZDF) full-system O(4) Newton-Raphson solver closing
///   all 4 nonlinear OTA cells AND the saturating OTA resonance feedback VCA (`V_fb = 1.35`)
///   in exact trapezoidal time with zero feedback delay (typically 1–2 iterations per 2× step).
/// - 2-pole mode (`0x43<4>`) only moves the output tap behind pole 2; the resonance runs round
///   all four poles in both modes (manual, 3-6).
/// - Resonance feedback polarity & passband gain compensation for all 16 LP/HP combinations.
#[derive(Debug, Clone)]
struct XPoleFilter {
    /// TPT trapezoidal integrator states for poles 0..3.
    s: [f64; 4],
    /// Warm-start node voltages for simultaneous ZDF Newton-Raphson (`u` + `v[0..4]`).
    u_warm: f64,
    v_warm: [f64; 4],
    /// ADAA1 input drive saturator (suppresses aliasing when hot oscillator mixes hit the VCF).
    in_adaa: TanhAdaa,
    /// Per-voice deterministic analog pole cutoff spread (`~0.994..1.006`).
    pole_tol: [f64; 4],
    /// Per-stage BJT differential pair emitter-area mismatch (`|eps| <= 0.04`) & DC cancel `tanh(eps)`.
    eps: [f64; 4],
    tanh_eps: [f64; 4],
    /// Cached prewarped `g = tan(pi * fc / (2 * fs))` per pole for last `base_oct` / pole offsets.
    cached_g: [f64; 4],
    /// Cached resonance feedback parameters `(fb_sign, k, comp)` updated only when `g/reso/l43` change.
    last_reso: f64,
    last_l43_mode: u8,
    cached_r_curve: f64,
    cached_fb_sign: f64,
    cached_k: f64,
    cached_comp: f64,
    /// Last `base_oct` used to compute `cached_g` (`f64::NAN` = dirty).
    last_base_oct: f64,
    /// Last pole offsets used to compute `cached_g`.
    last_pole_f: [f64; 4],
}

impl XPoleFilter {
    /// OTA resonance feedback saturation compliance scale (`V_fb` in cell units):
    /// limits feedback VCA softly before the main filter cells slew heavily, preserving
    /// clean pure-sine self-oscillation pitch tracking while still saturating organically.
    const FB_SCALE: f64 = 0.35;
    const INV_FB_SCALE: f64 = 1.0 / Self::FB_SCALE;
    /// Input range of the filter cells. The factory presets play melodies on the whistling filter,
    /// so its own level must not drive the cells far enough to pull the pitch down.
    const CELL_HEADROOM: f64 = 2.0;
    /// ADAA1 input summing-stage headroom (`V_in` in cell units).
    const IN_DRIVE_SCALE: f64 = 2.4;
    const INV_IN_DRIVE_SCALE: f64 = 1.0 / Self::IN_DRIVE_SCALE;
    /// OTA output buffer compliance ceiling (`V_out` in cell units).
    const OUT_RAIL: f64 = 2.1;
    const INV_OUT_RAIL: f64 = 1.0 / Self::OUT_RAIL;

    fn new_seeded(seed: u64) -> Self {
        let mut st = seed ^ 0x5850_4F4C_4556_4346;
        let mut next_u = || -> f64 {
            st ^= st << 13;
            st ^= st >> 7;
            st ^= st << 17;
            // Uniform in [-1.0, +1.0]
            ((st >> 11) as f64) * (2.0 / ((1u64 << 53) as f64)) - 1.0
        };
        let mut pole_tol = [1.0; 4];
        let mut eps = [0.0; 4];
        let mut tanh_eps = [0.0; 4];
        for p in 0..4 {
            pole_tol[p] = 1.0 + 0.0055 * next_u();
            // Alternating-bias discrete BJT mismatch (0.015..0.038) for warm even-order color
            let sign = if (p & 1) == 0 { 1.0 } else { -1.0 };
            let e = sign * (0.022 + 0.014 * next_u());
            eps[p] = e;
            tanh_eps[p] = fast_tanh_hi(e);
        }
        Self {
            s: [0.0; 4],
            u_warm: 0.0,
            v_warm: [0.0; 4],
            in_adaa: TanhAdaa::default(),
            pole_tol,
            eps,
            tanh_eps,
            cached_g: [0.1; 4],
            last_reso: -1.0,
            last_l43_mode: 0xFF,
            cached_r_curve: 0.0,
            cached_fb_sign: -1.0,
            cached_k: 0.0,
            cached_comp: 1.0,
            last_base_oct: f64::NAN,
            last_pole_f: [0.0; 4],
        }
    }

    #[inline(always)]
    fn invalidate_poles(&mut self) {
        self.last_base_oct = f64::NAN;
    }

    /// Refreshes per-pole `g = tan(pi * fc / (2 * fs))` and resonance loop parameters once per
    /// host sample (skipped whenever cutoff, resonance, and LP/HP switches are unchanged).
    #[inline(always)]
    fn prepare_host_step(
        &mut self,
        base_oct: f64,
        pole_f: [f64; 4],
        l43: u8,
        reso: f64,
        pi_inv_fs_2x: f64,
        max_fc: f64,
    ) {
        let mut dirty = false;
        // The pole offsets are smoothed per sample, so compare the smoothed values themselves.
        if base_oct.to_bits() != self.last_base_oct.to_bits()
            || pole_f.map(f64::to_bits) != self.last_pole_f.map(f64::to_bits)
        {
            self.last_base_oct = base_oct;
            self.last_pole_f = pole_f;
            dirty = true;
            let fc0_base = (FILTER_BASE_HZ * fast_exp2((base_oct + pole_f[0] * 4.5).clamp(0.0, 11.35)))
                .clamp(14.0, max_fc);
            self.cached_g[0] = fast_tan((fc0_base * self.pole_tol[0]).min(max_fc) * pi_inv_fs_2x);
            for p in 1..4 {
                let fc_base = if pole_f[p].to_bits() == pole_f[0].to_bits() {
                    fc0_base
                } else {
                    (FILTER_BASE_HZ * fast_exp2((base_oct + pole_f[p] * 4.5).clamp(0.0, 11.35)))
                        .clamp(14.0, max_fc)
                };
                self.cached_g[p] = fast_tan((fc_base * self.pole_tol[p]).min(max_fc) * pi_inv_fs_2x);
            }
        }

        if reso.to_bits() != self.last_reso.to_bits() {
            self.last_reso = reso;
            dirty = true;
            // Four equal poles start to whistle at about 0.81.
            self.cached_r_curve = RESO_LOOP_GAIN * reso * reso * reso;
        }

        let l43_mode = l43 & 0x0F;
        if dirty || l43_mode != self.last_l43_mode {
            self.last_l43_mode = l43_mode;
            let g = self.cached_g;
            let lp0 = (l43_mode & 0x01) != 0;
            let lp1 = (l43_mode & 0x02) != 0;
            let lp2 = (l43_mode & 0x04) != 0;
            let lp3 = (l43_mode & 0x08) != 0;
            let r = self.cached_r_curve;

            let n_hp = u8::from(!lp0) + u8::from(!lp1) + u8::from(!lp2) + u8::from(!lp3);
            let (fb_sign, k, comp) = match n_hp {
                0 | 4 => {
                    let k4 = r;
                    (-1.0, k4, 1.0 + 0.36 * k4)
                }
                2 => {
                    let b0 = if lp0 { g[0] / (1.0 + g[0]) } else { 1.0 / (1.0 + g[0]) };
                    let b1 = if lp1 { g[1] / (1.0 + g[1]) } else { 1.0 / (1.0 + g[1]) };
                    let b2 = if lp2 { g[2] / (1.0 + g[2]) } else { 1.0 / (1.0 + g[2]) };
                    let b3 = if lp3 { g[3] / (1.0 + g[3]) } else { 1.0 / (1.0 + g[3]) };
                    let q_lin = (b0 * b1 * b2 * b3).max(1e-6);
                    let k_raw = r;
                    (1.0, k_raw.min(0.88 / q_lin), 1.0)
                }
                _ => {
                    let b0 = if lp0 { g[0] / (1.0 + g[0]) } else { 1.0 / (1.0 + g[0]) };
                    let b1 = if lp1 { g[1] / (1.0 + g[1]) } else { 1.0 / (1.0 + g[1]) };
                    let b2 = if lp2 { g[2] / (1.0 + g[2]) } else { 1.0 / (1.0 + g[2]) };
                    let b3 = if lp3 { g[3] / (1.0 + g[3]) } else { 1.0 / (1.0 + g[3]) };
                    let q_lin = (b0 * b1 * b2 * b3).max(1e-6);
                    let k_raw = r;
                    (1.0, k_raw.min(0.88 / q_lin), 1.0)
                }
            };
            self.cached_fb_sign = fb_sign;
            self.cached_k = k;
            self.cached_comp = comp;
        }
    }

    /// Advances one 2× oversampled sub-step (`fs_os = 2 * fs`) through the full 4-stage
    /// nonlinear ZDF OTA-C X-Pole network with simultaneous Newton-Raphson convergence.
    #[inline(always)]
    fn step_2x(&mut self, input: f64, l43: u8, thermal_noise: f64) -> f64 {
        let g = self.cached_g;
        let lp0 = (l43 & 0x01) != 0;
        let lp1 = (l43 & 0x02) != 0;
        let lp2 = (l43 & 0x04) != 0;
        let lp3 = (l43 & 0x08) != 0;
        let two_pole = (l43 & 0x10) != 0;
        let fb_sign = self.cached_fb_sign;
        let k = self.cached_k;
        let comp = self.cached_comp;

        // ADAA1 analog input drive stage + microscopic thermal noise seed (-105 dB).
        let x_in = Self::IN_DRIVE_SCALE
            * self.in_adaa.step(input * Self::INV_IN_DRIVE_SCALE)
            + 5.0e-6 * thermal_noise;
        let x_eff = x_in * comp;

        let s = self.s;
        let eps = self.eps;
        let teps = self.tanh_eps;
        let h = Self::CELL_HEADROOM;
        let ih = 1.0 / h;
        let mut u = self.u_warm;
        let mut v = self.v_warm;

        // Simultaneous full-system ZDF Newton-Raphson across all 4 nonlinear OTA cells +
        // saturating resonance OTA. Warm-started from previous 2× sub-step -> converges in 1–2 iters.
        let mut out = 0.0;
        for _iter in 0..4 {
            let d0 = u - v[0];
            let y0_cur = if lp0 { v[0] } else { d0 };
            let d1 = y0_cur - v[1];
            let y1_cur = if lp1 { v[1] } else { d1 };
            let d2 = y1_cur - v[2];
            let y2_cur = if lp2 { v[2] } else { d2 };
            let d3 = y2_cur - v[3];
            let y3_cur = if lp3 { v[3] } else { d3 };

            // Evaluate all 4 OTA differential pairs in one branchless 4-lane pass!
            let t = fast_tanh_4([
                d0.mul_add(ih, eps[0]),
                d1.mul_add(ih, eps[1]),
                d2.mul_add(ih, eps[2]),
                d3.mul_add(ih, eps[3]),
            ]);
            let sig = [
                t[0].mul_add(-t[0], 1.0),
                t[1].mul_add(-t[1], 1.0),
                t[2].mul_add(-t[2], 1.0),
                t[3].mul_add(-t[3], 1.0),
            ];
            let c = [
                sig[0].mul_add(-d0, h * (t[0] - teps[0])),
                sig[1].mul_add(-d1, h * (t[1] - teps[1])),
                sig[2].mul_add(-d2, h * (t[2] - teps[2])),
                sig[3].mul_add(-d3, h * (t[3] - teps[3])),
            ];
            let gs = [g[0] * sig[0], g[1] * sig[1], g[2] * sig[2], g[3] * sig[3]];
            let inv = [
                1.0 / (1.0 + gs[0]),
                1.0 / (1.0 + gs[1]),
                1.0 / (1.0 + gs[2]),
                1.0 / (1.0 + gs[3]),
            ];
            let al = [
                g[0].mul_add(c[0], s[0]) * inv[0],
                g[1].mul_add(c[1], s[1]) * inv[1],
                g[2].mul_add(c[2], s[2]) * inv[2],
                g[3].mul_add(c[3], s[3]) * inv[3],
            ];
            let be = [
                gs[0] * inv[0],
                gs[1] * inv[1],
                gs[2] * inv[2],
                gs[3] * inv[3],
            ];

            let (a0, b0) = if lp0 { (al[0], be[0]) } else { (-al[0], 1.0 - be[0]) };
            let (a1, b1) = if lp1 { (al[1], be[1]) } else { (-al[1], 1.0 - be[1]) };
            let (a2, b2) = if lp2 { (al[2], be[2]) } else { (-al[2], 1.0 - be[2]) };
            let (a3, b3) = if lp3 { (al[3], be[3]) } else { (-al[3], 1.0 - be[3]) };

            let p3 = b3.mul_add(b2.mul_add(b1.mul_add(a0, a1), a2), a3);
            let q3 = b0 * b1 * b2 * b3;

            // Close nonlinear OTA resonance feedback loop simultaneously
            let t_fb = fast_tanh_hi(y3_cur * Self::INV_FB_SCALE);
            let s_fb = t_fb.mul_add(-t_fb, 1.0);
            let c_fb = Self::FB_SCALE.mul_add(t_fb, -s_fb * y3_cur);

            let den = (1.0 - fb_sign * k * s_fb * q3).max(0.05);
            let num = x_eff + fb_sign * k * s_fb.mul_add(p3, c_fb);
            let u_new = (num / den).clamp(-12.0, 12.0);

            let nv0 = be[0].mul_add(u_new, al[0]);
            let ny0 = if lp0 { nv0 } else { u_new - nv0 };
            let nv1 = be[1].mul_add(ny0, al[1]);
            let ny1 = if lp1 { nv1 } else { ny0 - nv1 };
            let nv2 = be[2].mul_add(ny1, al[2]);
            let ny2 = if lp2 { nv2 } else { ny1 - nv2 };
            let nv3 = be[3].mul_add(ny2, al[3]);
            let ny3 = if lp3 { nv3 } else { ny2 - nv3 };

            let err = (u_new - u)
                .abs()
                .max((nv0 - v[0]).abs())
                .max((nv1 - v[1]).abs())
                .max((nv2 - v[2]).abs())
                .max((nv3 - v[3]).abs());
            u = u_new;
            v[0] = nv0;
            v[1] = nv1;
            v[2] = nv2;
            v[3] = nv3;
            out = if two_pole { ny1 } else { ny3 };
            if err < 1e-5 {
                break;
            }
        }

        // Exact trapezoidal state update (`s_next = 2 * v - s`), scrubbing non-finite values.
        self.u_warm = if u.is_finite() { u } else { 0.0 };
        for p in 0..4 {
            let vp = if v[p].is_finite() { v[p] } else { 0.0 };
            self.v_warm[p] = vp;
            self.s[p] = (2.0 * vp - s[p]).clamp(-12.0, 12.0);
        }
        Self::OUT_RAIL * fast_tanh_hi(out * Self::INV_OUT_RAIL)
    }
}

/// Discrete Analog Bipolar OTA VCA running natively at 2× host rate (`88.2 / 96 kHz`).
///
/// Models two physical saturation mechanisms of a discrete analog VCA (LM13700 / CA3080):
/// 1. **Differential BJT input pair** (`V_in = 1.45`) with per-voice emitter-area mismatch
///    `eps_vca` (warm 2nd + 3rd harmonics when driven by hot resonant VCF output) using ADAA1.
/// 2. **Current-controlled gain stage + soft output-rail compliance** (`V_out = 1.45`) using
///    ADAA1 with 2× linear gain interpolation so fast percussive VCA snaps are punchy and
///    alias-free.
#[derive(Debug, Clone)]
struct AnalogVca {
    in_adaa: TanhAdaa,
    out_adaa: TanhAdaa,
    eps: f64,
    tanh_eps: f64,
    prev_gain: f64,
}

impl AnalogVca {
    const IN_SCALE: f64 = 1.45;
    const INV_IN_SCALE: f64 = 1.0 / Self::IN_SCALE;
    const OUT_SCALE: f64 = 1.45;
    const INV_OUT_SCALE: f64 = 1.0 / Self::OUT_SCALE;

    fn new_seeded(seed: u64) -> Self {
        let mut st = seed ^ 0x5643_4153_4154_3031;
        st ^= st << 13;
        st ^= st >> 7;
        st ^= st << 17;
        let u = ((st >> 11) as f64) * (2.0 / ((1u64 << 53) as f64)) - 1.0;
        // Subtle per-voice BJT VCA emitter mismatch (±0.025..0.042)
        let eps = if u >= 0.0 {
            0.025 + 0.017 * u
        } else {
            -0.025 + 0.017 * u
        };
        Self {
            in_adaa: TanhAdaa::default(),
            out_adaa: TanhAdaa::default(),
            eps,
            tanh_eps: fast_tanh_hi(eps),
            prev_gain: 0.0,
        }
    }

    #[inline(always)]
    fn step_2x(&mut self, vcf_sample: f64, gain: f64) -> f64 {
        // 1. VCA differential input pair saturation (ADAA1, zero DC offset)
        let in_sat = Self::IN_SCALE
            * (self.in_adaa.step(vcf_sample * Self::INV_IN_SCALE + self.eps) - self.tanh_eps);
        // 2. Linear current multiplication + analog output-stage compliance saturation (ADAA1)
        let driven = in_sat * gain;
        Self::OUT_SCALE * self.out_adaa.step(driven * Self::INV_OUT_SCALE)
    }

    #[inline(always)]
    fn process_pair(&mut self, vcf0: f64, vcf1: f64, gain: f64) -> (f64, f64) {
        let g_mid = 0.5 * (self.prev_gain + gain);
        self.prev_gain = gain;
        let y0 = self.step_2x(vcf0, g_mid);
        let y1 = self.step_2x(vcf1, gain);
        (y0, y1)
    }
}

/// Decoded Analog Routing Element configuration (4 per voice).
#[derive(Debug, Clone, Copy, Default)]
struct RoutingSlot {
    src1: u8,
    src2: u8,
    modifier: u8,
    dest: u8,
    off: bool,
    s1_off: bool,
    s2_off: bool,
}

/// Complete Discrete Analog Voice Card (`v ∈ 0..8`).
#[derive(Clone)]
pub struct AnalogVoice {
    pub index: usize,
    /// 32-channel 13-bit S&H CV values (`0..=8191`) latched via `0x8040 + v*8 + 0` & `+1`.
    pub cv: [u16; 32],
    /// Pre-normalized CVs (`cv[ch] / 8160.0` clamped `[0, 1]`), updated on `write_mmio`.
    cv_f: [f64; 32],
    /// Analog S&H RC-smoothed audio-path CVs (~1.5 ms time constant, eliminates 8-bit mux
    /// zipper/stair-stepping during Filter Morph, Pan LFO, Assignable Controllers, & CC sweeps).
    cv_s: [f64; 32],
    /// Smoothed stereo pan gains `(pan_l, pan_r)` (eliminates Pan LFO zipper clicks).
    pan_l_s: f64,
    pan_r_s: f64,
    /// Analog S&H RC smoothing coefficient (`1 - exp(-dt / 1.5ms)`).
    cv_smooth_a: f64,
    /// True while voice is silent so first sample on wake snaps smoothed CVs instantly.
    was_idle: bool,
    /// Previous routing `VCF IN` sample for smooth 2× interpolation into the 2× filter.
    prev_mod_in: f64,
    /// Cached VCO 1 & VCO 2 base frequencies (Hz), updated when pitch/range CVs change.
    vco1_base_hz: f64,
    vco2_base_hz: f64,
    /// Master A4 tuning ratio (`tuning_hz / 440.0`, default `1.0`).
    tuning_scale: f64,
    /// Cached keytrack octave offset derived from `VC1PI`.
    key_oct: f64,
    /// Cached sample-rate constants (`dt`, `pi_inv_fs_2x`, `max_fc`).
    dt: f64,
    pi_inv_fs_2x: f64,
    max_fc: f64,
    /// Pending DAC word written to `0x8040 + v*8 + 0` prior to `0x43<5>` S&H strobe.
    pub pending_dac_word: u16,
    /// 10-byte digital control latches (`0x42..=0x4B` for this voice, written to `+1..=+5`).
    pub latch: [u8; 10],
    /// Envelope gate bits (`0x44<6:7>`) that rose since the last sample. The OS drops and raises
    /// a gate within microseconds to retrigger, so the edge is caught at the latch write.
    gates_rose: u8,
    /// VCO 1 Restart pulse (falling edge of `0x46<7>`) since the last sample.
    vco1_restart: bool,
    /// The four routing elements decoded from `latch`.
    routing: [RoutingSlot; 4],
    /// An active routing element taps the previous voice's VCOs.
    taps_prev_voice: bool,
    /// An active routing element taps the pink noise.
    taps_noise: bool,
    /// Stereo Pan CV (`0..=255`, `128` = center) written via Global CV Mux `0x8002` ch `v`.
    pub pan_cv: u8,
    /// Discrete analog VCO 1.
    pub vco1: SpmpVco,
    /// Discrete analog VCO 2.
    pub vco2: SpmpVco,
    /// CB-SPMP kernel shared by both VCOs (their moments are mixed before it).
    vco_kernel: SpmpKernel,
    /// Analog RC Envelope 1 (Filter / Routing).
    env1: AnalogEnvelope,
    /// Analog RC Envelope 2 (VCA / Routing).
    env2: AnalogEnvelope,
    /// 4-Pole Morphable X-Pole Discrete Analog OTA-C VCF (2× oversampled ZDF Newton).
    filter: XPoleFilter,
    /// Discrete Analog Bipolar OTA VCA (2× oversampled ADAA1 saturation).
    vca: AnalogVca,
    /// Single voice-level 2× -> 1× elliptic polyphase half-band decimator (`-92.5 dB`).
    decim: PolyphaseHalfBandDecimator,
    /// Previous RCO 1/2 samples for smooth 2× midpoint interpolation into the 2× VCF.
    prev_rco1: f64,
    prev_rco2: f64,
    /// Deterministic white noise generator (also provides `-105 dB` VCF thermal noise seed).
    noise_rng: u64,
    pink: PinkFilter,
    /// Last Env 1/2 outputs for routing sources.
    last_env1: f64,
    last_env2: f64,
    /// Last white noise sample.
    last_noise: f64,
    /// Count of CV mux strobes latched on this voice (verification telemetry).
    pub cv_write_count: u64,
    /// Count of digital latch writes on this voice (verification telemetry).
    pub latch_write_count: u64,
}

impl AnalogVoice {
    /// Constructs voice card `index` (`0..8`) at `host_sample_rate_hz`.
    #[must_use]
    pub fn new(index: usize, host_sample_rate_hz: f64) -> Self {
        let _ = pan_lut();
        let base_seed = ((index as u64) + 1) * 0xA24B_AED4_963E_E407;
        let mut latch = [0u8; 10];
        // Default all 4 routing elements OFF (`0x4A = 0x0F`, `0x4B = 0xFF`), all 4 poles LP (`0x43 = 0x0F`).
        latch[1] = 0x0F;
        latch[8] = 0x0F;
        latch[9] = 0xFF;

        let sr = host_sample_rate_hz.max(8_000.0);
        let mut voice = Self {
            index,
            cv: [0; 32],
            cv_f: [0.0; 32],
            cv_s: [0.0; 32],
            pan_l_s: std::f64::consts::FRAC_1_SQRT_2,
            pan_r_s: std::f64::consts::FRAC_1_SQRT_2,
            cv_smooth_a: fast_one_minus_exp_neg(1.0 / (sr * 0.0015)),
            was_idle: true,
            prev_mod_in: 0.0,
            vco1_base_hz: 8.0,
            vco2_base_hz: 8.0,
            tuning_scale: 1.0,
            key_oct: 0.0,
            dt: 1.0 / sr,
            pi_inv_fs_2x: std::f64::consts::PI / (2.0 * sr),
            max_fc: sr * 0.425,
            pending_dac_word: 0,
            latch,
            gates_rose: 0,
            vco1_restart: false,
            routing: [RoutingSlot::default(); 4],
            taps_prev_voice: false,
            taps_noise: false,
            pan_cv: 128,
            vco1: SpmpVco::new(sr),
            vco2: SpmpVco::new(sr),
            vco_kernel: SpmpKernel::default(),
            env1: AnalogEnvelope::default(),
            env2: AnalogEnvelope::default(),
            filter: XPoleFilter::new_seeded(base_seed ^ 3),
            vca: AnalogVca::new_seeded(base_seed ^ 4),
            decim: PolyphaseHalfBandDecimator::default(),
            prev_rco1: 0.0,
            prev_rco2: 0.0,
            noise_rng: base_seed ^ 0x9E37_79B9_7F4A_7C15,
            pink: PinkFilter::new(2.0 * sr),
            last_env1: 0.0,
            last_env2: 0.0,
            last_noise: 0.0,
            cv_write_count: 0,
            latch_write_count: 0,
        };
        voice.set_host_sample_rate(sr);
        voice.refresh_routing();
        voice
    }

    /// Updates the host sample rate for both VCOs, envelopes, and filter.
    pub fn set_host_sample_rate(&mut self, host_sample_rate_hz: f64) {
        let sr = host_sample_rate_hz.max(8_000.0);
        self.dt = 1.0 / sr;
        self.pi_inv_fs_2x = std::f64::consts::PI / (2.0 * sr);
        self.max_fc = sr * 0.425;
        self.cv_smooth_a = fast_one_minus_exp_neg(self.dt / 0.0015);
        self.pink = PinkFilter::new(2.0 * sr);
        self.vco1.set_host_sample_rate(sr);
        self.vco2.set_host_sample_rate(sr);
        self.env1.refresh_all(
            self.cv[cv::E1ATT],
            self.cv[cv::E1DEC],
            self.cv[cv::E1SUS],
            self.cv[cv::E1REL],
            self.dt,
        );
        self.env2.refresh_all(
            self.cv[cv::E2ATT],
            self.cv[cv::E2DEC],
            self.cv[cv::E2SUS],
            self.cv[cv::E2REL],
            self.dt,
        );
        self.filter.invalidate_poles();
    }

    /// Handles a 16-bit write from PIC17C44 to `0x8040 + v*8 + reg` (`reg ∈ 0..=5`).
    /// Returns `true` if this write may wake an idle voice (gate high or routing enabled).
    pub fn write_mmio(&mut self, reg: usize, word: u16) -> bool {
        let hi = (word >> 8) as u8;
        let lo = (word & 0xFF) as u8;
        match reg {
            0 => {
                self.pending_dac_word = word;
                false
            }
            1 => {
                if self.latch[0] != hi {
                    self.latch[0] = hi;
                    self.refresh_routing();
                }
                self.latch[1] = lo;
                self.latch_write_count = self.latch_write_count.wrapping_add(1);
                // S&H strobe `0x43<5> == 1` latches the full 13-bit DAC word into `cv[ch]`.
                if (lo & 0x20) != 0 {
                    let dac_hi = (self.pending_dac_word >> 8) as u8;
                    let dac_lo = (self.pending_dac_word & 0xFF) as u8;
                    let ch = usize::from(dac_hi & 0x1F);
                    let dac13 = (u16::from(dac_lo) << 5)
                        | (u16::from(dac_hi & 0xE0) >> 3)
                        | (u16::from((lo >> 6) & 1) << 1)
                        | u16::from((lo >> 7) & 1);
                    if self.cv[ch] != dac13 {
                        self.cv[ch] = dac13;
                        self.cv_f[ch] = (f64::from(dac13) * (1.0 / 8160.0)).clamp(0.0, 1.0);
                        self.on_cv_updated(ch);
                    }
                    self.cv_write_count = self.cv_write_count.wrapping_add(1);
                }
                false
            }
            2..=5 => {
                let base = (reg - 1) * 2;
                if self.latch[base] != hi || self.latch[base + 1] != lo {
                    match base {
                        2 => self.gates_rose |= hi & !self.latch[2] & 0xC0,
                        // Every note writes 1 then 0 here while Restart is on (`0x129D`), and
                        // the 1 comes back with a later refresh: only the fall marks a note.
                        4 => self.vco1_restart |= self.latch[4] & !hi & 0x80 != 0,
                        _ => {}
                    }
                    self.latch[base] = hi;
                    self.latch[base + 1] = lo;
                    self.refresh_routing();
                }
                self.latch_write_count = self.latch_write_count.wrapping_add(1);
                // Gate bits (`latch[2] & 0xC0`) or any enabled routing slot (`latch[8] & 0x0F != 0x0F`)
                (self.latch[2] & 0xC0) != 0 || (self.latch[8] & 0x0F) != 0x0F
            }
            _ => false,
        }
    }

    #[inline]
    fn on_cv_updated(&mut self, ch: usize) {
        match ch {
            cv::VC1PI => {
                self.vco1_base_hz = self.vco_freq_hz(cv::VC1PI, cv::RC1PI);
                // The key voltage starts at 0 V, so tracking only ever opens the filter.
                self.key_oct = f64::from(self.cv[cv::VC1PI]) * (1.0 / VCO_EXPO_STEPS_PER_OCT);
            }
            cv::RC1PI => {
                self.vco1_base_hz = self.vco_freq_hz(cv::VC1PI, cv::RC1PI);
            }
            cv::VC2PI | cv::RC2PI => {
                self.vco2_base_hz = self.vco_freq_hz(cv::VC2PI, cv::RC2PI);
            }
            cv::E1ATT => self.env1.a_att = env_cv_to_coeff(self.cv[ch], ENV_ATTACK_TAU0, self.dt),
            cv::E1DEC => self.env1.a_dec = env_cv_to_coeff(self.cv[ch], ENV_FALL_TAU0, self.dt),
            cv::E1SUS => self.env1.sus_level = self.cv_f[ch],
            cv::E1REL => self.env1.a_rel = env_cv_to_coeff(self.cv[ch], ENV_FALL_TAU0, self.dt),
            cv::E2ATT => self.env2.a_att = env_cv_to_coeff(self.cv[ch], ENV_ATTACK_TAU0, self.dt),
            cv::E2DEC => self.env2.a_dec = env_cv_to_coeff(self.cv[ch], ENV_FALL_TAU0, self.dt),
            cv::E2SUS => self.env2.sus_level = self.cv_f[ch],
            cv::E2REL => self.env2.a_rel = env_cv_to_coeff(self.cv[ch], ENV_FALL_TAU0, self.dt),
            _ => {}
        }
    }

    #[inline(always)]
    fn next_noise(&mut self) -> f64 {
        let mut x = self.noise_rng;
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        self.noise_rng = x;
        #[allow(clippy::cast_precision_loss)]
        let u = (x >> 11) as f64 * (1.0 / ((1u64 << 53) as f64));
        2.0 * u - 1.0
    }

    /// Sets the master tuning ratio (`a4_hz / 440.0`) for both analog VCOs.
    pub fn set_tuning_scale(&mut self, scale: f64) {
        self.tuning_scale = scale.clamp(0.9, 1.1);
        self.vco1_base_hz = self.vco_freq_hz(cv::VC1PI, cv::RC1PI);
        self.vco2_base_hz = self.vco_freq_hz(cv::VC2PI, cv::RC2PI);
    }

    /// Computes physical VCO frequency (Hz) directly from PIC17C44's 13-bit exponential
    /// pitch CV (`VC1PI`/`VC2PI`) and 13-bit linear range/octave CV (`RC1PI`/`RC2PI`).
    #[inline]
    #[must_use]
    pub fn vco_freq_hz(&self, pitch_ch: usize, range_ch: usize) -> f64 {
        let range_val = f64::from(self.cv[range_ch]).max(16.0);
        let oct_mult = range_val * (1.0 / VCO_REF_RANGE_DAC13);
        let expo_oct = f64::from(self.cv[pitch_ch]) * (1.0 / VCO_EXPO_STEPS_PER_OCT);
        (VCO_REF_HZ * self.tuning_scale * oct_mult * fast_exp2(expo_oct)).clamp(8.0, 22_000.0)
    }

    /// Returns whether this voice currently has an active envelope or open VCA.
    #[inline(always)]
    #[must_use]
    pub fn is_sounding(&self) -> bool {
        self.env2.stage != EnvStage::Idle || self.last_env2 > 1e-4
    }

    /// Returns `true` when this voice is completely silent and can be cleared from the
    /// active voice bitmask until a new gate/routing write wakes it.
    #[inline(always)]
    #[must_use]
    pub fn is_fully_idle(&self) -> bool {
        self.env2.stage == EnvStage::Idle
            && self.env1.stage == EnvStage::Idle
            && (self.latch[2] & 0xC0) == 0
            && (self.latch[8] & 0x0F) == 0x0F
    }

    /// Re-reads the routing latches and notes which signals the active elements tap, so that
    /// voices without them do not pay for them.
    fn refresh_routing(&mut self) {
        self.routing = self.decode_routing();
        let taps = |hit: fn(&RoutingSlot) -> bool| self.routing.iter().any(|r| !r.off && hit(r));
        let vco1_pulse = taps(|r| !r.s1_off && r.src1 == 1);
        let vco2_pulse = taps(|r| (!r.s2_off && r.src2 == 1) || r.modifier == 2);
        let prev_voice = taps(|r| (!r.s1_off && r.src1 == 5) || (!r.s2_off && r.src2 == 5));
        let noise = taps(|r| !r.s1_off && r.src1 == 6);
        self.vco1.sense_pulse = vco1_pulse;
        self.vco2.sense_pulse = vco2_pulse;
        self.taps_prev_voice = prev_voice;
        self.taps_noise = noise;
    }

    /// The `VCO PV` sources of voice `v`: both saws of the previous voice (voice 1 hears
    /// voice 8). The hardware VCOs never stop, so a silent neighbour is kept running here.
    #[inline]
    pub fn previous_voice_saws(voices: &mut [Self; 8], v: usize) -> [f64; 2] {
        if !voices[v].taps_prev_voice {
            return [0.0; 2];
        }
        let listening = !voices[v].was_idle;
        let prev = &mut voices[(v + 7) % 8];
        if listening && prev.was_idle {
            let mut unheard = SILENT_PAIR;
            let (f1, f2) = (prev.vco1_base_hz, prev.vco2_base_hz);
            prev.vco1.step_host(f1, 0.5, false, false, None, 0.0, &mut unheard);
            let leader = ((prev.latch[3] & 0x40) != 0).then_some(&prev.vco1.sync_out);
            prev.vco2.step_host(f2, 0.5, false, false, leader, 0.0, &mut unheard);
        }
        [prev.vco1.raw_out, prev.vco2.raw_out]
    }

    #[inline]
    fn decode_routing(&self) -> [RoutingSlot; 4] {
        let l = &self.latch;
        let r1 = RoutingSlot {
            src1: l[0] & 7,
            src2: (l[0] >> 3) & 7,
            modifier: l[5] & 7,
            dest: (!l[5] >> 3) & 7,
            off: (l[8] & 0x01) != 0,
            s1_off: (l[9] & 0x01) != 0,
            s2_off: (l[9] & 0x02) != 0,
        };
        let r2 = RoutingSlot {
            src1: l[2] & 7,
            src2: (l[2] >> 3) & 7,
            modifier: ((l[5] >> 6) & 3) | ((l[6] & 1) << 2),
            dest: (!l[6] >> 1) & 7,
            off: (l[8] & 0x02) != 0,
            s1_off: (l[9] & 0x04) != 0,
            s2_off: (l[9] & 0x08) != 0,
        };
        let r3 = RoutingSlot {
            src1: l[3] & 7,
            src2: (l[3] >> 3) & 7,
            modifier: (l[6] >> 4) & 7,
            dest: ((!l[6] >> 7) & 1) | (((!l[7]) & 3) << 1),
            off: (l[8] & 0x04) != 0,
            s1_off: (l[9] & 0x10) != 0,
            s2_off: (l[9] & 0x20) != 0,
        };
        let r4 = RoutingSlot {
            src1: l[4] & 7,
            src2: (l[4] >> 3) & 7,
            modifier: (l[7] >> 2) & 7,
            dest: (!l[7] >> 5) & 7,
            off: (l[8] & 0x08) != 0,
            s1_off: (l[9] & 0x40) != 0,
            s2_off: (l[9] & 0x80) != 0,
        };
        [r1, r2, r3, r4]
    }

    /// Whether an active element could open the VCA with the envelopes at these levels.
    #[inline]
    fn routing_opens_vca(&self, env1: f64, env2: f64) -> bool {
        let amounts = [cv::R1AMT, cv::R2AMT, cv::R3AMT, cv::R4AMT];
        self.routing.iter().zip(amounts).any(|(r, amt)| {
            let gated_shut = match r.modifier {
                3 => env1 == 0.0,
                4 => env2 == 0.0,
                _ => false,
            };
            !r.off && r.dest == 7 && !gated_shut && routing_gain(self.cv_f[amt]) > 0.0
        })
    }

    #[cold]
    #[inline(never)]
    fn eval_routing(
        &self,
        [rco1, rco2]: [f64; 2],
        [env1, env2]: [f64; 2],
        [lfo1, lfo2]: [f64; 2],
        prev_saws: [f64; 2],
        pink: f64,
    ) -> [f64; 8] {
        let mut dest_mod = [0.0f64; 8];
        // Panel order of the four LED columns, which is the index the firmware latches. The
        // calibration templates agree: `0x2DC0` taps Envelope 1 as Source 1 = 3 and `0x2E00`
        // Envelope 2 as Source 2 = 3, both with Modifier 0 into Destination 0 (VCO 1 FM).
        let source1 = [
            BIPOLAR * self.vco1.raw_out,
            BIPOLAR * self.vco1.raw_pulse,
            BIPOLAR * rco1,
            env1,
            self.cv_f[cv::VC1PI], // key voltage: rises with pitch, 0..1 over the DAC range
            BIPOLAR * prev_saws[0],
            BIPOLAR * pink,
            BIPOLAR * lfo1,
        ];
        let source2 = [
            BIPOLAR * self.vco2.raw_out,
            BIPOLAR * self.vco2.raw_pulse,
            BIPOLAR * rco2,
            env2,
            self.cv_f[cv::VC2PI],
            BIPOLAR * prev_saws[1],
            0.0, // Ext In: the plugin has no audio input
            BIPOLAR * lfo2,
        ];
        let modifiers = [
            1.0, // Control Element: the amount alone
            self.vco1.raw_out,
            self.vco2.raw_pulse,
            env1,
            env2,
            rco1,
            lfo1,
            lfo2,
        ];
        let amts = [
            self.cv_s[cv::R1AMT],
            self.cv_s[cv::R2AMT],
            self.cv_s[cv::R3AMT],
            self.cv_s[cv::R4AMT],
        ];
        for (slot, amt) in self.routing.iter().zip(amts) {
            let gain = routing_gain(amt);
            if slot.off || gain == 0.0 {
                continue;
            }
            let mut sum = 0.0;
            if !slot.s1_off {
                sum += source1[usize::from(slot.src1 & 7)];
            }
            if !slot.s2_off {
                sum += source2[usize::from(slot.src2 & 7)];
            }
            let m = modifiers[usize::from(slot.modifier & 7)];
            dest_mod[usize::from(slot.dest & 7)] += sum * m * gain;
        }
        dest_mod
    }

    #[inline(always)]
    fn smooth_cv(&mut self, ch: usize) -> f64 {
        let target = self.cv_f[ch];
        let cur = self.cv_s[ch];
        if target.to_bits() != cur.to_bits() {
            let diff = target - cur;
            let next = if diff.abs() < 1e-5 {
                target
            } else {
                self.cv_smooth_a.mul_add(diff, cur)
            };
            self.cv_s[ch] = next;
            next
        } else {
            cur
        }
    }

    /// Renders one stereo `(left, right)` host audio sample for this analog voice card.
    /// `prev_saws` comes from [`Self::previous_voice_saws`].
    #[inline]
    pub fn step_sample(
        &mut self,
        rco1: f64,
        rco2: f64,
        lfo1: f64,
        lfo2: f64,
        prev_saws: [f64; 2],
    ) -> (f64, f64) {
        // 1. Update Analog RC Envelopes 1 & 2 from firmware gate bits (`0x44<6:7>`).
        let env1_gate = (self.latch[2] & 0x40) != 0;
        let env2_gate = (self.latch[2] & 0x80) != 0;
        let rose = std::mem::take(&mut self.gates_rose);
        let env1_contour = self.env1.step(env1_gate, (rose & 0x40) != 0);
        let env2 = self.env2.step(env2_gate, (rose & 0x80) != 0);
        self.last_env1 = env1_contour;
        // Envelope 1 Polarity (`0x45<7>`, CC 88 2/3 `eg_inv`): the attack closes the filter.
        let env1 = if (self.latch[3] & 0x80) != 0 {
            -env1_contour
        } else {
            env1_contour
        };
        self.last_env2 = env2;

        // Fast idle skip when envelope is fully silent and no VCA AM routing can open the VCA.
        // (One that can is heard without a key, as the manual warns.)
        let r_all_off = (self.latch[8] & 0x0F) == 0x0F;
        if self.env2.stage == EnvStage::Idle
            && env2 == 0.0
            && !self.routing_opens_vca(env1_contour, env2)
        {
            self.was_idle = true;
            return (0.0, 0.0);
        }

        // On first active sample after idle, snap S&H smoothed CVs immediately so Note On attacks
        // are 100% instant with zero lag.
        if self.was_idle {
            self.was_idle = false;
            self.cv_s = self.cv_f;
            let (pl, pr) = pan_lut()[usize::from(self.pan_cv)];
            self.pan_l_s = pl;
            self.pan_r_s = pr;
            self.prev_mod_in = 0.0;
            self.vco_kernel.reset();
            // The VCOs kept oscillating while the voice was not rendered, so the note meets
            // them at an arbitrary point of their cycle.
            let (p1, p2) = (self.next_noise(), self.next_noise());
            self.vco1.set_phase((0.5 * p1 + 0.5).fract());
            self.vco2.set_phase((0.5 * p2 + 0.5).fract());
        }

        // Smooth audio-path S&H CVs (zero overhead when steady-state; eliminates zipper clicks
        // during Filter Morph, Pan LFO, Assignable Controllers, and DAW automation).
        let vc1_pw = self.smooth_cv(cv::VC1PW);
        let vc2_pw = self.smooth_cv(cv::VC2PW);
        let vc1_lv = self.smooth_cv(cv::VC1LV);
        let vc2_lv = self.smooth_cv(cv::VC2LV);
        let rc1_lv = self.smooth_cv(cv::RC1LV);
        let rc2_lv = self.smooth_cv(cv::RC2LV);
        let noi_lv = self.smooth_cv(cv::NOILV);
        let cut_cv = self.smooth_cv(cv::CUTOF);
        let res_cv = self.smooth_cv(cv::RESON);
        let fe_amt = self.smooth_cv(cv::FEAMT);
        let ve_amt = self.smooth_cv(cv::VEAMT);
        let ky_trc = self.smooth_cv(cv::KYTRC);
        let p0_f = self.smooth_cv(cv::POLE1);
        let p1_f = self.smooth_cv(cv::POLE2);
        let p2_f = self.smooth_cv(cv::POLE3);
        let p3_f = self.smooth_cv(cv::POLE4);
        if !r_all_off {
            let _ = self.smooth_cv(cv::R1AMT);
            let _ = self.smooth_cv(cv::R2AMT);
            let _ = self.smooth_cv(cv::R3AMT);
            let _ = self.smooth_cv(cv::R4AMT);
        }

        let n0 = self.next_noise();
        let n1 = self.next_noise();
        self.last_noise = n1;
        // Noise Colour (`0x4A<7>`, CC 88 32/33): 1 = Pink, 0 = White (panel LED code `0x4AB3`).
        // The routing source is pink whatever the switch says.
        let mix_pink = noi_lv > 0.0 && (self.latch[8] & 0x80) != 0;
        let (p0, p1) = if mix_pink || self.taps_noise {
            (self.pink.step(n0), self.pink.step(n1))
        } else {
            (0.0, 0.0)
        };

        // 2. Evaluate the 4 Analog Routing Elements only when at least one element is active.
        let dest_mod = if r_all_off {
            [0.0f64; 8]
        } else {
            self.eval_routing([rco1, rco2], [env1, env2], [lfo1, lfo2], prev_saws, 0.5 * (p0 + p1))
        };

        // 3. Drive CB-SPMP VCO 1 & VCO 2 from PIC17C44 CVs + Routing FM/PW/Sync!
        // Verified against `SUNOS_202.MID` CC 88 (`0x65C0..0x666D`) & front-panel LED handlers
        // (`0x4A8F..0x4B32`, `Init Single` @ `0x2D00` where `latch[0]=0, latch[3]=0, latch[8]=0xFF`):
        // - `latch[0]<6>` (`0x42<6>`, CC 88 4/5): VCO 1 Waveform (0 = Saw, 1 = Pulse)
        // - `latch[0]<7>` (`0x42<7>`, CC 88 6/7): VCO 2 Waveform (0 = Saw, 1 = Pulse)
        // - `latch[3]<6>` (`0x45<6>`, CC 88 0/1): VCO 2 Hard Sync to VCO 1 (0 = Off, 1 = On)
        let l0 = self.latch[0];
        let l3 = self.latch[3];
        let vco1_pulse = (l0 & 0x40) != 0;
        let vco1_saw = !vco1_pulse;
        let vco2_pulse = (l0 & 0x80) != 0;
        let vco2_saw = !vco2_pulse;
        let vco2_hard_sync = (l3 & 0x40) != 0;

        let f1 = if dest_mod[0] == 0.0 {
            self.vco1_base_hz
        } else {
            self.vco1_base_hz * fast_exp2((dest_mod[0] * VCO_FM_OCT).clamp(-6.0, 6.0))
        };
        let f2 = if dest_mod[1] == 0.0 {
            self.vco2_base_hz
        } else {
            self.vco2_base_hz * fast_exp2((dest_mod[1] * VCO_FM_OCT).clamp(-6.0, 6.0))
        };

        let pw1 = (vc1_pw + dest_mod[2] * ROUTING_PW).clamp(0.05, 0.95);
        let pw2 = (vc2_pw + dest_mod[3] * ROUTING_PW).clamp(0.05, 0.95);

        if std::mem::take(&mut self.vco1_restart) {
            self.vco1.set_phase(SpmpVco::ZERO_CROSSING);
        }
        let mut vco_mix = SILENT_PAIR;
        self.vco1
            .step_host(f1, pw1, vco1_saw, vco1_pulse, None, vc1_lv * 0.31, &mut vco_mix);
        let leader = vco2_hard_sync.then_some(&self.vco1.sync_out);
        self.vco2
            .step_host(f2, pw2, vco2_saw, vco2_pulse, leader, vc2_lv * 0.31, &mut vco_mix);
        let (vco_a, vco_b) = self.vco_kernel.push_pair(&vco_mix);

        // 4. Native 2× Analog Voice Mixer (calibrated OTA cell headroom: 1 osc ≈ ±0.32 clean,
        //    2 oscs ≈ ±0.64 warm, 4 oscs ≈ ±1.20 juicy analog saturation).
        let rco1_mid = 0.5 * (self.prev_rco1 + rco1);
        let rco2_mid = 0.5 * (self.prev_rco2 + rco2);
        self.prev_rco1 = rco1;
        self.prev_rco2 = rco2;

        let g_rco1 = rc1_lv * 0.28;
        let g_rco2 = rc2_lv * 0.28;
        let g_noi = noi_lv * 0.25;
        let (mix_n0, mix_n1) = if mix_pink { (p0, p1) } else { (n0, n1) };
        let mod_in_cur = dest_mod[6] * ROUTING_VCF_IN;
        let mod_in_mid = 0.5 * (self.prev_mod_in + mod_in_cur);
        self.prev_mod_in = mod_in_cur;

        let mix0 = vco_a
            + rco1_mid * g_rco1
            + rco2_mid * g_rco2
            + mix_n0 * g_noi
            + mod_in_mid;
        let mix1 = vco_b
            + rco1 * g_rco1
            + rco2 * g_rco2
            + mix_n1 * g_noi
            + mod_in_cur;

        // 5. Native 2× 4-Pole Morphable X-Pole Discrete OTA-C VCF (simultaneous ZDF Newton).
        let base_oct = cut_cv * CUTOFF_OCT
            + env1 * fe_amt * fe_amt * FILTER_ENV_OCT
            + self.key_oct * ky_trc
            + dest_mod[4] * CUTOFF_OCT;
        let pole_f = [p0_f, p1_f, p2_f, p3_f];
        let reso = (res_cv + dest_mod[5] * ROUTING_RESO).clamp(0.0, 1.0);

        let l43 = self.latch[1];
        self.filter.prepare_host_step(
            base_oct,
            pole_f,
            l43,
            reso,
            self.pi_inv_fs_2x,
            self.max_fc,
        );
        let vcf0 = self.filter.step_2x(mix0, l43, n0);
        let vcf1 = self.filter.step_2x(mix1, l43, n1);

        // 6. Native 2× Discrete Analog Bipolar OTA VCA (ADAA1 input & output saturation).
        // Routed signals add to the fixed Envelope 2 path, as at every other destination.
        // The gain follows the square of Envelope 2, fitted to a recording of "Snarussel".
        let vca_gain = (env2 * env2 * ve_amt + dest_mod[7] * ROUTING_VCA).clamp(0.0, 1.5);
        let (vca0, vca1) = self.vca.process_pair(vcf0, vcf1, vca_gain);

        // 7. Single Voice-Level Polyphase Half-Band Decimator (`2× -> 1×`, `-92.5 dB`) & Smooth Pan.
        let voice_sig = self.decim.decimate(vca0, vca1);

        let (pan_l_t, pan_r_t) = pan_lut()[usize::from(self.pan_cv)];
        if pan_l_t.to_bits() != self.pan_l_s.to_bits() {
            self.pan_l_s += self.cv_smooth_a * (pan_l_t - self.pan_l_s);
            self.pan_r_s += self.cv_smooth_a * (pan_r_t - self.pan_r_s);
        }
        (voice_sig * self.pan_l_s, voice_sig * self.pan_r_s)
    }
}

/// White-to-pink (-3 dB/octave) noise shaper: three one-pole low-passes plus a direct path,
/// with sample-rate-independent corners and the same RMS as its white input.
#[derive(Clone, Copy, Debug)]
struct PinkFilter {
    pole: [f64; 3],
    gain: [f64; 3],
    direct: f64,
    state: [f64; 3],
}

impl PinkFilter {
    const CORNER_HZ: [f64; 3] = [16.5, 264.6, 3945.0];
    const DC_GAIN: [f64; 3] = [42.1, 8.01, 2.448];
    const DIRECT: f64 = 0.1848;

    fn new(fs: f64) -> Self {
        let pole = Self::CORNER_HZ.map(|hz| (-std::f64::consts::TAU * hz / fs).exp());
        let mut gain: [f64; 3] = std::array::from_fn(|i| Self::DC_GAIN[i] * (1.0 - pole[i]));
        // Output variance for unit-variance white input: the impulse response's energy.
        let mut energy = Self::DIRECT * Self::DIRECT;
        for i in 0..3 {
            energy += 2.0 * Self::DIRECT * gain[i];
            for j in 0..3 {
                energy += gain[i] * gain[j] / (1.0 - pole[i] * pole[j]);
            }
        }
        let norm = energy.sqrt().recip();
        gain = gain.map(|g| g * norm);
        Self {
            pole,
            gain,
            direct: Self::DIRECT * norm,
            state: [0.0; 3],
        }
    }

    #[inline(always)]
    fn step(&mut self, white: f64) -> f64 {
        let mut out = self.direct * white;
        for ((s, p), g) in self.state.iter_mut().zip(self.pole).zip(self.gain) {
            *s = p.mul_add(*s, g * white);
            out += *s;
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_gate_pulse_shorter_than_a_sample_retriggers_and_restart_does_not() {
        let mut v = AnalogVoice::new(0, 44_100.0); // all CVs zero: fast attack, no sustain
        let run = |v: &mut AnalogVoice, n: usize| {
            (0..n).fold(0.0f64, |peak, _| {
                v.step_sample(0.0, 0.0, 0.0, 0.0, [0.0; 2]);
                peak.max(v.last_env2)
            })
        };
        v.write_mmio(2, 0xC000);
        assert!(run(&mut v, 4_410) > 0.99);
        assert!(run(&mut v, 441) < 0.01, "decayed");
        for word in [0x8000, 0x0000, 0x8000] {
            v.write_mmio(3, word); // Restart pulse
        }
        assert!(run(&mut v, 4_410) < 0.01, "Restart must not touch the envelopes");
        v.write_mmio(2, 0x0000);
        v.write_mmio(2, 0xC000);
        assert!(run(&mut v, 4_410) > 0.99, "the gate pulse must retrigger");
    }

    #[test]
    fn exp2_is_accurate_and_has_no_steps_at_whole_octaves() {
        for i in -12_000..=12_000 {
            for nudge in [-1e-12, 0.0, 1e-12] {
                let x = f64::from(i) * 1e-3 + nudge;
                let error = fast_exp2(x) / x.exp2() - 1.0;
                assert!(error.abs() < 1e-8, "2^{x}: relative error {error:.1e}");
            }
        }
    }

    /// A step in the antiderivative turns into a one-sample click whenever a slow waveform
    /// passes it, because the saturator divides by the distance between two samples.
    #[test]
    fn saturator_does_not_click_on_slow_waveforms() {
        for dx in [5e-6, 2e-5, 1e-4, 9e-4, 1.1e-3, 1e-2] {
            let mut sat = TanhAdaa::default();
            let mut x = -4.0;
            sat.step(x);
            while x < 4.0 {
                x += dx;
                let error = sat.step(x) - (x - 0.5 * dx).tanh();
                assert!(error.abs() < 2e-5, "dx {dx:e}, x {x:.4}: error {error:.1e}");
            }
        }
    }

    /// Replays the firmware's envelope tuning (`0x05CE..0x0736`), which trims every unit until
    /// each stage takes 100 ticks of 10 ms. Envelope 1 sweeps VCO 1 up from C4 (`0x187C`), and
    /// the period's high byte tells when a stage is over: two counts past its minimum for the
    /// attack (`0x06ED`), above `0x32` for decay and release (`0x070B`, `0x0718`).
    #[test]
    fn envelope_stages_take_the_time_the_firmware_tunes_them_to() {
        const FS: usize = 44_100;
        for env in [1, 2] {
            let stage_seconds = |cvs: [u16; 4], hold: usize, over: fn(u32, u32) -> bool| {
                let mut v = AnalogVoice::new(0, FS as f64);
                let first = if env == 1 { cv::E1ATT } else { cv::E2ATT };
                for (i, value) in cvs.into_iter().enumerate() {
                    v.cv[first + i] = value << 5;
                    v.cv_f[first + i] = f64::from(value) / 255.0;
                    v.on_cv_updated(first + i);
                }
                v.write_mmio(2, 0xC000);
                let mut shortest = u32::MAX;
                (0..10 * FS)
                    .find(|&n| {
                        if n == hold {
                            v.write_mmio(2, 0x0000);
                        }
                        v.step_sample(0.0, 0.0, 0.0, 0.0, [0.0; 2]);
                        let level = if env == 1 { v.last_env1 } else { v.last_env2 };
                        let hz = 261.63 * (VCO_FM_OCT * level).exp2();
                        let high_byte = (4e6 / hz) as u32 >> 8;
                        shortest = shortest.min(high_byte);
                        // The firmware skips the first 50 ms of the two falling stages.
                        n > FS / 20 && over(high_byte, shortest)
                    })
                    .map_or(f64::INFINITY, |n| n as f64 / FS as f64)
            };
            let hold = usize::MAX;
            let attack =
                stage_seconds([0xA0, 0x80, 0, 0], hold, |p, min| p < 0x0C && min + 1 < p);
            let decay = stage_seconds([0, 0x80, 0, 0], hold, |p, _| p > 0x32);
            let release = stage_seconds([0, 0, 0xFF, 0x80], FS * 6 / 100, |p, _| p > 0x32);
            for (stage, secs) in [("attack", attack), ("decay", decay), ("release", release)] {
                assert!((0.95..=1.05).contains(&secs), "envelope {env} {stage}: {secs:.2} s");
            }
        }
    }

    #[test]
    fn pink_noise_falls_3_db_per_octave_at_the_white_level() {
        for fs in [88_200.0, 192_000.0] {
            let mut pink = PinkFilter::new(fs);
            let response = |hz: f64| {
                let w = std::f64::consts::TAU * hz / fs;
                let (mut re, mut im) = (pink.direct, 0.0);
                for (p, g) in pink.pole.iter().zip(pink.gain) {
                    let (dr, di) = (1.0 - p * w.cos(), p * w.sin());
                    let d = dr * dr + di * di;
                    re += g * dr / d;
                    im -= g * di / d;
                }
                10.0 * (re * re + im * im).log10()
            };
            let slope = (response(8_000.0) - response(62.5)) / 7.0;
            assert!((-3.4..=-2.6).contains(&slope), "slope {slope:.2} dB/octave at {fs}");
            let mut rng = 1u64;
            let (mut e_in, mut e_out) = (0.0, 0.0);
            for _ in 0..400_000 {
                rng ^= rng << 13;
                rng ^= rng >> 7;
                rng ^= rng << 17;
                let white = (rng >> 11) as f64 / (1u64 << 52) as f64 - 1.0;
                let out = pink.step(white);
                e_in += white * white;
                e_out += out * out;
            }
            let ratio = (e_out / e_in).sqrt();
            assert!((0.85..=1.15).contains(&ratio), "level ratio {ratio:.3} at {fs}");
        }
    }

    fn dft_mag(samples: &[f64], freq_hz: f64, sr: f64) -> f64 {
        let n = samples.len() as f64;
        let w = std::f64::consts::TAU * freq_hz / sr;
        let mut re = 0.0;
        let mut im = 0.0;
        for (i, &x) in samples.iter().enumerate() {
            let ph = w * (i as f64);
            re += x * ph.cos();
            im -= x * ph.sin();
        }
        2.0 * (re * re + im * im).sqrt() / n
    }

    #[test]
    fn polyphase_halfband_decimator_flat_passband_and_90db_stopband() {
        let mut d_pb = PolyphaseHalfBandDecimator::default();
        let mut pb = Vec::with_capacity(512);
        let f_pb = 0.19; // 16.76 kHz @ 44.1 kHz (2x = 88.2 kHz)
        for n in 0..768 {
            let x0 = (std::f64::consts::TAU * f_pb * (2 * n) as f64).sin();
            let x1 = (std::f64::consts::TAU * f_pb * (2 * n + 1) as f64).sin();
            let y = d_pb.decimate(x0, x1);
            if n >= 256 {
                pb.push(y);
            }
        }
        let rms_pb = (pb.iter().map(|v| v * v).sum::<f64>() / pb.len() as f64).sqrt();
        let gain_pb = rms_pb * std::f64::consts::SQRT_2;
        assert!(
            (gain_pb - 1.0).abs() < 0.005,
            "passband gain deviated from 1.0: {gain_pb:.6}"
        );

        let mut d_sb = PolyphaseHalfBandDecimator::default();
        let mut sb_peak = 0.0f64;
        let f_sb = 0.31; // 27.34 kHz @ 44.1 kHz (well above Nyquist)
        for n in 0..768 {
            let x0 = (std::f64::consts::TAU * f_sb * (2 * n) as f64).sin();
            let x1 = (std::f64::consts::TAU * f_sb * (2 * n + 1) as f64).sin();
            let y = d_sb.decimate(x0, x1);
            if n >= 256 {
                sb_peak = sb_peak.max(y.abs());
            }
        }
        let sb_db = 20.0 * sb_peak.max(1e-12).log10();
        assert!(sb_db < -90.0, "stopband attenuation too weak: {sb_db:.2} dB");
    }

    /// Manual, 3-6: the 2-pole switch only moves the output tap; the resonance still runs round
    /// all four poles, so the filter whistles at the same pitch in both modes.
    #[test]
    fn two_pole_mode_keeps_the_four_pole_resonance() {
        let sr = 44_100.0;
        let pi_inv_2x = std::f64::consts::PI / (2.0 * sr);
        let whistle_hz = |mode: u8| {
            let mut flt = XPoleFilter::new_seeded(42);
            flt.prepare_host_step(6.0, [0.0, 0.0, 0.15, 0.15], mode, 1.0, pi_inv_2x, sr * 0.425);
            let y: Vec<f64> = (0..176_400).map(|i| flt.step_2x(f64::from(u8::from(i == 0)), mode, 0.0)).collect();
            let tail = &y[88_200..];
            let rms = (tail.iter().map(|v| v * v).sum::<f64>() / tail.len() as f64).sqrt();
            assert!(rms > 0.05, "mode {mode:#04x} does not whistle: {rms:.4}");
            tail.windows(2).filter(|w| w[0] <= 0.0 && w[1] > 0.0).count()
        };
        let (four, two) = (whistle_hz(0x0F), whistle_hz(0x1F));
        assert!(four.abs_diff(two) <= 1, "4-pole {four} Hz, 2-pole {two} Hz");
    }

    #[test]
    fn xpole_zdf_self_oscillates_cleanly_in_4pole_lp_hp_bp_and_2pole_modes() {
        let sr = 44_100.0;
        let pi_inv_2x = std::f64::consts::PI / (2.0 * sr);
        let max_fc = sr * 0.425;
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
            let mut flt = XPoleFilter::new_seeded(42);
            flt.prepare_host_step(base_oct, [0.0; 4], l43, 0.86, pi_inv_2x, max_fc);
            let mut rng = 0x1234_5678_9ABC_DEF0u64;
            let mut next_n = || {
                rng ^= rng << 13;
                rng ^= rng >> 7;
                rng ^= rng << 17;
                ((rng >> 11) as f64) * (2.0 / ((1u64 << 53) as f64)) - 1.0
            };

            let mut decim = PolyphaseHalfBandDecimator::default();
            let mut buf = Vec::with_capacity(4096);
            for i in 0..20_000 {
                let y0 = flt.step_2x(0.0, l43, next_n());
                let y1 = flt.step_2x(0.0, l43, next_n());
                let y = decim.decimate(y0, y1);
                assert!(y.is_finite(), "{label} produced non-finite sample at {i}");
                if i >= 15_904 {
                    buf.push(y);
                }
            }
            let rms = (buf.iter().map(|v| v * v).sum::<f64>() / buf.len() as f64).sqrt();
            let mut zc = 0usize;
            for w in buf.windows(2) {
                if w[0] <= 0.0 && w[1] > 0.0 {
                    zc += 1;
                }
            }
            let meas_hz = (zc as f64) * sr / (buf.len() as f64);
            println!("[XPOLE-OSC] {label:8} RMS={rms:.4} freq={meas_hz:.1} Hz (expected {expected_hz:.1} Hz)");
            assert!(
                rms > 0.14 && rms < 1.6,
                "{label} self-oscillation RMS out of range: {rms:.4}"
            );
            if check_pitch {
                let ratio = meas_hz / expected_hz;
                assert!(
                    (0.80..=1.15).contains(&ratio),
                    "{label} self-osc pitch drifted: measured={meas_hz:.1} Hz vs expected={expected_hz:.1} Hz"
                );
            }
        }
    }

    #[test]
    fn xpole_zdf_remains_stable_with_staggered_poles_and_hot_drive() {
        let sr = 44_100.0;
        let pi_inv_2x = std::f64::consts::PI / (2.0 * sr);
        let max_fc = sr * 0.425;
        let pole_f = [0.0, 0.333, 0.667, 1.0];

        for l43 in [0x0Fu8, 0x03, 0x05, 0x00, 0x13, 0x11, 0x10] {
            let mut flt = XPoleFilter::new_seeded(99);
            flt.prepare_host_step(4.5, pole_f, l43, 1.0, pi_inv_2x, max_fc);
            for i in 0..4_000 {
                let t = i as f64 / (2.0 * sr);
                let x = 2.0 * (std::f64::consts::TAU * 220.0 * t).sin();
                let y = flt.step_2x(x, l43, 0.0);
                assert!(
                    y.is_finite() && y.abs() <= XPoleFilter::OUT_RAIL + 1e-6,
                    "staggered mode 0x{l43:02X} unstable at {i}: {y}"
                );
            }
        }
    }

    #[test]
    fn vcf_and_vca_generate_warm_analog_2nd_and_3rd_harmonics_under_drive() {
        let sr = 44_100.0;
        let pi_inv_2x = std::f64::consts::PI / (2.0 * sr);
        let max_fc = sr * 0.425;
        // Exact bin frequency (10 cycles in 2048 samples -> zero DFT spectral leakage).
        let f0 = 10.0 * sr / 2048.0;

        let run_chain = |amp: f64| -> (f64, f64, f64) {
            let mut flt = XPoleFilter::new_seeded(7);
            let mut vca = AnalogVca::new_seeded(7);
            let mut decim = PolyphaseHalfBandDecimator::default();
            // Open filter (fc ~ 8 kHz) so 2nd & 3rd harmonics pass cleanly
            flt.prepare_host_step(9.0, [0.0; 4], 0x0F, 0.15, pi_inv_2x, max_fc);
            let mut out = Vec::with_capacity(2048);
            for n in 0..3072 {
                let x0 = amp * (std::f64::consts::TAU * f0 * (2 * n) as f64 / (2.0 * sr)).sin();
                let x1 = amp * (std::f64::consts::TAU * f0 * (2 * n + 1) as f64 / (2.0 * sr)).sin();
                let vf0 = flt.step_2x(x0, 0x0F, 0.0);
                let vf1 = flt.step_2x(x1, 0x0F, 0.0);
                let (vc0, vc1) = vca.process_pair(vf0, vf1, 1.0);
                let y = decim.decimate(vc0, vc1);
                if n >= 1024 {
                    out.push(y);
                }
            }
            (
                dft_mag(&out, f0, sr),
                dft_mag(&out, 2.0 * f0, sr),
                dft_mag(&out, 3.0 * f0, sr),
            )
        };

        let (h1_soft, h2_soft, h3_soft) = run_chain(0.25);
        let (h1_hot, h2_hot, h3_hot) = run_chain(1.50);
        let thd_soft = (h2_soft.hypot(h3_soft)) / h1_soft.max(1e-9);
        let thd_hot = (h2_hot.hypot(h3_hot)) / h1_hot.max(1e-9);
        // Clean at low level, rich analog 2nd + 3rd harmonics when driven hot
        assert!(thd_soft < 0.025, "soft drive should stay clean, got THD={thd_soft:.4}");
        assert!(thd_hot > 0.05, "hot drive should saturate warmly, got THD={thd_hot:.4}");
        assert!(
            h2_hot / h1_hot > 0.002 && h3_hot / h1_hot > 0.03,
            "expected both 2nd (BJT mismatch) & 3rd (OTA tanh) harmonics: H2/H1={:.4}, H3/H1={:.4}",
            h2_hot / h1_hot,
            h3_hot / h1_hot
        );
    }

    /// Of the 630-odd routings in the factory presets none uses an amount of 1..=27, so the
    /// amount does nothing there; the firmware's envelope tuning needs the full 3 octaves at 255.
    #[test]
    fn routing_amount_starts_near_28_and_rises_gently() {
        assert_eq!(routing_gain(0.0), 0.0);
        assert_eq!(routing_gain(28.0 / 255.0), 0.0);
        assert!((routing_gain(1.0) - 1.0).abs() < 1e-9);
        assert!((1..=255).all(|a| routing_gain(f64::from(a) / 255.0) >= routing_gain(f64::from(a - 1) / 255.0)));
        // "Low String" 32, "Hold it now" 44: a vibrato of cents, not semitones.
        let cents = |amount: f64| 1200.0 * VCO_FM_OCT * BIPOLAR * routing_gain(amount / 255.0);
        assert!(cents(32.0) < 5.0 && cents(44.0) < 15.0, "{} {}", cents(32.0), cents(44.0));
    }

    /// Level of a held saw with these CVs (0..=1). LFO 1 (Source 1 = 7, constant at `lfo1`) goes
    /// through element 1 to the destination and modifier in `latch` (`<5:3>` destination, stored
    /// inverted, so 0 is VCA AM; `<2:0>` modifier).
    fn held_level(cvs: &[(usize, f64)], latch: u8, gate: bool, lfo1: f64) -> f64 {
        let mut v = AnalogVoice::new(0, 44_100.0);
        for &(ch, value) in cvs {
            v.cv[ch] = (value * 8160.0) as u16;
            v.cv_f[ch] = value;
            v.on_cv_updated(ch);
        }
        v.write_mmio(1, 0x070F);
        v.write_mmio(3, u16::from(latch));
        v.write_mmio(5, 0xFEFE);
        v.write_mmio(2, if gate { 0xC000 } else { 0 });
        let mut sum = 0.0;
        for i in 0..22_050 {
            let y = v.step_sample(0.0, 0.0, lfo1, 0.0, [0.0; 2]).0;
            if i >= 11_025 {
                sum += y * y;
            }
        }
        (sum / 11_025.0).sqrt()
    }

    /// Manual, Routing: a signal sent to the VCA is added to Envelope 2 and is heard even when
    /// no key is held, unless an envelope is its modifier.
    #[test]
    fn routing_into_the_vca_is_added_to_the_envelope() {
        let level = |modifier, gate| {
            let cvs = [(cv::VC1LV, 1.0), (cv::CUTOF, 1.0), (cv::VEAMT, 0.5), (cv::E2SUS, 1.0),
                (cv::E1SUS, 1.0), (cv::R1AMT, 1.0)];
            held_level(&cvs, modifier, gate, 1.0)
        };
        assert!(level(0, false) > 0.001, "a constant amount opens the VCA without a key");
        assert_eq!(level(3, false), 0.0, "Envelope 1 as modifier keeps it shut");
    }

    /// "Snarussel" recorded from the hardware falls 14 dB in 200 ms, which a gain proportional to
    /// its Envelope 2 cannot do.
    #[test]
    fn vca_follows_the_square_of_envelope_2() {
        let level = |sustain, amount| {
            let cvs = [(cv::VC1LV, 0.2), (cv::CUTOF, 1.0), (cv::VEAMT, amount), (cv::E2SUS, sustain)];
            held_level(&cvs, 0, true, 0.0)
        };
        let db = |a: f64, b: f64| 20.0 * (a / b).log10();
        let sustain = db(level(0.5, 1.0), level(1.0, 1.0));
        assert!((sustain + 12.0).abs() < 0.7, "half sustain: {sustain:.1} dB");
        let amount = db(level(1.0, 0.5), level(1.0, 1.0));
        assert!((amount + 6.0).abs() < 0.7, "half amount: {amount:.1} dB");
    }

    /// The same recording shows no trace of the two LFOs it routes to the VCA at full amount;
    /// they must ripple its sustain (Envelope 2 at 84, amount 142), not chop it to silence.
    #[test]
    fn full_routing_does_not_chop_the_vca() {
        let level = |lfo1| {
            let cvs = [(cv::VC1LV, 0.5), (cv::CUTOF, 1.0), (cv::VEAMT, 142.0 / 255.0),
                (cv::E2SUS, 84.0 / 255.0), (cv::R1AMT, 1.0)];
            held_level(&cvs, 0, true, lfo1)
        };
        let swing = level(1.0) / level(-1.0);
        assert!(swing > 1.1 && swing < 4.0, "swing {swing:.2}");
    }

    /// A full routing raises "WhaleWatch" (resonance 106) without making the filter whistle, and
    /// still starts the whistle from a setting that is close to it.
    #[test]
    fn full_routing_to_resonance_whistles_only_from_a_high_setting() {
        let level = |resonance, lfo1| {
            let cvs = [(cv::CUTOF, 0.6), (cv::VEAMT, 1.0), (cv::E2SUS, 1.0), (cv::RESON, resonance),
                (cv::R1AMT, 1.0)];
            held_level(&cvs, 2 << 3, true, lfo1) // Destination 5, VCF Reso
        };
        assert!(level(106.0 / 255.0, 1.0) < 1e-3);
        assert!(level(0.7, 0.0) < 1e-3);
        assert!(level(0.7, 1.0) > 1e-2);
    }

    /// Envelope 1 sweeps the filter over the whole cutoff range at full amount and over a quarter
    /// of it at half amount.
    #[test]
    fn filter_envelope_amount_follows_a_square_law() {
        let level = |cutoff, amount| {
            let cvs = [(cv::VC1LV, 0.5), (cv::VEAMT, 1.0), (cv::E2SUS, 1.0), (cv::E1SUS, 1.0),
                (cv::CUTOF, cutoff), (cv::FEAMT, amount)];
            held_level(&cvs, 0, true, 0.0)
        };
        for (amount, cutoff) in [(0.5, 0.25), (1.0, 1.0)] {
            let ratio = level(0.0, amount) / level(cutoff, 0.0);
            assert!((ratio - 1.0).abs() < 0.02, "amount {amount}: {ratio:.3}");
        }
    }

    /// The factory presets play melodies on the self-oscillating filter, and the manual calls it
    /// a sine: full resonance must neither pull it far off pitch nor distort it.
    #[test]
    fn full_resonance_whistle_stays_in_tune_and_close_to_a_sine() {
        let sr = 44_100.0;
        let pi_inv_2x = std::f64::consts::PI / (2.0 * sr);
        let nominal = FILTER_BASE_HZ * 6.6_f64.exp2();
        let probe = |reso: f64| {
            let mut flt = XPoleFilter::new_seeded(42);
            flt.prepare_host_step(6.6, [0.0; 4], 0x0F, reso, pi_inv_2x, sr * 0.425);
            let y: Vec<f64> = (0..176_400)
                .map(|i| flt.step_2x(f64::from(u8::from(i == 0)), 0x0F, 0.0))
                .skip(88_200)
                .collect();
            let hz = y.windows(2).filter(|w| w[0] <= 0.0 && w[1] > 0.0).count() as f64;
            (12.0 * (hz / nominal).log2(), hz, y)
        };
        let (sag, hz, y) = probe(1.0);
        assert!(sag > -3.5, "whistle sags {sag:.2} semitones at full resonance");
        let h3 = dft_mag(&y, 3.0 * hz, 2.0 * sr) / dft_mag(&y, hz, 2.0 * sr);
        assert!(h3 < 0.08, "third harmonic {:.1} dB", 20.0 * h3.log10());
    }
}

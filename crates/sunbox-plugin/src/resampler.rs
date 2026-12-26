//! Zero-allocation stereo cubic Hermite (Catmull-Rom) host sample-rate resampler.
//!
//! Converts the Sunbox emulator's native `44,100 Hz` stereo stream to any DAW host rate
//! with zero-delay pass-through at `44,100 Hz` and 2-sample group delay otherwise.

/// Native audio sample rate produced by the `sunbox-core` worker thread (Hz).
pub const NATIVE_SAMPLE_RATE: f64 = 44_100.0;

/// 4-point stereo cubic Hermite resampler (strictly allocation-free in audio `process()`).
#[derive(Debug, Clone)]
pub struct CubicHermiteResampler {
    host_rate: f64,
    passthrough: bool,
    step: f64,
    phase: f64,
    hist_l: [f32; 4],
    hist_r: [f32; 4],
    primed: bool,
}

impl CubicHermiteResampler {
    #[must_use]
    pub fn new(host_rate: f64) -> Self {
        let mut r = Self {
            host_rate: NATIVE_SAMPLE_RATE,
            passthrough: true,
            step: 1.0,
            phase: 0.0,
            hist_l: [0.0; 4],
            hist_r: [0.0; 4],
            primed: false,
        };
        r.set_host_rate(host_rate);
        r
    }

    /// Updates the DAW host sample rate and resets interpolation state.
    pub fn set_host_rate(&mut self, host_rate: f64) {
        let hr = host_rate.max(8_000.0);
        self.host_rate = hr;
        self.passthrough = (hr - NATIVE_SAMPLE_RATE).abs() < 0.5;
        self.step = NATIVE_SAMPLE_RATE / hr;
        self.reset();
    }

    /// Clears the 4-point history buffer without allocating.
    pub fn reset(&mut self) {
        self.phase = 0.0;
        self.hist_l = [0.0; 4];
        self.hist_r = [0.0; 4];
        self.primed = false;
    }

    /// Algorithmic resampling latency in host samples (for DAW PDC reporting).
    #[must_use]
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    pub fn latency_samples(&self) -> u32 {
        if self.passthrough {
            0
        } else {
            (2.0 * (self.host_rate / NATIVE_SAMPLE_RATE)).round() as u32
        }
    }

    /// Duration of `native` frames in host samples.
    #[must_use]
    #[allow(
        clippy::cast_possible_truncation,
        clippy::cast_precision_loss,
        clippy::cast_sign_loss
    )]
    pub fn host_samples(&self, native: usize) -> u32 {
        (native as f64 / self.step).round() as u32
    }

    /// Produces one stereo output frame at `host_rate`, pulling native `44,100 Hz` frames
    /// from `pull_native` as needed. Returns `((l, r), underran)`.
    #[inline]
    pub fn next_frame<F>(&mut self, mut pull_native: F) -> ((f32, f32), bool)
    where
        F: FnMut() -> Option<(f32, f32)>,
    {
        if self.passthrough {
            return match pull_native() {
                Some(pair) => (pair, false),
                None => ((0.0, 0.0), true),
            };
        }

        let mut underran = false;
        if !self.primed {
            for i in 0..4 {
                if let Some((l, r)) = pull_native() {
                    self.hist_l[i] = l;
                    self.hist_r[i] = r;
                } else {
                    underran = true;
                }
            }
            self.primed = true;
        }

        while self.phase >= 1.0 {
            self.phase -= 1.0;
            self.hist_l.rotate_left(1);
            self.hist_r.rotate_left(1);
            if let Some((l, r)) = pull_native() {
                self.hist_l[3] = l;
                self.hist_r[3] = r;
            } else {
                self.hist_l[3] = self.hist_l[2];
                self.hist_r[3] = self.hist_r[2];
                underran = true;
            }
        }

        #[allow(clippy::cast_possible_truncation)]
        let t = self.phase as f32;
        let out_l = hermite4(
            self.hist_l[0],
            self.hist_l[1],
            self.hist_l[2],
            self.hist_l[3],
            t,
        );
        let out_r = hermite4(
            self.hist_r[0],
            self.hist_r[1],
            self.hist_r[2],
            self.hist_r[3],
            t,
        );
        self.phase += self.step;
        ((out_l, out_r), underran)
    }
}

/// 4-point Catmull-Rom / cubic Hermite interpolation at fractional offset `t ∈ [0, 1)`.
#[inline]
fn hermite4(y0: f32, y1: f32, y2: f32, y3: f32, t: f32) -> f32 {
    let c0 = y1;
    let c1 = 0.5 * (y2 - y0);
    let c2 = y0 - 2.5 * y1 + 2.0 * y2 - 0.5 * y3;
    let c3 = 0.5 * (y3 - y0) + 1.5 * (y1 - y2);
    ((c3 * t + c2) * t + c1) * t + c0
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn passthrough_at_native_rate_is_exact() {
        let mut rs = CubicHermiteResampler::new(NATIVE_SAMPLE_RATE);
        assert_eq!(rs.latency_samples(), 0);
        let src = [(0.25f32, -0.5f32), (0.75, 0.125)];
        let mut idx = 0;
        for &expected in &src {
            let (out, u) = rs.next_frame(|| {
                let s = src.get(idx).copied();
                idx += 1;
                s
            });
            assert!(!u);
            assert_eq!(out, expected);
        }
    }

    #[test]
    #[allow(clippy::cast_possible_truncation, clippy::cast_precision_loss)]
    fn resamples_44k1_sine_to_48k_cleanly() {
        let mut rs = CubicHermiteResampler::new(48_000.0);
        assert!(rs.latency_samples() >= 2);
        let freq = 440.0_f64;
        let mut n_in = 0usize;
        let mut out = Vec::with_capacity(480);
        for _ in 0..480 {
            let ((l, r), u) = rs.next_frame(|| {
                let s = (std::f64::consts::TAU * freq * (n_in as f64) / NATIVE_SAMPLE_RATE).sin()
                    as f32;
                n_in += 1;
                Some((s, -s))
            });
            assert!(!u);
            assert!((l + r).abs() < 1e-5);
            out.push(l);
        }
        let rms = (out.iter().map(|&x| x * x).sum::<f32>() / out.len() as f32).sqrt();
        assert!(
            (rms - std::f32::consts::FRAC_1_SQRT_2).abs() < 0.03,
            "rms={rms}"
        );
    }
}

//! Live audio-reactive `ANALYZER` tab (Spectrum + L/R Level Meters + Triggered Oscilloscope +
//! Stereo Correlation), built directly on **`zerosize-ui`** (`https://github.com/zerosize-audio/ui`)
//! so it automatically adapts to `Skin::STUDIO`, `Skin::BLUEPRINT`, `Skin::SILVER`, or any custom
//! `Skin::from_hex(...)`.

#![allow(
    clippy::cast_possible_truncation,
    clippy::cast_precision_loss,
    clippy::cast_sign_loss,
    clippy::cast_possible_wrap,
    clippy::if_not_else,
    clippy::many_single_char_names,
    clippy::needless_range_loop,
    clippy::similar_names,
    clippy::too_many_lines
)]

use std::f32::consts::PI;

use nih_plug_egui::egui::{
    self, Align2, Color32, CornerRadius, Mesh, Rect, Shape, Stroke, StrokeKind, UiBuilder, pos2,
    vec2,
};
use zerosize_ui::{
    Button, Capsule, Label, Readout, Segment, Skin, Type, metrics, paint_tracked, rule,
    tracked_width,
};

use crate::engine::{ANALYZER_RING_LEN, AnalyzerRing};

const NFFT: usize = 4096;
const HALF_FFT: usize = NFFT / 2 + 1;
const NPTS: usize = 220;
const SCOPE_SPAN: usize = 640;
const SCOPE_DRAW_PTS: usize = 500;
const DB_TOP: f32 = -6.0;
const DB_BOT: f32 = -84.0;

/// Standard ISO 31-band 1/3-octave center frequencies (20 Hz .. 20 kHz).
const OCT3_FREQS: [f32; 31] = [
    20.0, 25.0, 31.5, 40.0, 50.0, 63.0, 80.0, 100.0, 125.0, 160.0, 200.0, 250.0, 315.0, 400.0,
    500.0, 630.0, 800.0, 1000.0, 1250.0, 1600.0, 2000.0, 2500.0, 3150.0, 4000.0, 5000.0, 6300.0,
    8000.0, 10000.0, 12500.0, 16000.0, 20000.0,
];

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum SpectrumMode {
    ThirdOct,
    Fft,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum InputChannel {
    MonoSum,
    Left,
    Right,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum TriggerEdge {
    Rising,
    Falling,
}

/// Precomputed radix-2 Cooley-Tukey FFT tables for `NFFT = 4096` (zero allocations per frame).
struct Fft4096 {
    bitrev: [u16; NFFT],
    tw_re: Vec<f32>,
    tw_im: Vec<f32>,
    hann: [f32; NFFT],
}

impl Fft4096 {
    fn new() -> Self {
        let mut bitrev = [0u16; NFFT];
        let bits = NFFT.trailing_zeros();
        for (i, slot) in bitrev.iter_mut().enumerate() {
            *slot = (i.reverse_bits() >> (usize::BITS - bits)) as u16;
        }
        let mut tw_re = Vec::with_capacity(NFFT);
        let mut tw_im = Vec::with_capacity(NFFT);
        let mut half = 1usize;
        while half < NFFT {
            let step = -PI / (half as f32);
            for k in 0..half {
                let ang = step * (k as f32);
                tw_re.push(ang.cos());
                tw_im.push(ang.sin());
            }
            half <<= 1;
        }
        let mut hann = [0.0f32; NFFT];
        let denom = (NFFT - 1) as f32;
        for (i, w) in hann.iter_mut().enumerate() {
            *w = 0.5 - 0.5 * (2.0 * PI * (i as f32) / denom).cos();
        }
        Self {
            bitrev,
            tw_re,
            tw_im,
            hann,
        }
    }

    /// Computes power spectrum `|RFFT(seg * hann) / (NFFT / 4)|^2` into `power[0..HALF_FFT]`.
    fn power_spectrum(
        &self,
        input: &[f32; NFFT],
        re: &mut [f32; NFFT],
        im: &mut [f32; NFFT],
        power: &mut [f32; HALF_FFT],
    ) {
        for i in 0..NFFT {
            let j = self.bitrev[i] as usize;
            re[j] = input[i] * self.hann[i];
            im[j] = 0.0;
        }
        let mut half = 1usize;
        let mut tw_off = 0usize;
        while half < NFFT {
            let step = half << 1;
            for base in (0..NFFT).step_by(step) {
                for k in 0..half {
                    let wr = self.tw_re[tw_off + k];
                    let wi = self.tw_im[tw_off + k];
                    let i0 = base + k;
                    let i1 = i0 + half;
                    let tr = wr * re[i1] - wi * im[i1];
                    let ti = wr * im[i1] + wi * re[i1];
                    re[i1] = re[i0] - tr;
                    im[i1] = im[i0] - ti;
                    re[i0] += tr;
                    im[i0] += ti;
                }
            }
            tw_off += half;
            half = step;
        }
        let inv_scale = 4.0 / (NFFT as f32);
        let inv_scale2 = inv_scale * inv_scale;
        for k in 0..HALF_FFT {
            power[k] = (re[k] * re[k] + im[k] * im[k]) * inv_scale2;
        }
    }
}

pub struct AnalyzerState {
    pub mode: SpectrumMode,
    pub channel: InputChannel,
    pub trigger: TriggerEdge,
    pub frozen: bool,

    fft: Fft4096,
    f_at: [f32; NPTS],

    // Pre-allocated scratch buffers (zero per-frame heap allocations)
    snap_l: Vec<f32>,
    snap_r: Vec<f32>,
    mono: Vec<f32>,
    fft_in: [f32; NFFT],
    fft_re: [f32; NFFT],
    fft_im: [f32; NFFT],
    power: [f32; HALF_FFT],

    // Live smoothed display state
    spec: [f32; NPTS],
    hold: [f32; NPTS],
    oct3: [f32; 31],
    oct3_hold: [f32; 31],
    lv: [f32; 2],
    pk: [f32; 2],
    rms_disp: f32,
    corr: f32,
    scope_amp: f32,
    scope_wave: [f32; SCOPE_SPAN],
    scope_trig_frac: f32,
    dom_freq_idx: Option<usize>,
    sample_rate: f32,
    initialized: bool,
}

impl Default for AnalyzerState {
    fn default() -> Self {
        Self::new()
    }
}

impl AnalyzerState {
    #[must_use]
    pub fn new() -> Self {
        let mut f_at = [0.0f32; NPTS];
        for (i, slot) in f_at.iter_mut().enumerate() {
            let t = i as f32 / (NPTS - 1) as f32;
            *slot = 20.0 * 1000.0_f32.powf(t);
        }
        Self {
            mode: SpectrumMode::Fft,
            channel: InputChannel::MonoSum,
            trigger: TriggerEdge::Rising,
            frozen: false,
            fft: Fft4096::new(),
            f_at,
            snap_l: vec![0.0; ANALYZER_RING_LEN],
            snap_r: vec![0.0; ANALYZER_RING_LEN],
            mono: vec![0.0; ANALYZER_RING_LEN],
            fft_in: [0.0; NFFT],
            fft_re: [0.0; NFFT],
            fft_im: [0.0; NFFT],
            power: [0.0; HALF_FFT],
            spec: [DB_BOT; NPTS],
            hold: [DB_BOT; NPTS],
            oct3: [DB_BOT; 31],
            oct3_hold: [DB_BOT; 31],
            lv: [-90.0; 2],
            pk: [-90.0; 2],
            rms_disp: -90.0,
            corr: 1.0,
            scope_amp: 0.25,
            scope_wave: [0.0; SCOPE_SPAN],
            scope_trig_frac: 0.25,
            dom_freq_idx: None,
            sample_rate: 44_100.0,
            initialized: false,
        }
    }

    pub fn reset_peaks(&mut self) {
        self.hold.fill(DB_BOT);
        self.oct3_hold.fill(DB_BOT);
        self.pk = [-90.0; 2];
    }

    /// Pull latest stereo audio from the lock-free ring and advance one display frame (~60 fps).
    pub fn update_from_ring(&mut self, ring: &AnalyzerRing) {
        self.sample_rate = ring.sample_rate();
        if self.frozen {
            return;
        }
        ring.snapshot_latest(&mut self.snap_l, &mut self.snap_r);
        self.process_buffers(self.sample_rate);
    }

    /// Pure DSP step operating on `self.snap_l` / `self.snap_r` (directly unit-testable).
    pub fn process_buffers(&mut self, sr: f32) {
        self.sample_rate = sr.max(8_000.0);
        let n = self.snap_l.len();
        for i in 0..n {
            self.mono[i] = match self.channel {
                InputChannel::MonoSum => 0.5 * (self.snap_l[i] + self.snap_r[i]),
                InputChannel::Left => self.snap_l[i],
                InputChannel::Right => self.snap_r[i],
            };
        }

        // 1. 4096-point Hann FFT on the latest 4096 samples
        self.fft_in.copy_from_slice(&self.mono[n - NFFT..n]);
        self.fft.power_spectrum(
            &self.fft_in,
            &mut self.fft_re,
            &mut self.fft_im,
            &mut self.power,
        );

        let bin_hz = self.sample_rate / (NFFT as f32);
        let oct_lo_mul = 2.0_f32.powf(-1.0 / 7.0);
        let oct_hi_mul = 2.0_f32.powf(1.0 / 7.0);

        // 220 log-spaced display points with ±1/7-octave power average + +3 dB/oct tilt
        let mut raw_db = [DB_BOT; NPTS];
        for i in 0..NPTS {
            let f = self.f_at[i];
            let p = band_power(&self.power, bin_hz, f, f * oct_lo_mul, f * oct_hi_mul);
            let tilt = 3.0 * (f / 1000.0).log2();
            raw_db[i] = 10.0 * (p + 1e-12).log10() + tilt;
        }
        // 7-tap moving average across display points (edge-padded)
        let mut smooth_db = [DB_BOT; NPTS];
        for i in 0..NPTS {
            let mut sum = 0.0f32;
            for k in -3..=3 {
                let idx = (i as isize + k).clamp(0, (NPTS - 1) as isize) as usize;
                sum += raw_db[idx];
            }
            smooth_db[i] = sum / 7.0;
        }

        // 31-band 1/3-octave spectrum (±1/6 oct around each ISO center frequency)
        let oct3_lo_mul = 2.0_f32.powf(-1.0 / 6.0);
        let oct3_hi_mul = 2.0_f32.powf(1.0 / 6.0);
        let mut raw_oct3 = [DB_BOT; 31];
        for (b, &fc) in OCT3_FREQS.iter().enumerate() {
            let p = band_power(&self.power, bin_hz, fc, fc * oct3_lo_mul, fc * oct3_hi_mul);
            let tilt = 3.0 * (fc / 1000.0).log2();
            raw_oct3[b] = 10.0 * (p + 1e-12).log10() + tilt;
        }

        // Spectrum ballistics: rise 65%, fall 18%, peak-hold -0.35 dB/frame
        if !self.initialized {
            self.spec = smooth_db;
            self.hold = smooth_db;
            self.oct3 = raw_oct3;
            self.oct3_hold = raw_oct3;
        } else {
            for i in 0..NPTS {
                let cur = self.spec[i];
                let d = smooth_db[i] - cur;
                self.spec[i] = if d > 0.0 {
                    cur + 0.65 * d
                } else {
                    cur + 0.18 * d
                };
                self.hold[i] = (self.hold[i] - 0.35).max(self.spec[i]);
            }
            for b in 0..31 {
                let cur = self.oct3[b];
                let d = raw_oct3[b] - cur;
                self.oct3[b] = if d > 0.0 {
                    cur + 0.65 * d
                } else {
                    cur + 0.18 * d
                };
                self.oct3_hold[b] = (self.oct3_hold[b] - 0.35).max(self.oct3[b]);
            }
        }

        // Dominant frequency in 40 Hz .. 12 kHz
        let mut best_idx = None;
        let mut best_val = DB_BOT + 12.0;
        for i in 0..NPTS {
            let f = self.f_at[i];
            if f > 40.0 && f < 12_000.0 && self.spec[i] > best_val {
                best_val = self.spec[i];
                best_idx = Some(i);
            }
        }
        self.dom_freq_idx = best_idx;

        // 2. L/R level meters (latest 800 samples)
        let meter_n = 800usize.min(n);
        let l_slice = &self.snap_l[n - meter_n..n];
        let r_slice = &self.snap_r[n - meter_n..n];
        for (c, sl) in [l_slice, r_slice].iter().enumerate() {
            let lv = rms_db(sl);
            let pk = peak_db(sl);
            if !self.initialized {
                self.lv[c] = lv;
                self.pk[c] = pk;
            } else {
                self.lv[c] = if lv > self.lv[c] {
                    lv
                } else {
                    self.lv[c] + 0.12 * (lv - self.lv[c])
                };
                self.pk[c] = if pk > self.pk[c] {
                    pk
                } else {
                    self.pk[c] - 0.4
                };
            }
        }

        // Subtitle RMS (200 ms, smoothed 0.9 / 0.1) & stereo correlation (200 ms, smoothed 0.92 / 0.08)
        let win_200ms = ((self.sample_rate * 0.2).round() as usize).clamp(512, n);
        let rms_all = rms_db(&self.mono[n - win_200ms..n]);
        let corr = stereo_correlation(
            &self.snap_l[n - win_200ms..n],
            &self.snap_r[n - win_200ms..n],
        );
        if !self.initialized {
            self.rms_disp = rms_all;
            self.corr = corr;
        } else {
            self.rms_disp = self.rms_disp * 0.9 + rms_all * 0.1;
            self.corr = self.corr * 0.92 + corr * 0.08;
        }

        // 3. Triggered oscilloscope (640 samples, 24-tap LP trigger finder, 9-tap trace smoothing)
        let look_len = 2400usize.min(n - SCOPE_SPAN);
        let look_start = n - SCOPE_SPAN - look_len + SCOPE_SPAN / 4;
        let look_end = (look_start + look_len).min(n - (SCOPE_SPAN * 3) / 4);
        let look_n = look_end.saturating_sub(look_start);
        let mut trig = n.saturating_sub(SCOPE_SPAN);
        if look_n > 32 {
            let mut lp = [0.0f32; 2400];
            let mut acc = 0.0f32;
            for i in 0..look_n {
                acc += self.mono[look_start + i];
                if i >= 24 {
                    acc -= self.mono[look_start + i - 24];
                }
                lp[i] = acc / (i + 1).min(24) as f32;
            }
            let target = look_n / 2;
            let mut best_dist = usize::MAX;
            for i in 1..look_n {
                let crossed = match self.trigger {
                    TriggerEdge::Rising => lp[i - 1] <= 0.0 && lp[i] > 0.0,
                    TriggerEdge::Falling => lp[i - 1] >= 0.0 && lp[i] < 0.0,
                };
                if crossed {
                    let dist = i.abs_diff(target);
                    if dist < best_dist {
                        best_dist = dist;
                        trig = look_start + i;
                    }
                }
            }
        }
        let a0 = trig.saturating_sub(SCOPE_SPAN / 4).min(n - SCOPE_SPAN);
        let mut max_abs = 0.0f32;
        for i in 0..SCOPE_SPAN {
            let center = a0 + i;
            let lo = center.saturating_sub(4);
            let hi = (center + 4).min(n - 1);
            let mut sum = 0.0f32;
            for k in lo..=hi {
                sum += self.mono[k];
            }
            let v = sum / (hi - lo + 1) as f32;
            self.scope_wave[i] = v;
            max_abs = max_abs.max(v.abs());
        }
        let amp = (max_abs * 1.15).max(0.25);
        self.scope_amp = if !self.initialized {
            amp
        } else {
            amp.max(self.scope_amp * 0.97)
        };
        self.scope_trig_frac =
            ((trig.saturating_sub(a0)) as f32 / (SCOPE_SPAN as f32)).clamp(0.0, 1.0);
        self.initialized = true;
    }

    /// Paint the complete `ANALYZER` page inside `plate` using `zerosize-ui` widgets and `Skin`.
    pub fn show(&mut self, ui: &mut egui::Ui, plate: Rect, ring: &AnalyzerRing) {
        self.update_from_ring(ring);

        let skin = Skin::current(ui.ctx());
        let x0 = plate.left() + metrics::SPACE_10;
        let x1 = plate.right() - metrics::SPACE_10;

        let at = |ui: &mut egui::Ui, rect: Rect, add: Box<dyn FnOnce(&mut egui::Ui)>| {
            ui.scope_builder(UiBuilder::new().max_rect(rect), add);
        };

        // Top Control Row: Mode (1/3-OCT | FFT) · Channel (IN: L+R | L | R) · SR · Reset · LIVE/HOLD
        let mut mode_idx = match self.mode {
            SpectrumMode::ThirdOct => 0,
            SpectrumMode::Fft => 1,
        };
        ui.scope_builder(
            UiBuilder::new().max_rect(Rect::from_min_size(pos2(x0, 78.0), vec2(220.0, 36.0))),
            |ui| {
                if ui
                    .add(Segment::new(&mut mode_idx, &["1/3-OCT", "FFT"]))
                    .changed()
                {
                    self.mode = if mode_idx == 0 {
                        SpectrumMode::ThirdOct
                    } else {
                        SpectrumMode::Fft
                    };
                }
            },
        );

        let mut ch_idx = match self.channel {
            InputChannel::MonoSum => 0,
            InputChannel::Left => 1,
            InputChannel::Right => 2,
        };
        ui.scope_builder(
            UiBuilder::new().max_rect(Rect::from_min_size(
                pos2(x0 + 232.0, 78.0),
                vec2(240.0, 36.0),
            )),
            |ui| {
                if ui
                    .add(Segment::new(&mut ch_idx, &["L+R", "L", "R"]).caption("IN"))
                    .changed()
                {
                    self.channel = match ch_idx {
                        1 => InputChannel::Left,
                        2 => InputChannel::Right,
                        _ => InputChannel::MonoSum,
                    };
                }
            },
        );

        let sr_khz = self.sample_rate / 1000.0;
        let sr_txt = if (sr_khz - sr_khz.round()).abs() < 0.05 {
            format!("{sr_khz:.0}K")
        } else {
            format!("{sr_khz:.1}K")
        };
        ui.scope_builder(
            UiBuilder::new().max_rect(Rect::from_min_size(
                pos2(x0 + 496.0, 82.0),
                vec2(140.0, 28.0),
            )),
            |ui| {
                ui.add(Readout::new("SR", &sr_txt));
            },
        );

        let mut live = !self.frozen;
        let live_lbl = if live { "LIVE" } else { "HOLD" };
        ui.scope_builder(
            UiBuilder::new()
                .max_rect(Rect::from_min_max(pos2(x1 - 300.0, 76.0), pos2(x1, 114.0)))
                .layout(egui::Layout::right_to_left(egui::Align::Center)),
            |ui| {
                ui.spacing_mut().item_spacing.x = metrics::SPACE_3;
                if ui.add(Capsule::new(&mut live, live_lbl)).changed() {
                    self.frozen = !live;
                }
                if ui.add(Button::new("RESET PEAKS")).clicked() {
                    self.reset_peaks();
                }
            },
        );

        // Title + live DSP readout subtitle
        let pk_all = self.pk[0].max(self.pk[1]);
        let mode_str = match self.mode {
            SpectrumMode::Fft => "FFT 4096 · HANN",
            SpectrumMode::ThirdOct => "1/3-OCT 31-BAND · HANN",
        };
        let sub = format!(
            "{mode_str} · RMS {:.1} DB · PEAK {:.1}",
            self.rms_disp.max(-90.0),
            pk_all.max(-90.0)
        );
        at(
            ui,
            Rect::from_min_size(pos2(x0, 122.0), vec2(680.0, 68.0)),
            Box::new(move |ui| {
                ui.add(Label::title("SPECTRUM").style(Type::TITLE.sized(36.0)));
                ui.add(Label::sub(&sub));
            }),
        );

        // Spectrum Plot (20 Hz .. 20 kHz log, -84 .. -6 dB)
        let sp_r = Rect::from_min_max(pos2(x0, 204.0), pos2(x1, 408.0));
        let p = ui.painter();
        p.rect_stroke(
            sp_r,
            CornerRadius::same(metrics::RADIUS_MD),
            Stroke::new(metrics::STROKE_HAIR, skin.line_hi()),
            StrokeKind::Inside,
        );
        let inner = sp_r.shrink2(vec2(6.0, 8.0));
        draw_dot_grid(p, inner, 25, 5, skin.grid());

        let ymap = |db: f32| -> f32 {
            let t = ((db.clamp(DB_BOT, DB_TOP) - DB_BOT) / (DB_TOP - DB_BOT)).clamp(0.0, 1.0);
            inner.max.y - t * inner.height()
        };

        for &db in &[-6.0f32, -24.0, -48.0, -72.0] {
            let y = ymap(db);
            let y_lbl = if db > -10.0 { y + 7.0 } else { y - 5.0 };
            paint_tracked(
                p,
                pos2(inner.min.x + 6.0, y_lbl),
                Align2::LEFT_CENTER,
                &format!("{db:.0}"),
                Type::SUBLABEL.sized(9.5),
                skin.ink_3(),
            );
        }

        let fill_col =
            Color32::from_rgba_unmultiplied(skin.ink.r(), skin.ink.g(), skin.ink.b(), 20);
        match self.mode {
            SpectrumMode::Fft => {
                let mut pts = Vec::with_capacity(NPTS);
                let mut hold_pts = Vec::with_capacity(NPTS);
                for i in 0..NPTS {
                    let x = inner.min.x + inner.width() * (i as f32 / (NPTS - 1) as f32);
                    pts.push(pos2(x, ymap(self.spec[i])));
                    hold_pts.push(pos2(x, ymap(self.hold[i])));
                }
                let mut mesh = Mesh::default();
                for w in pts.windows(2) {
                    let (p0, p1) = (w[0], w[1]);
                    let (b0, b1) = (pos2(p0.x, inner.max.y), pos2(p1.x, inner.max.y));
                    let base = mesh.vertices.len() as u32;
                    for q in [p0, p1, b1, b0] {
                        mesh.colored_vertex(q, fill_col);
                    }
                    mesh.add_triangle(base, base + 1, base + 2);
                    mesh.add_triangle(base, base + 2, base + 3);
                }
                p.add(Shape::mesh(mesh));
                p.add(Shape::line(hold_pts, Stroke::new(1.0_f32, skin.ink_3())));
                p.add(Shape::line(pts, Stroke::new(2.0_f32, skin.ink)));
            }
            SpectrumMode::ThirdOct => {
                let bw = inner.width() / 31.0;
                let bar_fill =
                    Color32::from_rgba_unmultiplied(skin.ink.r(), skin.ink.g(), skin.ink.b(), 36);
                for b in 0..31 {
                    let bx0 = inner.min.x + b as f32 * bw + 3.0;
                    let bx1 = inner.min.x + (b + 1) as f32 * bw - 3.0;
                    let y = ymap(self.oct3[b]);
                    let yh = ymap(self.oct3_hold[b]);
                    let bar = Rect::from_min_max(pos2(bx0, y), pos2(bx1, inner.max.y));
                    p.rect_filled(bar, CornerRadius::same(1), bar_fill);
                    p.rect_stroke(
                        bar,
                        CornerRadius::same(1),
                        Stroke::new(1.0_f32, skin.line_hi()),
                        StrokeKind::Inside,
                    );
                    p.line_segment([pos2(bx0, y), pos2(bx1, y)], Stroke::new(2.0_f32, skin.ink));
                    p.line_segment(
                        [pos2(bx0, yh), pos2(bx1, yh)],
                        Stroke::new(1.6_f32, skin.accent),
                    );
                }
            }
        }

        // Dominant frequency dashed marker + accent label (40 Hz .. 12 kHz)
        if let Some(j) = self.dom_freq_idx {
            let fx = inner.min.x + inner.width() * (j as f32 / (NPTS - 1) as f32);
            draw_dashed_v(p, fx, inner.min.y - 4.0, inner.max.y + 4.0, skin.line_hi());
            let fr = self.f_at[j];
            let lab = if fr >= 1000.0 {
                format!("{:.1}K", fr / 1000.0)
            } else {
                format!("{fr:.0} HZ")
            };
            let right_side = fx < inner.max.x - 90.0;
            paint_tracked(
                p,
                pos2(fx + if right_side { 8.0 } else { -8.0 }, sp_r.min.y - 12.0),
                if right_side {
                    Align2::LEFT_CENTER
                } else {
                    Align2::RIGHT_CENTER
                },
                &lab,
                Type::SUBLABEL,
                skin.accent,
            );
        }

        // Log frequency axis labels
        for &(f, lab, align) in &[
            (20.0f32, "20 HZ", Align2::LEFT_CENTER),
            (50.0, "50", Align2::CENTER_CENTER),
            (100.0, "100", Align2::CENTER_CENTER),
            (200.0, "200", Align2::CENTER_CENTER),
            (500.0, "500", Align2::CENTER_CENTER),
            (1000.0, "1K", Align2::CENTER_CENTER),
            (2000.0, "2K", Align2::CENTER_CENTER),
            (5000.0, "5K", Align2::CENTER_CENTER),
            (10000.0, "10K", Align2::CENTER_CENTER),
            (20000.0, "20K", Align2::RIGHT_CENTER),
        ] {
            let x = inner.min.x + inner.width() * (f / 20.0).log10() / 3.0;
            paint_tracked(
                p,
                pos2(x, sp_r.max.y + 15.0),
                align,
                lab,
                Type::SUBLABEL,
                skin.ink_2(),
            );
        }

        // L / R Level Meters (exponent 1.6 scale, peak dot turns accent above -6 dB)
        let mx0 = x0 + 36.0;
        let mx1 = x1 - 86.0;
        for (c, y, ch_lbl) in [(0usize, 468.0, "L"), (1usize, 504.0, "R")] {
            paint_tracked(
                p,
                pos2(x0, y),
                Align2::LEFT_CENTER,
                ch_lbl,
                Type::CAPTION,
                skin.ink,
            );
            p.line_segment(
                [pos2(mx0, y), pos2(mx1, y)],
                Stroke::new(2.0_f32, skin.line()),
            );
            let xl = meter_x(self.lv[c], mx0, mx1);
            if xl > mx0 + 1.0 {
                p.line_segment([pos2(mx0, y), pos2(xl, y)], Stroke::new(4.5_f32, skin.ink));
            }
            let xp = meter_x(self.pk[c], mx0, mx1);
            let pcol = if self.pk[c] > -6.0 {
                skin.accent
            } else {
                skin.ink
            };
            p.circle_filled(pos2(xp, y), 4.5, pcol);
            paint_tracked(
                p,
                pos2(x1, y),
                Align2::RIGHT_CENTER,
                &format!("{:5.1} DB", self.lv[c].max(-90.0)),
                Type::VALUE_SM.sized(11.5),
                skin.ink_2(),
            );
        }
        for &(db, lab) in &[
            (-60.0f32, "-60"),
            (-40.0, "-40"),
            (-24.0, "-24"),
            (-12.0, "-12"),
            (-6.0, "-6"),
            (0.0, "0"),
        ] {
            let x = meter_x(db, mx0, mx1);
            p.line_segment(
                [pos2(x, 522.0), pos2(x, 528.0)],
                Stroke::new(1.0_f32, skin.ink_3()),
            );
            paint_tracked(
                p,
                pos2(x, 540.0),
                Align2::CENTER_CENTER,
                lab,
                Type::SUBLABEL.sized(10.0),
                skin.ink_3(),
            );
        }

        ui.scope_builder(
            UiBuilder::new().max_rect(Rect::from_min_max(pos2(x0, 560.0), pos2(x1, 562.0))),
            rule,
        );

        // Triggered Oscilloscope section
        let span_ms = (SCOPE_SPAN as f32 / self.sample_rate) * 1000.0;
        let p = ui.painter();
        paint_tracked(
            p,
            pos2(x0, 582.0),
            Align2::LEFT_CENTER,
            "OSCILLOSCOPE",
            Type::CAPTION,
            skin.ink,
        );
        paint_tracked(
            p,
            pos2(x1, 582.0),
            Align2::RIGHT_CENTER,
            &format!("{span_ms:.1} MS"),
            Type::SUBLABEL,
            skin.ink_3(),
        );

        let sc_r = Rect::from_min_max(pos2(x0, 604.0), pos2(x1, 790.0));
        p.rect_stroke(
            sc_r,
            CornerRadius::same(metrics::RADIUS_MD),
            Stroke::new(metrics::STROKE_HAIR, skin.line_hi()),
            StrokeKind::Inside,
        );
        let sc_in = sc_r.shrink2(vec2(6.0, 8.0));
        draw_dot_grid(p, sc_in, 25, 3, skin.grid());
        let mid = sc_in.center().y;
        p.line_segment(
            [pos2(sc_in.min.x, mid), pos2(sc_in.max.x, mid)],
            Stroke::new(1.0_f32, skin.line()),
        );

        let half = sc_in.height() * 0.5 - 4.0;
        let inv_amp = 1.0 / self.scope_amp.max(0.25);
        let mut wpts = Vec::with_capacity(SCOPE_DRAW_PTS);
        for i in 0..SCOPE_DRAW_PTS {
            let t = i as f32 / (SCOPE_DRAW_PTS - 1) as f32;
            let s_idx = ((t * (SCOPE_SPAN - 1) as f32).round() as usize).min(SCOPE_SPAN - 1);
            let y = mid - (self.scope_wave[s_idx] * inv_amp).clamp(-1.0, 1.0) * half;
            wpts.push(pos2(sc_in.min.x + t * sc_in.width(), y));
        }
        p.add(Shape::line(wpts, Stroke::new(2.0_f32, skin.ink)));

        let tx = sc_in.min.x + self.scope_trig_frac * sc_in.width();
        p.circle_filled(pos2(tx, mid), 4.0, skin.accent);

        // Bottom Scope Controls & Stereo Correlation Footer
        let fy = 826.0;
        let mut trig_idx = match self.trigger {
            TriggerEdge::Rising => 0,
            TriggerEdge::Falling => 1,
        };
        ui.scope_builder(
            UiBuilder::new().max_rect(Rect::from_min_size(pos2(x0, fy - 14.0), vec2(260.0, 32.0))),
            |ui| {
                if ui
                    .add(Segment::new(&mut trig_idx, &["RISE", "FALL"]).caption("TRIG"))
                    .changed()
                {
                    self.trigger = if trig_idx == 0 {
                        TriggerEdge::Rising
                    } else {
                        TriggerEdge::Falling
                    };
                }
            },
        );

        let p = ui.painter();
        let corr = self.corr;
        let corr_r = Rect::from_min_size(pos2(x0 + 372.0, fy - 5.0), vec2(180.0, 10.0));
        paint_tracked(
            p,
            pos2(x0 + 312.0, fy),
            Align2::LEFT_CENTER,
            "PHASE",
            Type::SUBLABEL,
            skin.ink_3(),
        );
        p.rect_stroke(
            corr_r,
            CornerRadius::same(metrics::RADIUS_SM),
            Stroke::new(1.0_f32, skin.line_hi()),
            StrokeKind::Inside,
        );
        let cx_mid = corr_r.center().x;
        p.line_segment(
            [pos2(cx_mid, corr_r.min.y), pos2(cx_mid, corr_r.max.y)],
            Stroke::new(1.0_f32, skin.ink_3()),
        );
        let cx_val = cx_mid + corr.clamp(-1.0, 1.0) * (corr_r.width() * 0.5);
        let corr_col = if corr < 0.0 { skin.accent } else { skin.ink };
        let fill_c = Rect::from_min_max(
            pos2(cx_mid.min(cx_val), corr_r.min.y + 1.5),
            pos2(cx_mid.max(cx_val), corr_r.max.y - 1.5),
        );
        p.rect_filled(fill_c, CornerRadius::same(1), corr_col);
        p.circle_filled(pos2(cx_val, corr_r.center().y), 3.5, corr_col);

        let cells = [
            ("L", format!("{:.1}", self.lv[0].max(-90.0))),
            ("R", format!("{:.1}", self.lv[1].max(-90.0))),
            ("CORR", format!("{corr:+.2}")),
        ];
        let mut rx = x1 - 456.0;
        for (lab, val) in &cells {
            let lw = tracked_width(p, Type::SUBLABEL, lab);
            paint_tracked(
                p,
                pos2(rx, fy),
                Align2::LEFT_CENTER,
                lab,
                Type::SUBLABEL,
                skin.ink_3(),
            );
            paint_tracked(
                p,
                pos2(rx + lw + 12.0, fy),
                Align2::LEFT_CENTER,
                val,
                Type::VALUE_SM,
                if *lab == "CORR" && corr < 0.0 {
                    skin.accent
                } else {
                    skin.ink
                },
            );
            rx += lw + 12.0 + 104.0;
        }
    }
}

fn draw_dot_grid(painter: &egui::Painter, rect: Rect, cols: usize, rows: usize, color: Color32) {
    let cols = cols.max(2);
    let rows = rows.max(2);
    for r in 0..rows {
        let y = rect.top() + rect.height() * (r as f32 / (rows - 1) as f32);
        for c in 0..cols {
            let x = rect.left() + rect.width() * (c as f32 / (cols - 1) as f32);
            painter.circle_filled(pos2(x, y), 1.1, color);
        }
    }
}

fn band_power(power: &[f32; HALF_FFT], bin_hz: f32, fc: f32, f_lo: f32, f_hi: f32) -> f32 {
    let k_lo = (f_lo / bin_hz).ceil().max(1.0) as usize;
    let k_hi = (f_hi / bin_hz).floor().min((HALF_FFT - 1) as f32) as usize;
    if k_lo <= k_hi && k_lo < HALF_FFT {
        let mut sum = 0.0f32;
        for &p in &power[k_lo..=k_hi] {
            sum += p;
        }
        sum / (k_hi - k_lo + 1) as f32
    } else {
        let pos = (fc / bin_hz).clamp(0.0, (HALF_FFT - 1) as f32);
        let i0 = pos.floor() as usize;
        let i1 = (i0 + 1).min(HALF_FFT - 1);
        let frac = pos - i0 as f32;
        power[i0] * (1.0 - frac) + power[i1] * frac
    }
}

fn rms_db(samples: &[f32]) -> f32 {
    if samples.is_empty() {
        return -90.0;
    }
    let sum_sq: f64 = samples.iter().map(|&x| f64::from(x) * f64::from(x)).sum();
    let rms = (sum_sq / samples.len() as f64).sqrt();
    (20.0 * (rms + 1e-9).log10()) as f32
}

fn peak_db(samples: &[f32]) -> f32 {
    let pk = samples.iter().fold(0.0f32, |acc, &x| acc.max(x.abs()));
    20.0 * (pk + 1e-9).log10()
}

fn stereo_correlation(l: &[f32], r: &[f32]) -> f32 {
    let n = l.len().min(r.len());
    if n < 16 {
        return 1.0;
    }
    let mean_l = l[..n].iter().map(|&x| f64::from(x)).sum::<f64>() / n as f64;
    let mean_r = r[..n].iter().map(|&x| f64::from(x)).sum::<f64>() / n as f64;
    let (mut num, mut dl, mut dr) = (0.0f64, 0.0f64, 0.0f64);
    for i in 0..n {
        let a = f64::from(l[i]) - mean_l;
        let b = f64::from(r[i]) - mean_r;
        num += a * b;
        dl += a * a;
        dr += b * b;
    }
    let denom = (dl * dr).sqrt();
    if denom > 1e-12 {
        (num / denom).clamp(-1.0, 1.0) as f32
    } else {
        1.0
    }
}

fn meter_x(db: f32, x0: f32, x1: f32) -> f32 {
    let clamped = db.clamp(-60.0, 0.0);
    let t = ((clamped + 60.0) / 60.0).powf(1.6);
    x0 + t * (x1 - x0)
}

fn draw_dashed_v(painter: &egui::Painter, x: f32, y0: f32, y1: f32, color: Color32) {
    let mut y = y0;
    while y < y1 {
        let y_end = (y + 4.0).min(y1);
        painter.line_segment([pos2(x, y), pos2(x, y_end)], Stroke::new(1.0_f32, color));
        y += 8.0;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fft_detects_1khz_sine_peak_and_stereo_correlation() {
        let sr = 48_000.0f32;
        let mut st = AnalyzerState::new();
        for i in 0..ANALYZER_RING_LEN {
            let s = 0.5 * (2.0 * PI * 1000.0 * (i as f32) / sr).sin();
            st.snap_l[i] = s;
            st.snap_r[i] = s;
        }
        st.process_buffers(sr);
        let dom = st
            .dom_freq_idx
            .expect("1 kHz sine should produce a dominant frequency");
        let hz = st.f_at[dom];
        assert!(
            (hz - 1000.0).abs() < 40.0,
            "expected ~1000 Hz, got {hz:.1} Hz"
        );
        assert!(
            st.corr > 0.99,
            "identical L/R should have correlation ~+1.0, got {}",
            st.corr
        );
        assert!(
            st.lv[0] > -10.0 && st.lv[0] < -8.0,
            "0.5 amp sine RMS should be ~-9 dB, got {}",
            st.lv[0]
        );

        let mut inv = AnalyzerState::new();
        for i in 0..ANALYZER_RING_LEN {
            let s = 0.5 * (2.0 * PI * 440.0 * (i as f32) / sr).sin();
            inv.snap_l[i] = s;
            inv.snap_r[i] = -s;
        }
        inv.process_buffers(sr);
        assert!(
            inv.corr < -0.99,
            "inverted L/R should have correlation ~-1.0, got {}",
            inv.corr
        );
    }
}

//! `FILTER` tab: 4-Pole Morphable X-Pole Analog Filter (`CUTOF`, `RESON`, `MORPH A/B`,
//! `FEAMT`, `KYTRC`, `POLE 1..4` cutoff offsets, `POLE 1..4 LP/HP` switches, `2/4-POLE` slope,
//! and an accurate cascaded 4-pole transfer-function magnitude `DotGraph` with cutoff marker).

use std::sync::PoisonError;

use nih_plug::prelude::ParamSetter;
use nih_plug_egui::egui::{Rect, Ui, pos2, vec2};
use zerosize_ui::{Capsule, DotGraph, KnobSize, Label, Segment, Type, metrics, rule};

use crate::editor::EditorUi;
use crate::editor::widgets::at;
use crate::engine::Control;
use crate::params::PARAM_CC;

type FmtFn<'a> = Option<&'a dyn Fn(i32) -> String>;

impl EditorUi {
    pub(super) fn draw_filter(&mut self, ui: &mut Ui, plate: Rect, setter: &ParamSetter) {
        let x0 = plate.left() + metrics::SPACE_10;
        let x1 = plate.right() - metrics::SPACE_10;
        let span = x1 - x0;
        let stored_cc = *self
            .shared
            .stored_cc
            .lock()
            .unwrap_or_else(PoisonError::into_inner);
        let mut patch = self
            .params
            .persisted_patch
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .clone();
        let mut patch_changed = false;

        at(
            ui,
            Rect::from_min_size(pos2(x0, 88.0), vec2(span, 60.0)),
            |ui| {
                ui.add(
                    Label::title("4-POLE MORPHABLE X-POLE VCF").style(Type::TITLE.sized(36.0)),
                );
                ui.add(Label::sub(
                    "DISCRETE ANALOG 4-POLE LP/HP MORPHING FILTER · INDEPENDENT POLE OFFSETS",
                ));
            },
        );

        // Compute true cascaded 4-pole (or 2-pole) LP/HP frequency-response magnitude curve
        let cut_norm = self.params.cutoff.value() as f32 / 127.0;
        let res_norm = self.params.resonance.value() as f32 / 127.0;
        let morph_norm = self.params.morph.value() as f32 / 127.0;
        let pole_offs = [
            self.params.pole1.value() as f32 / 127.0,
            self.params.pole2.value() as f32 / 127.0,
            self.params.pole3.value() as f32 / 127.0,
            self.params.pole4.value() as f32 / 127.0,
        ];
        let pole_lp = patch.pole_lp;
        let four_pole = patch.filter_4pole;
        let active_poles = if four_pole { 4 } else { 2 };

        // Log-frequency axis: 20 Hz .. 20 kHz (3 decades)
        let fc_master_hz = 20.0_f32 * 1000.0_f32.powf(0.06 + cut_norm * 0.88);
        let cutoff_x = (fc_master_hz / 20.0).log10() / 3.0;

        let r_curve = res_norm * (0.30 + 0.70 * res_norm.sqrt());
        let n_hp_4p = pole_lp.iter().filter(|&&lp| !lp).count();

        let curve: Vec<[f32; 2]> = (0..144)
            .map(|i| {
                let x = i as f32 / 143.0;
                let f_hz = 20.0_f32 * 1000.0_f32.powf(x);
                // Complex cascade H(jw) = prod_{p=0..active_poles} H_p(jw)
                let mut re = 1.0_f32;
                let mut im = 0.0_f32;
                let mut y0_re = 0.0_f32;
                let mut y0_im = 0.0_f32;
                for p in 0..active_poles {
                    // Morph spreads pole offsets smoothly toward Scene B
                    let off_oct = (pole_offs[p] - 0.5) * (1.2 + morph_norm * 1.4);
                    let fp = (fc_master_hz * 2.0_f32.powf(off_oct)).clamp(18.0, 22_000.0);
                    let w = f_hz / fp;
                    let denom = 1.0 + w * w;
                    let (hr, hi) = if pole_lp[p] {
                        // 1 / (1 + jw)
                        (1.0 / denom, -w / denom)
                    } else {
                        // jw / (1 + jw)
                        ((w * w) / denom, w / denom)
                    };
                    let nr = re * hr - im * hi;
                    let ni = re * hi + im * hr;
                    re = nr;
                    im = ni;
                    if p == 0 {
                        y0_re = re;
                        y0_im = im;
                    }
                }
                // Match exact X-Pole ZDF resonance feedback topology for 2-pole & all 16 4-pole modes
                let (fb_re, fb_im, comp) = if !four_pole {
                    let k = r_curve * 1.92;
                    let (b_re, b_im) = if pole_lp[0] == pole_lp[1] {
                        (y0_re - re, y0_im - im)
                    } else {
                        (re, im)
                    };
                    (1.0 - k * b_re, -k * b_im, 1.0)
                } else {
                    match n_hp_4p {
                        0 | 4 => {
                            let k = r_curve * 3.92;
                            (1.0 + k * re, k * im, 1.0 + 0.36 * k)
                        }
                        2 => {
                            let k = r_curve * 3.92;
                            (1.0 - k * re, -k * im, 1.0)
                        }
                        _ => {
                            let k = r_curve * 3.24;
                            (1.0 - k * re, -k * im, 1.0)
                        }
                    }
                };
                let num_mag = (re * re + im * im).sqrt() * comp;
                let den_mag = (fb_re * fb_re + fb_im * fb_im).sqrt().max(0.06);
                let mag = num_mag / den_mag;
                let db = 20.0 * mag.max(1e-3).log10();
                // Map -36 dB .. +14 dB into 0.04 .. 0.96
                let y = ((db + 36.0) / 50.0).clamp(0.04, 0.96);
                [x, y]
            })
            .collect();

        let axis = [
            (0.0, "20 HZ"),
            (0.333, "200 HZ"),
            (0.667, "2 KHZ"),
            (1.0, "20 KHZ"),
        ];
        at(
            ui,
            Rect::from_min_size(pos2(x0, 158.0), vec2(span, 218.0)),
            |ui| {
                ui.add(
                    DotGraph::new(&curve)
                        .size(span, 186.0)
                        .marker(cutoff_x.clamp(0.02, 0.98))
                        .axis(&axis),
                );
            },
        );

        // Pole 1..4 LP/HP switches + 2-Pole/4-Pole slope (CC 88)
        at(
            ui,
            Rect::from_min_size(pos2(x0, 392.0), vec2(span, 44.0)),
            |ui| {
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 16.0;
                    for i in 0..4 {
                        let lbl = if patch.pole_lp[i] {
                            format!("POLE {} LP", i + 1)
                        } else {
                            format!("POLE {} HP", i + 1)
                        };
                        if ui.add(Capsule::new(&mut patch.pole_lp[i], &lbl)).changed() {
                            let base = (8 + i * 2) as u8;
                            self.shared.send(Control::ControlChange {
                                cc: 88,
                                value: if patch.pole_lp[i] { base } else { base + 1 },
                            });
                            patch_changed = true;
                        }
                    }
                    ui.add_space(12.0);
                    let mut slope_idx = usize::from(patch.filter_4pole);
                    if ui
                        .add(
                            Segment::new(&mut slope_idx, &["2-POLE (12DB)", "4-POLE (24DB)"])
                                .caption("MODE"),
                        )
                        .changed()
                    {
                        // Hardware 0x43<4>: 0 = 4-Pole (CC 88 = 16), 1 = 2-Pole (CC 88 = 17).
                        patch.filter_4pole = slope_idx == 1;
                        self.shared.send(Control::ControlChange {
                            cc: 88,
                            value: if patch.filter_4pole { 16 } else { 17 },
                        });
                        patch_changed = true;
                    }
                });
            },
        );

        if patch_changed {
            self.persist_patch_only(patch);
        }

        // Row 1: Main X-Pole Filter Controls (5 Medium knobs)
        let fmt_morph = |v: i32| {
            let pct = (v * 100) / 127;
            if pct == 0 {
                "SCENE A".to_owned()
            } else if pct == 100 {
                "SCENE B".to_owned()
            } else {
                format!("{pct}% B")
            }
        };
        let row1: [(&str, usize, FmtFn<'_>); 5] = [
            ("CUTOFF", 0, None),
            ("RESONANCE", 1, None),
            ("MORPH A/B", 2, Some(&fmt_morph)),
            ("ENV 1 AMT", 3, None),
            ("KEY TRACK", 25, None),
        ];
        for (i, (lbl, idx, fmt)) in row1.into_iter().enumerate() {
            let cx = x0 + span * (i as f32 + 0.5) / 5.0;
            at(
                ui,
                Rect::from_center_size(pos2(cx, 540.0), vec2(178.0, 152.0)),
                |ui| {
                    ui.vertical_centered(|ui| {
                        self.set_param_knob_fmt(
                            ui,
                            setter,
                            self.params.cc_slot(idx),
                            PARAM_CC[idx],
                            lbl,
                            "",
                            stored_cc[idx],
                            KnobSize::Medium,
                            false,
                            fmt,
                        );
                    });
                },
            );
        }

        at(
            ui,
            Rect::from_min_max(pos2(x0, 640.0), pos2(x1, 642.0)),
            rule,
        );
        at(
            ui,
            Rect::from_min_size(pos2(x0, 654.0), vec2(440.0, 22.0)),
            |ui| {
                ui.add(Label::section("INDEPENDENT POLE CUTOFF OFFSETS"));
            },
        );

        // Row 2: Pole 1..4 Offsets (4 Medium knobs)
        let row2: [(&str, usize); 4] = [
            ("POLE 1", 21),
            ("POLE 2", 22),
            ("POLE 3", 23),
            ("POLE 4", 24),
        ];
        for (i, (lbl, idx)) in row2.into_iter().enumerate() {
            let cx = x0 + span * (i as f32 + 0.5) / 4.0;
            at(
                ui,
                Rect::from_center_size(pos2(cx, 756.0), vec2(178.0, 148.0)),
                |ui| {
                    ui.vertical_centered(|ui| {
                        self.set_param_knob(
                            ui,
                            setter,
                            self.params.cc_slot(idx),
                            PARAM_CC[idx],
                            lbl,
                            "",
                            stored_cc[idx],
                            KnobSize::Medium,
                        );
                    });
                },
            );
        }
    }
}

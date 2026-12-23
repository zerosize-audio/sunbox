//! `RCO` tab: Texas Instruments TMS320C25 Digital Wavetable Oscillators (100% of RCO parameters:
//! Wave Bank 1..8, RCO 1 & 2 Wave #1..252, Octave -1/0/+1, Fine Tune -128..+127,
//! Loop Range, Level, RCO 1->2 FM, Sample Start, Loop Start, Fine Loop, and real WaveFlash
//! cycle previews).

use std::sync::PoisonError;
use std::sync::atomic::Ordering;

use nih_plug::prelude::ParamSetter;
use nih_plug_egui::egui::{Rect, Ui, pos2, vec2};
use zerosize_ui::{Button, DotGraph, KnobSize, Label, Segment, Type, metrics, rule};

use crate::editor::EditorUi;
use crate::editor::widgets::{at, deep_knob, named_stepper};
use crate::engine::Control;
use crate::params::PARAM_CC;
use crate::patch_model::{RCO_OCTAVE_LABELS, SingleDeepParams, WAVE_BANK_NAMES, loop_range_label};

impl EditorUi {
    pub(super) fn draw_rco(&mut self, ui: &mut Ui, plate: Rect, setter: &ParamSetter) {
        let x0 = plate.left() + metrics::SPACE_10;
        let x1 = plate.right() - metrics::SPACE_10;
        let span = x1 - x0;
        let stored_cc = *self
            .shared
            .stored_cc
            .lock()
            .unwrap_or_else(PoisonError::into_inner);
        let ref_deep = SingleDeepParams::from_words(
            &self
                .shared
                .reference_words
                .lock()
                .unwrap_or_else(PoisonError::into_inner),
        );
        let mut patch = self
            .params
            .persisted_patch
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .clone();
        let mut deep_changed = false;

        let rom_mode = if self.shared.wave_rom_custom.load(Ordering::Relaxed) {
            "CUSTOM USER WAVE ROM"
        } else {
            "CC0 1.0 DEFAULT 8-BANK WAVE FLASH"
        };

        let mut open_rom = false;
        at(
            ui,
            Rect::from_min_size(pos2(x0, 88.0), vec2(span, 60.0)),
            |ui| {
                ui.horizontal(|ui| {
                    ui.vertical(|ui| {
                        ui.add(
                            Label::title("TMS320C25 RCO WAVETABLES").style(Type::TITLE.sized(36.0)),
                        );
                        ui.add(Label::sub(&format!(
                            "35.38 KHZ DSP · 16 CHANNELS · {rom_mode}"
                        )));
                    });
                    ui.with_layout(
                        nih_plug_egui::egui::Layout::right_to_left(
                            nih_plug_egui::egui::Align::Center,
                        ),
                        |ui| {
                            if ui
                                .add(Button::new("OPEN ROM BUILDER").width(196.0))
                                .clicked()
                            {
                                open_rom = true;
                            }
                        },
                    );
                });
            },
        );
        if open_rom {
            self.page = 7; // ROM tab
        }

        // Row 0: Wave Bank 1..8 + Bank Name + RCO 1/2 Octaves & Directions
        let mut bank = usize::from(patch.rco_bank.min(7));
        let bank_labels = ["B1", "B2", "B3", "B4", "B5", "B6", "B7", "B8"];
        at(
            ui,
            Rect::from_min_size(pos2(x0, 158.0), vec2(span, 86.0)),
            |ui| {
                ui.spacing_mut().item_spacing.y = 10.0;
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 24.0;
                    if ui
                        .add(Segment::new(&mut bank, &bank_labels).caption("WAVE BANK"))
                        .changed()
                    {
                        patch.rco_bank = bank as u8;
                        deep_changed = true;
                    }
                    // The names describe the built-in waves only.
                    if !self.shared.wave_rom_custom.load(Ordering::Relaxed) {
                        ui.add(Label::sub(WAVE_BANK_NAMES[bank]));
                    }
                });
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 28.0;
                    let mut oct1 = usize::from(patch.deep.rco1_octave.min(2));
                    if ui
                        .add(
                            Segment::new(&mut oct1, &RCO_OCTAVE_LABELS)
                                .caption("RCO 1 OCT")
                                .gap(14.0),
                        )
                        .changed()
                    {
                        patch.deep.rco1_octave = oct1 as u8;
                        deep_changed = true;
                    }
                    ui.add(Label::caption("LOOP"));
                    let mut range1 = i32::from(patch.deep.rco1_loop_range);
                    if named_stepper(
                        ui,
                        "",
                        &mut range1,
                        0,
                        255,
                        i32::from(ref_deep.rco1_loop_range),
                        96.0,
                        &loop_range_label,
                        "rco1-loop-range",
                    ) {
                        patch.deep.rco1_loop_range = range1.clamp(0, 255) as u8;
                        deep_changed = true;
                    }

                    ui.add_space(16.0);
                    let mut oct2 = usize::from(patch.deep.rco2_octave.min(2));
                    if ui
                        .add(
                            Segment::new(&mut oct2, &RCO_OCTAVE_LABELS)
                                .caption("RCO 2 OCT")
                                .gap(14.0),
                        )
                        .changed()
                    {
                        patch.deep.rco2_octave = oct2 as u8;
                        deep_changed = true;
                    }
                    ui.add(Label::caption("LOOP"));
                    let mut range2 = i32::from(patch.deep.rco2_loop_range);
                    if named_stepper(
                        ui,
                        "",
                        &mut range2,
                        0,
                        255,
                        i32::from(ref_deep.rco2_loop_range),
                        96.0,
                        &loop_range_label,
                        "rco2-loop-range",
                    ) {
                        patch.deep.rco2_loop_range = range2.clamp(0, 255) as u8;
                        deep_changed = true;
                    }
                });
            },
        );

        // Row 1: RCO 1 & 2 Wave (#1..252), Fine Tune (-128..+127), Level (6 Medium knobs)
        let fmt_wave = |v: i32| format!("#{:03}", v + 1);
        let row1_y = 330.0;
        let col_x = |i: usize, total: usize| x0 + span * (i as f32 + 0.5) / total as f32;

        // 0: RCO 1 Wave (full 0..=251 -> displays #001..#252; also syncs CC 102 when <=127)
        at(
            ui,
            Rect::from_center_size(pos2(col_x(0, 6), row1_y), vec2(166.0, 148.0)),
            |ui| {
                ui.vertical_centered(|ui| {
                    let mut w1 = i32::from(patch.deep.rco1_wave_full.min(251));
                    if deep_knob(
                        ui,
                        &mut w1,
                        0..=251,
                        i32::from(ref_deep.rco1_wave_full.min(251)),
                        "RCO 1 WAVE",
                        KnobSize::Medium,
                        false,
                        Some(&fmt_wave),
                        "rco1-wave-full",
                    ) {
                        patch.deep.rco1_wave_full = w1.clamp(0, 251) as u8;
                        let p = &self.params.rco1_wave;
                        let cc_v = w1.clamp(0, 127);
                        setter.begin_set_parameter(p);
                        setter.set_parameter(p, cc_v);
                        setter.end_set_parameter(p);
                        if w1 <= 127 {
                            self.shared.send(Control::ControlChange {
                                cc: 102,
                                value: cc_v as u8,
                            });
                            self.persist_patch_only(patch.clone());
                        } else {
                            deep_changed = true;
                        }
                    }
                });
            },
        );

        // 1: RCO 1 Fine Tune (-128..+127)
        at(
            ui,
            Rect::from_center_size(pos2(col_x(1, 6), row1_y), vec2(166.0, 148.0)),
            |ui| {
                ui.vertical_centered(|ui| {
                    let mut f1 = i32::from(patch.deep.rco1_fine);
                    if deep_knob(
                        ui,
                        &mut f1,
                        -128..=127,
                        i32::from(ref_deep.rco1_fine),
                        "RCO 1 FINE",
                        KnobSize::Medium,
                        true,
                        None,
                        "rco1-fine",
                    ) {
                        patch.deep.rco1_fine = f1.clamp(-128, 127) as i8;
                        deep_changed = true;
                    }
                });
            },
        );

        // 2: RCO 1 Level (CC 23)
        at(
            ui,
            Rect::from_center_size(pos2(col_x(2, 6), row1_y), vec2(166.0, 148.0)),
            |ui| {
                ui.vertical_centered(|ui| {
                    self.set_param_knob(
                        ui,
                        setter,
                        self.params.cc_slot(10),
                        PARAM_CC[10],
                        "RCO 1 LV",
                        "",
                        stored_cc[10],
                        KnobSize::Medium,
                    );
                });
            },
        );

        // 3: RCO 2 Wave (full 0..=251)
        at(
            ui,
            Rect::from_center_size(pos2(col_x(3, 6), row1_y), vec2(166.0, 148.0)),
            |ui| {
                ui.vertical_centered(|ui| {
                    let mut w2 = i32::from(patch.deep.rco2_wave_full.min(251));
                    if deep_knob(
                        ui,
                        &mut w2,
                        0..=251,
                        i32::from(ref_deep.rco2_wave_full.min(251)),
                        "RCO 2 WAVE",
                        KnobSize::Medium,
                        false,
                        Some(&fmt_wave),
                        "rco2-wave-full",
                    ) {
                        patch.deep.rco2_wave_full = w2.clamp(0, 251) as u8;
                        let p = &self.params.rco2_wave;
                        let cc_v = w2.clamp(0, 127);
                        setter.begin_set_parameter(p);
                        setter.set_parameter(p, cc_v);
                        setter.end_set_parameter(p);
                        if w2 <= 127 {
                            self.shared.send(Control::ControlChange {
                                cc: 103,
                                value: cc_v as u8,
                            });
                            self.persist_patch_only(patch.clone());
                        } else {
                            deep_changed = true;
                        }
                    }
                });
            },
        );

        // 4: RCO 2 Fine Tune (-128..+127)
        at(
            ui,
            Rect::from_center_size(pos2(col_x(4, 6), row1_y), vec2(166.0, 148.0)),
            |ui| {
                ui.vertical_centered(|ui| {
                    let mut f2 = i32::from(patch.deep.rco2_fine);
                    if deep_knob(
                        ui,
                        &mut f2,
                        -128..=127,
                        i32::from(ref_deep.rco2_fine),
                        "RCO 2 FINE",
                        KnobSize::Medium,
                        true,
                        None,
                        "rco2-fine",
                    ) {
                        patch.deep.rco2_fine = f2.clamp(-128, 127) as i8;
                        deep_changed = true;
                    }
                });
            },
        );

        // 5: RCO 2 Level (CC 24)
        at(
            ui,
            Rect::from_center_size(pos2(col_x(5, 6), row1_y), vec2(166.0, 148.0)),
            |ui| {
                ui.vertical_centered(|ui| {
                    self.set_param_knob(
                        ui,
                        setter,
                        self.params.cc_slot(11),
                        PARAM_CC[11],
                        "RCO 2 LV",
                        "",
                        stored_cc[11],
                        KnobSize::Medium,
                    );
                });
            },
        );

        // Row 2: Wavetable Loop / Sample Start / RCO 1->2 FM / Fine Loop (4 Small knobs)
        at(
            ui,
            Rect::from_min_max(pos2(x0, 420.0), pos2(x1, 422.0)),
            rule,
        );
        let row2_y = 496.0;

        at(
            ui,
            Rect::from_center_size(pos2(col_x(0, 4), row2_y), vec2(180.0, 122.0)),
            |ui| {
                ui.vertical_centered(|ui| {
                    let mut fm = i32::from(patch.deep.rco_fm.min(250));
                    if deep_knob(
                        ui,
                        &mut fm,
                        0..=250,
                        i32::from(ref_deep.rco_fm.min(250)),
                        "RCO 1->2 FM",
                        KnobSize::Small,
                        false,
                        None,
                        "rco-fm",
                    ) {
                        patch.deep.rco_fm = fm.clamp(0, 250) as u8;
                        deep_changed = true;
                    }
                });
            },
        );
        at(
            ui,
            Rect::from_center_size(pos2(col_x(1, 4), row2_y), vec2(180.0, 122.0)),
            |ui| {
                ui.vertical_centered(|ui| {
                    let mut st = i32::from(patch.deep.rco_sample_start.min(251));
                    if deep_knob(
                        ui,
                        &mut st,
                        0..=251,
                        i32::from(ref_deep.rco_sample_start.min(251)),
                        "SAMPLE START",
                        KnobSize::Small,
                        false,
                        Some(&fmt_wave),
                        "rco-start",
                    ) {
                        patch.deep.rco_sample_start = st.clamp(0, 251) as u8;
                        deep_changed = true;
                    }
                });
            },
        );
        at(
            ui,
            Rect::from_center_size(pos2(col_x(2, 4), row2_y), vec2(180.0, 122.0)),
            |ui| {
                ui.vertical_centered(|ui| {
                    let mut lp = i32::from(patch.deep.rco_loop_start.min(251));
                    if deep_knob(
                        ui,
                        &mut lp,
                        0..=251,
                        i32::from(ref_deep.rco_loop_start.min(251)),
                        "LOOP START",
                        KnobSize::Small,
                        false,
                        Some(&fmt_wave),
                        "rco-loop",
                    ) {
                        patch.deep.rco_loop_start = lp.clamp(0, 251) as u8;
                        deep_changed = true;
                    }
                });
            },
        );
        at(
            ui,
            Rect::from_center_size(pos2(col_x(3, 4), row2_y), vec2(180.0, 122.0)),
            |ui| {
                ui.vertical_centered(|ui| {
                    let mut fl = i32::from(patch.deep.rco_fine_loop);
                    if deep_knob(
                        ui,
                        &mut fl,
                        0..=255,
                        i32::from(ref_deep.rco_fine_loop),
                        "FINE LOOP",
                        KnobSize::Small,
                        false,
                        None,
                        "rco-fine-loop",
                    ) {
                        patch.deep.rco_fine_loop = fl.clamp(0, 255) as u8;
                        deep_changed = true;
                    }
                });
            },
        );

        let rco_bank_now = patch.rco_bank & 7;
        let rco1_w_now = patch.deep.rco1_wave_full.min(251);
        let rco2_w_now = patch.deep.rco2_wave_full.min(251);
        let range1 = loop_range_label(i32::from(patch.deep.rco1_loop_range));
        let range2 = loop_range_label(i32::from(patch.deep.rco2_loop_range));

        if deep_changed {
            self.commit_persisted_patch(patch);
        }

        // Request fresh live WaveFlash sample snapshot whenever bank/wave changes.
        self.request_wave_preview_if_needed(rco_bank_now, rco1_w_now, rco2_w_now);
        let snap = self
            .shared
            .wave_preview
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .clone();

        let make_pts = |samples: &[f32; 256]| -> Vec<[f32; 2]> {
            (0..128)
                .map(|i| {
                    let x = i as f32 / 127.0;
                    let y = (samples[i * 2] * 0.45 + 0.5).clamp(0.03, 0.97);
                    [x, y]
                })
                .collect()
        };
        let pts1 = make_pts(&snap.rco1_samples);
        let pts2 = make_pts(&snap.rco2_samples);
        let axis = [(0.0, "0°"), (0.5, "180°"), (1.0, "360°")];

        let graph_gap = 52.0;
        let graph_w = (span - graph_gap) * 0.5;
        at(
            ui,
            Rect::from_min_size(pos2(x0, 574.0), vec2(graph_w, 270.0)),
            |ui| {
                ui.add(Label::caption(&format!(
                    "RCO 1 LIVE WAVEFLASH · B{} · #{:03} · RANGE {}",
                    rco_bank_now + 1,
                    rco1_w_now + 1,
                    range1
                )));
                ui.add(DotGraph::new(&pts1).size(graph_w, 212.0).axis(&axis));
            },
        );
        at(
            ui,
            Rect::from_min_size(pos2(x0 + graph_w + graph_gap, 574.0), vec2(graph_w, 270.0)),
            |ui| {
                ui.add(Label::caption(&format!(
                    "RCO 2 LIVE WAVEFLASH · B{} · #{:03} · RANGE {}",
                    rco_bank_now + 1,
                    rco2_w_now + 1,
                    range2
                )));
                ui.add(DotGraph::new(&pts2).size(graph_w, 212.0).axis(&axis));
            },
        );
    }
}

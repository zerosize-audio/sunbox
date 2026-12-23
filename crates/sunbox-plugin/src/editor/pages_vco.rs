//! `VCO` tab: Discrete Analog Oscillators (CB-SPMP VCO 1 & VCO 2), Voice/Glide
//! Mode, Output Bus routing, and 6-Source Voice Card Mixer.

use std::sync::PoisonError;

use nih_plug::prelude::ParamSetter;
use nih_plug_egui::egui::{Rect, Ui, pos2, vec2};
use zerosize_ui::{Capsule, KnobSize, Label, Segment, Type, metrics, rule};

use crate::editor::widgets::{at, named_stepper};
use crate::editor::{EditorUi, OCTAVE_LABELS};
use crate::engine::Control;
use crate::params::PARAM_CC;
use crate::patch_model::{GLIDE_MODE_LABELS, KEY_MODE_LABELS, OUTPUT_LABELS, SingleDeepParams};

type FmtFn<'a> = Option<&'a dyn Fn(i32) -> String>;

impl EditorUi {
    pub(super) fn draw_vco(&mut self, ui: &mut Ui, plate: Rect, setter: &ParamSetter) {
        let x0 = plate.left() + metrics::SPACE_10;
        let x1 = plate.right() - metrics::SPACE_10;
        let span = x1 - x0;
        let half = (span - 36.0) * 0.5;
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
        let mut patch_changed = false;
        let mut deep_changed = false;

        at(
            ui,
            Rect::from_min_size(pos2(x0, 88.0), vec2(span, 60.0)),
            |ui| {
                ui.add(Label::title("ANALOG VCO & MIXER").style(Type::TITLE.sized(36.0)));
                ui.add(Label::sub(
                    "CB-SPMP OSCILLATORS · VCO 1 & VCO 2 · KEY/GLIDE MODE · 6-SOURCE MIX",
                ));
            },
        );

        // VCO 1 (left) & VCO 2 (right) discrete waveform, sync & octave switches (CC 88)
        at(
            ui,
            Rect::from_min_size(pos2(x0, 162.0), vec2(half, 104.0)),
            |ui| {
                ui.spacing_mut().item_spacing.y = 12.0;
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 16.0;
                    ui.add(Label::section("VCO 1"));
                    // Hardware VCO 1 waveform is a 2-way switch: 0x42<6> (CC 88 = 4 Saw, 5 Pulse).
                    if ui.add(Capsule::new(&mut patch.vco1_saw, "SAW")).changed() {
                        patch.vco1_saw = true;
                        patch.vco1_pulse = false;
                        self.shared
                            .send(Control::ControlChange { cc: 88, value: 4 });
                        patch_changed = true;
                    }
                    if ui
                        .add(Capsule::new(&mut patch.vco1_pulse, "PULSE"))
                        .changed()
                    {
                        patch.vco1_saw = false;
                        patch.vco1_pulse = true;
                        self.shared
                            .send(Control::ControlChange { cc: 88, value: 5 });
                        patch_changed = true;
                    }
                    // VCO 1 Restart: 0x46<7>. The OS has no CC for it, so the patch is resent.
                    if ui
                        .add(Capsule::new(&mut patch.vco1_restart, "RESTART"))
                        .changed()
                    {
                        deep_changed = true;
                    }
                });
                let mut oct1 = usize::from(patch.vco1_octave.min(4));
                if ui
                    .add(Segment::new(&mut oct1, &OCTAVE_LABELS).caption("OCTAVE"))
                    .changed()
                {
                    patch.vco1_octave = oct1 as u8;
                    self.shared.send(Control::ControlChange {
                        cc: 88,
                        value: 34 + patch.vco1_octave,
                    });
                    patch_changed = true;
                }
            },
        );

        at(
            ui,
            Rect::from_min_size(pos2(x0 + half + 36.0, 162.0), vec2(half, 104.0)),
            |ui| {
                ui.spacing_mut().item_spacing.y = 12.0;
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 14.0;
                    ui.add(Label::section("VCO 2"));
                    // Hardware VCO 2 waveform is a 2-way switch: 0x42<7> (CC 88 = 6 Saw, 7 Pulse).
                    if ui.add(Capsule::new(&mut patch.vco2_saw, "SAW")).changed() {
                        patch.vco2_saw = true;
                        patch.vco2_pulse = false;
                        self.shared
                            .send(Control::ControlChange { cc: 88, value: 6 });
                        patch_changed = true;
                    }
                    if ui
                        .add(Capsule::new(&mut patch.vco2_pulse, "PULSE"))
                        .changed()
                    {
                        patch.vco2_saw = false;
                        patch.vco2_pulse = true;
                        self.shared
                            .send(Control::ControlChange { cc: 88, value: 7 });
                        patch_changed = true;
                    }
                    // Hardware VCO 2 Hard Sync: 0x45<6> (CC 88 = 0 Off, 1 On).
                    if ui
                        .add(Capsule::new(&mut patch.vco2_sync, "HARD SYNC"))
                        .changed()
                    {
                        self.shared.send(Control::ControlChange {
                            cc: 88,
                            value: u8::from(patch.vco2_sync),
                        });
                        patch_changed = true;
                    }
                });
                let mut oct2 = usize::from(patch.vco2_octave.min(4));
                if ui
                    .add(Segment::new(&mut oct2, &OCTAVE_LABELS).caption("OCTAVE"))
                    .changed()
                {
                    patch.vco2_octave = oct2 as u8;
                    self.shared.send(Control::ControlChange {
                        cc: 88,
                        value: 39 + patch.vco2_octave,
                    });
                    patch_changed = true;
                }
            },
        );

        // Row 1: VCO Pitch / PW / Glide Knobs (5 Medium knobs evenly across 1180 px)
        let fmt_pw = |v: i32| format!("{}%", (v * 100) / 127);
        let fmt_tune = |v: i32| format!("+{} ST", v >> 3);

        let top_knobs: [(&str, usize, FmtFn<'_>); 5] = [
            ("VCO 1 PW", 14, Some(&fmt_pw)),
            ("VCO 2 PW", 15, Some(&fmt_pw)),
            ("VCO 2 TUNE", 16, Some(&fmt_tune)),
            ("VCO 2 DETUNE", 17, None),
            ("GLIDE TIME", 18, None),
        ];
        for (i, (lbl, idx, fmt)) in top_knobs.into_iter().enumerate() {
            let cx = x0 + span * (i as f32 + 0.5) / 5.0;
            at(
                ui,
                Rect::from_center_size(pos2(cx, 368.0), vec2(178.0, 152.0)),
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

        // Row 2: Voice Key Mode, Glide On/Mode, Output Bus (`0x6E`, `0x26<7>`, `0xB6`)
        at(
            ui,
            Rect::from_min_max(pos2(x0, 466.0), pos2(x1, 468.0)),
            rule,
        );
        at(
            ui,
            Rect::from_min_size(pos2(x0, 492.0), vec2(span, 40.0)),
            |ui| {
                ui.horizontal_centered(|ui| {
                    ui.spacing_mut().item_spacing.x = 22.0;
                    if ui.add(Capsule::new(&mut patch.glide_on, "GLIDE")).changed() {
                        self.shared.send(Control::ControlChange {
                            cc: 65,
                            value: if patch.glide_on { 127 } else { 0 },
                        });
                        patch_changed = true;
                    }
                    let mut km = usize::from(patch.deep.key_mode.min(3));
                    if ui
                        .add(
                            Segment::new(&mut km, &KEY_MODE_LABELS)
                                .caption("KEY")
                                .gap(14.0),
                        )
                        .changed()
                    {
                        patch.deep.key_mode = km as u8;
                        deep_changed = true;
                    }
                    let mut gm = usize::from(patch.deep.glide_mode.min(3));
                    if ui
                        .add(
                            Segment::new(&mut gm, &GLIDE_MODE_LABELS)
                                .caption("GLIDE")
                                .gap(12.0),
                        )
                        .changed()
                    {
                        patch.deep.glide_mode = gm as u8;
                        deep_changed = true;
                    }
                    ui.add(Label::caption("OUTPUT"));
                    let mut out_no = i32::from(patch.deep.output_no.min(8));
                    if named_stepper(
                        ui,
                        "",
                        &mut out_no,
                        0,
                        8,
                        i32::from(ref_deep.output_no.min(8)),
                        132.0,
                        &|v| OUTPUT_LABELS[v.clamp(0, 8) as usize].to_owned(),
                        "vco-output-bus",
                    ) {
                        patch.deep.output_no = out_no.clamp(0, 8) as u8;
                        deep_changed = true;
                    }
                });
            },
        );

        // Noise Colour: 0x4A<7> (CC 88 = 32 White, 33 Pink), beside the mixer title.
        at(
            ui,
            Rect::from_min_size(pos2(x0 + span * 4.0 / 6.0, 586.0), vec2(span / 6.0, 36.0)),
            |ui| {
                ui.horizontal_centered(|ui| {
                    if ui
                        .add(Capsule::new(&mut patch.noise_pink, "PINK NOISE"))
                        .changed()
                    {
                        self.shared.send(Control::ControlChange {
                            cc: 88,
                            value: if patch.noise_pink { 33 } else { 32 },
                        });
                        patch_changed = true;
                    }
                });
            },
        );

        if deep_changed {
            self.commit_persisted_patch(patch);
        } else if patch_changed {
            self.persist_patch_only(patch);
        }

        // Divider + Row 3: 6-Channel Analog Voice Card Mixer
        at(
            ui,
            Rect::from_min_max(pos2(x0, 574.0), pos2(x1, 576.0)),
            rule,
        );
        at(
            ui,
            Rect::from_min_size(pos2(x0, 592.0), vec2(400.0, 24.0)),
            |ui| {
                ui.add(Label::section("VOICE CARD MIXER"));
            },
        );

        let mix_knobs: [(&str, usize); 6] = [
            ("VCO 1 LV", 8),
            ("VCO 2 LV", 9),
            ("RCO 1 LV", 10),
            ("RCO 2 LV", 11),
            ("NOISE LV", 12),
            ("EXT IN LV", 13),
        ];
        for (i, (lbl, idx)) in mix_knobs.into_iter().enumerate() {
            let cx = x0 + span * (i as f32 + 0.5) / 6.0;
            at(
                ui,
                Rect::from_center_size(pos2(cx, 728.0), vec2(166.0, 152.0)),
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

//! `ENV/LFO` tab: Analog RC Envelopes 1 & 2 (`Envelope` graphs + ADSR + VCA Amt),
//! `PORTB<3>` Dual LFOs 1 & 2 (Wave, Key Sync, Fast Range, Clock Sync, Speed, Delay),
//! the note length of clocked LFOs, Pan LFO Rate, Pan/Stereo, and the arpeggiator.

use std::sync::PoisonError;

use nih_plug::prelude::ParamSetter;
use nih_plug_egui::egui::{Align, Layout, Rect, Ui, pos2, vec2};
use zerosize_ui::{Capsule, Envelope, KnobSize, Label, Segment, Type, metrics, rule};

use crate::editor::widgets::{at, deep_knob, named_stepper};
use crate::editor::{EditorUi, LFO_WAVE_LABELS};
use crate::engine::Control;
use crate::params::PARAM_CC;
use crate::patch_model::{
    ARP_DIRECTION_LABELS, ARP_LENGTH_LABELS, Arpeggiator, LFO_CLOCKS, SingleDeepParams,
    clocks_label,
};

impl EditorUi {
    pub(super) fn draw_env_lfo(&mut self, ui: &mut Ui, plate: Rect, setter: &ParamSetter) {
        let x0 = plate.left() + metrics::SPACE_10;
        let x1 = plate.right() - metrics::SPACE_10;
        let span = x1 - x0;
        let half = (span - 36.0) * 0.5;
        let stored_cc = *self
            .shared
            .stored_cc
            .lock()
            .unwrap_or_else(PoisonError::into_inner);
        let stored_extra = *self
            .shared
            .stored_extra_cc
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
                ui.add(Label::title("ENVELOPES & DUAL LFOS").style(Type::TITLE.sized(36.0)));
                ui.add(Label::sub(
                    "ANALOG RC ENVELOPES 1 & 2 · PORTB<3> DUAL-LFO CO-PROCESSOR · CLOCK & PAN",
                ));
            },
        );

        // Upper Half: Envelope 1 & Envelope 2 graphs
        let e1 = [
            self.params.env1_attack.value(),
            self.params.env1_decay.value(),
            self.params.env1_sustain.value(),
            self.params.env1_release.value(),
        ];
        let e2 = [
            self.params.env2_attack.value(),
            self.params.env2_decay.value(),
            self.params.env2_sustain.value(),
            self.params.env2_release.value(),
        ];

        at(
            ui,
            Rect::from_min_size(pos2(x0, 158.0), vec2(half, 146.0)),
            |ui| {
                ui.add(Label::section("ENVELOPE 1 (FILTER / ROUTING)"));
                ui.add_space(10.0);
                ui.add(Envelope::new(e1[0], e1[1], e1[2], e1[3]).size(half, 102.0));
            },
        );
        // Envelope 1 Polarity: 0x45<7> (CC 88 = 2 Normal, 3 Inverted).
        at(
            ui,
            Rect::from_min_size(pos2(x0 + half - 130.0, 148.0), vec2(130.0, 36.0)),
            |ui| {
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    if ui
                        .add(Capsule::new(&mut patch.env1_invert, "INVERT"))
                        .changed()
                    {
                        self.shared.send(Control::ControlChange {
                            cc: 88,
                            value: if patch.env1_invert { 3 } else { 2 },
                        });
                        patch_changed = true;
                    }
                });
            },
        );
        at(
            ui,
            Rect::from_min_size(pos2(x0 + half + 36.0, 158.0), vec2(half, 146.0)),
            |ui| {
                ui.add(Label::section("ENVELOPE 2 (VCA / ROUTING)"));
                ui.add_space(10.0);
                ui.add(Envelope::new(e2[0], e2[1], e2[2], e2[3]).size(half, 102.0));
            },
        );

        let env_row: [(&str, usize); 9] = [
            ("E1 ATT", 4),
            ("E1 DEC", 5),
            ("E1 SUS", 26),
            ("E1 REL", 27),
            ("E2 ATT", 28),
            ("E2 DEC", 29),
            ("E2 SUS", 30),
            ("E2 REL", 6),
            ("VCA AMT", 31),
        ];
        for (i, (lbl, idx)) in env_row.into_iter().enumerate() {
            let cx = x0 + span * (i as f32 + 0.5) / 9.0;
            at(
                ui,
                Rect::from_center_size(pos2(cx, 384.0), vec2(124.0, 122.0)),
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
                            KnobSize::Small,
                        );
                    });
                },
            );
        }

        at(
            ui,
            Rect::from_min_max(pos2(x0, 464.0), pos2(x1, 466.0)),
            rule,
        );

        // Lower Half: 3 spacious columns (LFO 1 | LFO 2 | CLOCK & PAN)
        let lfo_w = 416.0;
        let col_gap = 24.0;
        let x_lfo1 = x0;
        let x_lfo2 = x_lfo1 + lfo_w + col_gap;
        let x_clk = x_lfo2 + lfo_w + col_gap;
        let clk_w = (x1 - x_clk).max(280.0);

        // --- Column 1: LFO 1 ---
        at(
            ui,
            Rect::from_min_size(pos2(x_lfo1, 480.0), vec2(lfo_w, 112.0)),
            |ui| {
                ui.spacing_mut().item_spacing.y = 12.0;
                let mut w1 = usize::from(patch.lfo1_wave.min(4));
                if ui
                    .add(
                        Segment::new(&mut w1, &LFO_WAVE_LABELS)
                            .caption("LFO 1")
                            .gap(14.0),
                    )
                    .changed()
                {
                    patch.lfo1_wave = w1 as u8;
                    self.shared.send(Control::ControlChange {
                        cc: 88,
                        value: 18 + patch.lfo1_wave,
                    });
                    patch_changed = true;
                }
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 10.0;
                    if ui.add(Capsule::new(&mut patch.lfo1_sync, "KEY")).changed() {
                        self.shared.send(Control::ControlChange {
                            cc: 88,
                            value: if patch.lfo1_sync { 29 } else { 28 },
                        });
                        patch_changed = true;
                    }
                    if ui
                        .add(Capsule::new(&mut patch.deep.lfo1_fast, "FAST"))
                        .changed()
                    {
                        deep_changed = true;
                    }
                    if ui
                        .add(Capsule::new(&mut patch.deep.lfo1_clk_sync, "CLK"))
                        .changed()
                    {
                        deep_changed = true;
                    }
                });
            },
        );
        for (i, (lbl, idx)) in [("LFO 1 SPEED", 32usize), ("LFO 1 DELAY", 33)]
            .into_iter()
            .enumerate()
        {
            let cx = x_lfo1 + lfo_w * (i as f32 + 0.5) / 2.0;
            at(
                ui,
                Rect::from_center_size(pos2(cx, 720.0), vec2(180.0, 154.0)),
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

        // --- Column 2: LFO 2 ---
        at(
            ui,
            Rect::from_min_size(pos2(x_lfo2, 480.0), vec2(lfo_w, 112.0)),
            |ui| {
                ui.spacing_mut().item_spacing.y = 12.0;
                let mut w2 = usize::from(patch.lfo2_wave.min(4));
                if ui
                    .add(
                        Segment::new(&mut w2, &LFO_WAVE_LABELS)
                            .caption("LFO 2")
                            .gap(14.0),
                    )
                    .changed()
                {
                    patch.lfo2_wave = w2 as u8;
                    self.shared.send(Control::ControlChange {
                        cc: 88,
                        value: 23 + patch.lfo2_wave,
                    });
                    patch_changed = true;
                }
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 10.0;
                    if ui.add(Capsule::new(&mut patch.lfo2_sync, "KEY")).changed() {
                        self.shared.send(Control::ControlChange {
                            cc: 88,
                            value: if patch.lfo2_sync { 31 } else { 30 },
                        });
                        patch_changed = true;
                    }
                    if ui
                        .add(Capsule::new(&mut patch.deep.lfo2_fast, "FAST"))
                        .changed()
                    {
                        deep_changed = true;
                    }
                    if ui
                        .add(Capsule::new(&mut patch.deep.lfo2_clk_sync, "CLK"))
                        .changed()
                    {
                        deep_changed = true;
                    }
                });
            },
        );
        for (i, (lbl, idx)) in [("LFO 2 SPEED", 34usize), ("LFO 2 DELAY", 35)]
            .into_iter()
            .enumerate()
        {
            let cx = x_lfo2 + lfo_w * (i as f32 + 0.5) / 2.0;
            at(
                ui,
                Rect::from_center_size(pos2(cx, 720.0), vec2(180.0, 154.0)),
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

        // --- Column 3: CLOCK & PAN/STEREO ---
        at(
            ui,
            Rect::from_min_size(pos2(x_clk, 480.0), vec2(clk_w, 120.0)),
            |ui| {
                ui.spacing_mut().item_spacing.y = 10.0;
                ui.add(Label::section("CLOCK & STEREO"));
                let clocks = patch.deep.clk_div;
                let mut index = lfo_clocks_index(clocks);
                let shown = index;
                if named_stepper(
                    ui,
                    "CLK: RESTART EVERY",
                    &mut index,
                    0,
                    LFO_CLOCKS.len() as i32 - 1,
                    lfo_clocks_index(ref_deep.clk_div),
                    140.0,
                    &|i| {
                        // A patch can hold a length that is not in the list.
                        let listed = LFO_CLOCKS[(i as usize).min(LFO_CLOCKS.len() - 1)];
                        clocks_label(if i == shown { clocks } else { listed })
                    },
                    "env-clk-div",
                ) {
                    patch.deep.clk_div = LFO_CLOCKS[index as usize];
                    deep_changed = true;
                }
            },
        );

        let cx_pan_lfo = x_clk + clk_w * 0.25;
        let cx_pan_st = x_clk + clk_w * 0.75;
        at(
            ui,
            Rect::from_center_size(pos2(cx_pan_lfo, 720.0), vec2(142.0, 154.0)),
            |ui| {
                ui.vertical_centered(|ui| {
                    self.set_param_knob(
                        ui,
                        setter,
                        &self.params.pan_lfo_rate,
                        10,
                        "PAN LFO",
                        "",
                        stored_extra[4],
                        KnobSize::Medium,
                    );
                });
            },
        );
        at(
            ui,
            Rect::from_center_size(pos2(cx_pan_st, 720.0), vec2(142.0, 154.0)),
            |ui| {
                ui.vertical_centered(|ui| {
                    let mut ps = i32::from(patch.deep.pan_stereo);
                    if deep_knob(
                        ui,
                        &mut ps,
                        0..=255,
                        i32::from(ref_deep.pan_stereo),
                        "PAN/STEREO",
                        KnobSize::Medium,
                        false,
                        None,
                        "env-pan-stereo",
                    ) {
                        patch.deep.pan_stereo = ps.clamp(0, 255) as u8;
                        deep_changed = true;
                    }
                });
            },
        );

        self.draw_arpeggiator(ui, Rect::from_min_max(pos2(x0, 794.0), pos2(x1, 858.0)));

        if deep_changed {
            self.commit_persisted_patch(patch);
        } else if patch_changed {
            self.persist_patch_only(patch);
        }
    }
    fn draw_arpeggiator(&self, ui: &mut Ui, area: Rect) {
        let mut arp = *self
            .params
            .arpeggiator
            .lock()
            .unwrap_or_else(PoisonError::into_inner);
        let before = arp;
        let stored = Arpeggiator::default();

        at(ui, area, |ui| {
            ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = 14.0;
                ui.vertical(|ui| {
                    ui.spacing_mut().item_spacing.y = 4.0;
                    ui.add(Label::caption("ARPEGGIATOR"));
                    ui.horizontal(|ui| {
                        ui.add(Capsule::new(&mut arp.on, "ON"));
                        ui.add(Capsule::new(&mut arp.latch, "LATCH"));
                        ui.add(Capsule::new(&mut arp.chord, "CHORD"));
                    });
                });
                let mut stepper =
                    |caption,
                     value: &mut u8,
                     range: (i32, i32),
                     stored: u8,
                     format: &dyn Fn(i32) -> String| {
                        let mut shown = i32::from(*value);
                        let (lo, hi) = range;
                        if named_stepper(
                            ui,
                            caption,
                            &mut shown,
                            lo,
                            hi,
                            i32::from(stored),
                            120.0,
                            format,
                            caption,
                        ) {
                            *value = shown.clamp(lo, hi) as u8;
                        }
                    };
                let name = |labels: &'static [&str]| {
                    move |i: i32| labels[(i as usize).min(labels.len() - 1)].to_owned()
                };
                stepper(
                    "STEP",
                    &mut arp.length,
                    (0, 6),
                    stored.length,
                    &name(&ARP_LENGTH_LABELS),
                );
                stepper("OCTAVES", &mut arp.octaves, (1, 4), stored.octaves, &|i| {
                    i.to_string()
                });
                stepper(
                    "DIRECTION",
                    &mut arp.direction,
                    (0, 2),
                    stored.direction,
                    &name(&ARP_DIRECTION_LABELS),
                );
                stepper("SCHEME", &mut arp.scheme, (0, 63), stored.scheme, &|i| {
                    i.to_string()
                });
            });
        });

        if arp != before {
            *self
                .params
                .arpeggiator
                .lock()
                .unwrap_or_else(PoisonError::into_inner) = arp;
            self.shared.send(Control::SetArpeggiator(arp));
        }
    }
}

/// The place in [`LFO_CLOCKS`] of `clocks`, or of the next longer one.
fn lfo_clocks_index(clocks: u8) -> i32 {
    let length = |clocks: u8| if clocks == 0 { 256 } else { u16::from(clocks) };
    LFO_CLOCKS.partition_point(|&listed| length(listed) < length(clocks)) as i32
}

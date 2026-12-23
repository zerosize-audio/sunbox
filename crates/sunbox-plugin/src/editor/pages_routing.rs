//! `ROUTING` tab: Complete Sunbox Modulation Architecture:
//! 1. 4 Analog Routing Elements (`(Source 1 + Source 2) × Modifier × Amount -> Destination`)
//! 2. 4 Assignable MIDI Controllers (`CC 0..127 / AFTER / PITCH / PRESS -> 32 CVs + Curve + Amt`)
//! 3. 8-Slot Velocity Modulation Matrix (`Velocity -> 32 CVs + Curve + Signed Amt`)

use std::sync::PoisonError;

use nih_plug::prelude::ParamSetter;
use nih_plug_egui::egui::{Align2, CornerRadius, Rect, Sense, Stroke, StrokeKind, Ui, pos2, vec2};
use zerosize_ui::{KnobSize, Label, Segment, Skin, Type, metrics, paint_tracked, rule};

use crate::editor::widgets::{at, deep_knob, named_stepper};
use crate::editor::{
    EditorUi, ROUTING_DEST_LABELS, ROUTING_MOD_LABELS, ROUTING_SRC1_LABELS, ROUTING_SRC2_LABELS,
};
use crate::engine::Control;
use crate::patch_model::{CV_DEST_NAMES, MOD_CURVE_LABELS, SingleDeepParams, format_ctrl_source};

const ROUTING_SUBVIEWS: [&str; 3] = [
    "ANALOG ROUTING (4)",
    "MIDI CONTROLLERS (4)",
    "VELOCITY MATRIX (8)",
];

impl EditorUi {
    pub(super) fn draw_routing(&mut self, ui: &mut Ui, plate: Rect, setter: &ParamSetter) {
        let x0 = plate.left() + metrics::SPACE_10;
        let x1 = plate.right() - metrics::SPACE_10;
        let span = x1 - x0;

        at(
            ui,
            Rect::from_min_size(pos2(x0, 88.0), vec2(span, 60.0)),
            |ui| {
                ui.add(Label::title("MODULATION & ROUTING").style(Type::TITLE.sized(36.0)));
                ui.add(Label::sub(
                    "4 ANALOG ROUTING ELEMENTS · 4 ASSIGNABLE MIDI CONTROLLERS · 8-SLOT VELOCITY MATRIX",
                ));
            },
        );

        at(
            ui,
            Rect::from_min_size(pos2(x0, 156.0), vec2(span, 40.0)),
            |ui| {
                ui.add(
                    Segment::new(&mut self.routing_subview, &ROUTING_SUBVIEWS).caption("MATRIX"),
                );
            },
        );
        at(
            ui,
            Rect::from_min_max(pos2(x0, 204.0), pos2(x1, 206.0)),
            rule,
        );

        match self.routing_subview {
            1 => self.draw_routing_controllers(ui, x0, x1),
            2 => self.draw_routing_velocity(ui, x0, x1),
            _ => self.draw_routing_analog(ui, x0, x1, setter),
        }
    }

    fn draw_routing_analog(&mut self, ui: &mut Ui, x0: f32, x1: f32, setter: &ParamSetter) {
        let span = x1 - x0;
        let skin = Skin::current(ui.ctx());
        let stored_extra = *self
            .shared
            .stored_extra_cc
            .lock()
            .unwrap_or_else(PoisonError::into_inner);
        let mut patch = self
            .params
            .persisted_patch
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .clone();
        let mut patch_changed = false;

        // Interactive overview strip of all 4 Analog Routing Elements (click to focus)
        let amts = [
            self.params.r1_amt.value(),
            self.params.r2_amt.value(),
            self.params.r3_amt.value(),
            self.params.r4_amt.value(),
        ];
        let gap = 16.0;
        let card_w = (span - gap * 3.0) / 4.0;
        for (i, &amt) in amts.iter().enumerate() {
            let rect = Rect::from_min_size(
                pos2(x0 + i as f32 * (card_w + gap), 220.0),
                vec2(card_w, 72.0),
            );
            let resp = ui.interact(rect, ui.id().with(("rout_card", i)), Sense::click());
            let selected = self.routing_slot == i;
            let s = patch.routing_slots[i];
            let active = s[3] != 0 && s[2] != 0 && (s[0] != 0 || s[1] != 0);
            let p = ui.painter();
            if selected {
                p.rect_filled(rect, CornerRadius::same(metrics::RADIUS_MD), skin.field());
            }
            p.rect_stroke(
                rect,
                CornerRadius::same(metrics::RADIUS_MD),
                Stroke::new(
                    if selected { 1.5_f32 } else { 1.0_f32 },
                    if selected {
                        skin.accent
                    } else if resp.hovered() {
                        skin.ink_2()
                    } else {
                        skin.line_hi()
                    },
                ),
                StrokeKind::Inside,
            );
            paint_tracked(
                p,
                pos2(rect.left() + 14.0, rect.top() + 22.0),
                Align2::LEFT_CENTER,
                &format!("R{} · AMT {amt:03}", i + 1),
                Type::CAPTION,
                if selected { skin.accent } else { skin.ink },
            );
            let formula = if active {
                let s1 = ROUTING_SRC1_LABELS[usize::from(s[0].min(8))];
                let s2 = ROUTING_SRC2_LABELS[usize::from(s[1].min(8))];
                let md = ROUTING_MOD_LABELS[usize::from(s[2].min(8))];
                paint_tracked(
                    p,
                    pos2(rect.right() - 14.0, rect.top() + 22.0),
                    Align2::RIGHT_CENTER,
                    &format!("→ {}", ROUTING_DEST_LABELS[usize::from(s[3].min(8))]),
                    Type::SUBLABEL,
                    skin.ink_2(),
                );
                let src_part = match (s[0] != 0, s[1] != 0) {
                    (true, true) => format!("{s1}+{s2}"),
                    (true, false) => s1.to_owned(),
                    (false, true) => s2.to_owned(),
                    (false, false) => "OFF".to_owned(),
                };
                if s[2] == 1 {
                    src_part
                } else {
                    format!("{src_part} × {md}")
                }
            } else {
                "BYPASSED (OFF)".to_owned()
            };
            paint_tracked(
                p,
                pos2(rect.left() + 14.0, rect.bottom() - 20.0),
                Align2::LEFT_CENTER,
                &formula,
                Type::SUBLABEL,
                if active { skin.ink_2() } else { skin.ink_3() },
            );
            if resp.clicked() && !selected {
                self.routing_slot = i;
                self.shared.send(Control::ControlChange {
                    cc: 75,
                    value: i as u8,
                });
            }
        }

        // Active Routing Slot Crosspoint Selectors (CC 75 + CC 31/62/63/68).
        // Verified against `SUNOS_202.MID` `0x41AD..0x41DD`: CC values `1..=8` are inverted by
        // the firmware (`reg = (~(cc - 1)) & 7 = 8 - cc`), while `0` maps to `0x08` (OFF).
        // Sending `enc_cc(v) = if v == 0 { 0 } else { 9 - v }` writes exact hardware `reg = v - 1`!
        let enc_cc = |v: u8| -> u8 { if v == 0 { 0 } else { 9 - v.min(8) } };
        let slot = &mut patch.routing_slots[self.routing_slot.min(3)];
        at(
            ui,
            Rect::from_min_size(pos2(x0, 314.0), vec2(span, 224.0)),
            |ui| {
                ui.spacing_mut().item_spacing.y = 18.0;
                let mut s1 = usize::from(slot[0].min(8));
                if ui
                    .add(
                        Segment::new(&mut s1, &ROUTING_SRC1_LABELS)
                            .caption("SOURCE 1")
                            .gap(20.0),
                    )
                    .changed()
                {
                    slot[0] = s1 as u8;
                    self.shared.send(Control::ControlChange {
                        cc: 75,
                        value: self.routing_slot as u8,
                    });
                    // Auto-enable direct `CONST` modifier (1) when picking a Source on a fresh slot
                    if slot[0] != 0 && slot[2] == 0 {
                        slot[2] = 1;
                        self.shared.send(Control::ControlChange {
                            cc: 63,
                            value: enc_cc(slot[2]),
                        });
                    }
                    self.shared.send(Control::ControlChange {
                        cc: 31,
                        value: enc_cc(slot[0]),
                    });
                    patch_changed = true;
                }
                let mut s2 = usize::from(slot[1].min(8));
                if ui
                    .add(
                        Segment::new(&mut s2, &ROUTING_SRC2_LABELS)
                            .caption("SOURCE 2")
                            .gap(20.0),
                    )
                    .changed()
                {
                    slot[1] = s2 as u8;
                    self.shared.send(Control::ControlChange {
                        cc: 75,
                        value: self.routing_slot as u8,
                    });
                    if slot[1] != 0 && slot[2] == 0 {
                        slot[2] = 1;
                        self.shared.send(Control::ControlChange {
                            cc: 63,
                            value: enc_cc(slot[2]),
                        });
                    }
                    self.shared.send(Control::ControlChange {
                        cc: 62,
                        value: enc_cc(slot[1]),
                    });
                    patch_changed = true;
                }
                let mut md = usize::from(slot[2].min(8));
                if ui
                    .add(
                        Segment::new(&mut md, &ROUTING_MOD_LABELS)
                            .caption("MODIFIER")
                            .gap(16.0),
                    )
                    .changed()
                {
                    slot[2] = md as u8;
                    self.shared.send(Control::ControlChange {
                        cc: 75,
                        value: self.routing_slot as u8,
                    });
                    self.shared.send(Control::ControlChange {
                        cc: 63,
                        value: enc_cc(slot[2]),
                    });
                    patch_changed = true;
                }
                let mut dst = usize::from(slot[3].min(8));
                if ui
                    .add(
                        Segment::new(&mut dst, &ROUTING_DEST_LABELS)
                            .caption("DEST    ")
                            .gap(16.0),
                    )
                    .changed()
                {
                    slot[3] = dst as u8;
                    self.shared.send(Control::ControlChange {
                        cc: 75,
                        value: self.routing_slot as u8,
                    });
                    if slot[3] != 0 && slot[2] == 0 {
                        slot[2] = 1;
                        self.shared.send(Control::ControlChange {
                            cc: 63,
                            value: enc_cc(slot[2]),
                        });
                    }
                    self.shared.send(Control::ControlChange {
                        cc: 68,
                        value: enc_cc(slot[3]),
                    });
                    patch_changed = true;
                }
            },
        );

        if patch_changed {
            self.persist_patch_only(patch);
        }

        at(
            ui,
            Rect::from_min_max(pos2(x0, 558.0), pos2(x1, 560.0)),
            rule,
        );

        let r_knobs = [
            ("R1 AMOUNT", &self.params.r1_amt, 40u8, stored_extra[0]),
            ("R2 AMOUNT", &self.params.r2_amt, 41u8, stored_extra[1]),
            ("R3 AMOUNT", &self.params.r3_amt, 42u8, stored_extra[2]),
            ("R4 AMOUNT", &self.params.r4_amt, 43u8, stored_extra[3]),
        ];
        for (i, (lbl, param, cc, st)) in r_knobs.into_iter().enumerate() {
            let cx = x0 + span * (i as f32 + 0.5) / 4.0;
            at(
                ui,
                Rect::from_center_size(pos2(cx, 712.0), vec2(180.0, 186.0)),
                |ui| {
                    ui.vertical_centered(|ui| {
                        self.set_param_knob(ui, setter, param, cc, lbl, "", st, KnobSize::Large);
                    });
                },
            );
        }
    }

    fn draw_routing_controllers(&mut self, ui: &mut Ui, x0: f32, x1: f32) {
        let span = x1 - x0;
        let skin = Skin::current(ui.ctx());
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
        let mut changed = false;

        let row_h = 138.0;
        let gap = 14.0;
        let start_y = 224.0;

        for i in 0..4 {
            let rect = Rect::from_min_size(
                pos2(x0, start_y + i as f32 * (row_h + gap)),
                vec2(span, row_h),
            );
            let p = ui.painter();
            p.rect_stroke(
                rect,
                CornerRadius::same(metrics::RADIUS_MD),
                Stroke::new(1.0_f32, skin.line()),
                StrokeKind::Inside,
            );

            let slot = &mut patch.deep.ctrl_matrix[i];
            let rslot = ref_deep.ctrl_matrix[i];

            at(ui, rect.shrink2(vec2(24.0, 16.0)), |ui| {
                ui.horizontal_centered(|ui| {
                    ui.spacing_mut().item_spacing.x = 32.0;

                    ui.vertical(|ui| {
                        ui.add_space(20.0);
                        ui.add(Label::section(&format!("CTRL {}", i + 1)));
                        ui.add(Label::sub("ASSIGNABLE MIDI"));
                    });

                    let mut src = i32::from(slot.source.min(130));
                    if named_stepper(
                        ui,
                        "MIDI SOURCE",
                        &mut src,
                        0,
                        130,
                        i32::from(rslot.source.min(130)),
                        164.0,
                        &format_ctrl_source,
                        ("ctrl-src", i),
                    ) {
                        slot.source = src.clamp(0, 130) as u8;
                        changed = true;
                    }

                    let mut dst = i32::from(slot.dest.min(31));
                    if named_stepper(
                        ui,
                        "DESTINATION CV",
                        &mut dst,
                        0,
                        31,
                        i32::from(rslot.dest.min(31)),
                        182.0,
                        &|v| CV_DEST_NAMES[v.clamp(0, 31) as usize].to_owned(),
                        ("ctrl-dst", i),
                    ) {
                        slot.dest = dst.clamp(0, 31) as u8;
                        changed = true;
                    }

                    ui.vertical(|ui| {
                        ui.add_space(16.0);
                        let mut crv = usize::from(slot.curve.min(3));
                        if ui
                            .add(
                                Segment::new(&mut crv, &MOD_CURVE_LABELS)
                                    .caption("CURVE")
                                    .gap(16.0),
                            )
                            .changed()
                        {
                            slot.curve = crv as u8;
                            changed = true;
                        }
                    });

                    let mut amt = i32::from(slot.amount);
                    if deep_knob(
                        ui,
                        &mut amt,
                        -128..=127,
                        i32::from(rslot.amount),
                        "AMOUNT",
                        KnobSize::Small,
                        true,
                        None,
                        ("ctrl-amt", i),
                    ) {
                        slot.amount = amt.clamp(-128, 127) as i8;
                        changed = true;
                    }
                });
            });
        }

        if changed {
            self.commit_persisted_patch(patch);
        }
    }

    fn draw_routing_velocity(&mut self, ui: &mut Ui, x0: f32, x1: f32) {
        let span = x1 - x0;
        let skin = Skin::current(ui.ctx());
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
        let mut changed = false;

        let gap_x = 24.0;
        let gap_y = 14.0;
        let cell_w = (span - gap_x) * 0.5;
        let cell_h = 138.0;
        let start_y = 224.0;

        for i in 0..8 {
            let col = i % 2;
            let row = i / 2;
            let rect = Rect::from_min_size(
                pos2(
                    x0 + col as f32 * (cell_w + gap_x),
                    start_y + row as f32 * (cell_h + gap_y),
                ),
                vec2(cell_w, cell_h),
            );
            let p = ui.painter();
            p.rect_stroke(
                rect,
                CornerRadius::same(metrics::RADIUS_MD),
                Stroke::new(1.0_f32, skin.line()),
                StrokeKind::Inside,
            );

            let slot = &mut patch.deep.vel_matrix[i];
            let rslot = ref_deep.vel_matrix[i];

            at(ui, rect.shrink2(vec2(18.0, 12.0)), |ui| {
                ui.horizontal_centered(|ui| {
                    ui.spacing_mut().item_spacing.x = 18.0;

                    ui.vertical(|ui| {
                        ui.spacing_mut().item_spacing.y = 8.0;
                        ui.horizontal(|ui| {
                            ui.spacing_mut().item_spacing.x = 14.0;
                            ui.add(Label::section(&format!("VEL {}", i + 1)));
                            let mut dst = i32::from(slot.dest.min(31));
                            if named_stepper(
                                ui,
                                "",
                                &mut dst,
                                0,
                                31,
                                i32::from(rslot.dest.min(31)),
                                172.0,
                                &|v| CV_DEST_NAMES[v.clamp(0, 31) as usize].to_owned(),
                                ("vel-dst", i),
                            ) {
                                slot.dest = dst.clamp(0, 31) as u8;
                                changed = true;
                            }
                        });
                        let mut crv = usize::from(slot.curve.min(3));
                        if ui
                            .add(
                                Segment::new(&mut crv, &MOD_CURVE_LABELS)
                                    .caption("CURVE")
                                    .gap(12.0),
                            )
                            .changed()
                        {
                            slot.curve = crv as u8;
                            changed = true;
                        }
                    });

                    ui.with_layout(
                        nih_plug_egui::egui::Layout::right_to_left(
                            nih_plug_egui::egui::Align::Center,
                        ),
                        |ui| {
                            let mut amt = i32::from(slot.amount);
                            if deep_knob(
                                ui,
                                &mut amt,
                                -128..=127,
                                i32::from(rslot.amount),
                                "AMT",
                                KnobSize::Small,
                                true,
                                None,
                                ("vel-amt", i),
                            ) {
                                slot.amount = amt.clamp(-128, 127) as i8;
                                changed = true;
                            }
                        },
                    );
                });
            });
        }

        if changed {
            self.commit_persisted_patch(patch);
        }
    }
}

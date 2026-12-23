//! `PATCHES` tab: 256 Single Presets (Bank A 001–128 + Bank B 129–256) with search filter,
//! 12-char Patch Name, Store/Revert/Init, `.mid`/`.syx` Import, `.syx` Export, AND full 128-slot 8-Part
//! Multi Preset Editor (`docs/SYSEX_MAP.md` §4 & §4.1).

use std::sync::PoisonError;
use std::sync::atomic::Ordering;

use nih_plug::prelude::ParamSetter;
use nih_plug_egui::egui::{Align2, CornerRadius, Rect, Sense, Stroke, StrokeKind, Ui, pos2, vec2};
use zerosize_ui::{
    Button, Capsule, Field, Label, Segment, Skin, Type, metrics, paint_tracked, rule, table_header,
};

use crate::editor::widgets::{at, draw_typed_pill, named_stepper};
use crate::editor::{DialogKind, EditorUi};
use crate::engine::Control;
use crate::patch_model::{MultiPatch, OUTPUT_LABELS};

impl EditorUi {
    pub(super) fn draw_patches(&mut self, ui: &mut Ui, plate: Rect, setter: &ParamSetter) {
        let x0 = plate.left() + metrics::SPACE_10;
        let x1 = plate.right() - metrics::SPACE_10;
        let span = x1 - x0;

        let mut patch = self
            .params
            .persisted_patch
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .clone();
        let mut mode_idx = usize::from(patch.multi_mode);

        at(
            ui,
            Rect::from_min_size(pos2(x0, 88.0), vec2(span, 60.0)),
            |ui| {
                ui.add(Label::title("PATCHES & MULTI").style(Type::TITLE.sized(36.0)));
                let hint =
                    "256 SINGLE PRESETS (BANK A/B) · 128 MULTI PRESETS (8-PART) · LIVE SYSEX";
                ui.add(match &self.notice {
                    Some((msg, true)) => Label::sub(msg).color(Skin::current(ui.ctx()).danger),
                    Some((msg, false)) => Label::sub(msg),
                    None => Label::sub(hint),
                });
            },
        );

        let mut import_clicked = false;
        let mut export_clicked = false;
        let mut init_clicked = false;
        let mut store_clicked = false;
        let mut revert_clicked = false;
        let mut mode_switched = false;
        let mut name_changed = false;

        // Mode & Action Bar
        at(
            ui,
            Rect::from_min_size(pos2(x0, 156.0), vec2(span, 44.0)),
            |ui| {
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 14.0;
                    if ui
                        .add(
                            Segment::new(&mut mode_idx, &["SINGLE (256)", "MULTI (128)"])
                                .caption("MODE")
                                .gap(16.0),
                        )
                        .changed()
                    {
                        patch.multi_mode = mode_idx == 1;
                        mode_switched = true;
                    }

                    ui.add_space(8.0);
                    let name_buf = if patch.multi_mode {
                        &mut patch.multi.name
                    } else {
                        &mut self.patch_name_buf
                    };
                    if ui.add(Field::editable(name_buf).width(210.0)).changed() {
                        let trimmed: String = name_buf.chars().take(12).collect();
                        name_buf.clone_from(&trimmed);
                        if !patch.multi_mode {
                            patch.name = trimmed;
                        }
                        name_changed = true;
                    }
                    ui.add_space(6.0);

                    if !patch.multi_mode {
                        if ui.add(Button::new("STORE").strong(true)).clicked() {
                            store_clicked = true;
                        }
                        if ui.add(Button::new("REVERT")).clicked() {
                            revert_clicked = true;
                        }
                    }
                    if ui.add(Button::new("IMPORT")).clicked() {
                        import_clicked = true;
                    }
                    if ui.add(Button::new("EXPORT .SYX")).clicked() {
                        export_clicked = true;
                    }
                    if ui.add(Button::new("INIT")).clicked() {
                        init_clicked = true;
                    }
                });
            },
        );

        if mode_switched {
            let mw = patch.multi.to_words();
            let multi_en = patch.multi_mode;
            let multi_idx = patch.multi.index;
            self.persist_patch_only(patch.clone());
            self.shared.send(Control::SetMultiMode {
                enabled: multi_en,
                multi_idx,
                multi_words: Box::new(mw),
            });
        } else if name_changed {
            if patch.multi_mode {
                let mw = patch.multi.to_words();
                let multi_idx = patch.multi.index;
                self.persist_patch_only(patch.clone());
                self.shared.send(Control::SetMultiMode {
                    enabled: true,
                    multi_idx,
                    multi_words: Box::new(mw),
                });
            } else {
                self.shared
                    .patch_name
                    .lock()
                    .unwrap_or_else(PoisonError::into_inner)
                    .clone_from(&patch.name);
                self.commit_persisted_patch(patch.clone());
            }
        }

        if store_clicked {
            let slot = self.shared.program_index.load(Ordering::Relaxed);
            let words = self.pack_current_single_words(&mut patch);
            self.persist_patch_only(patch.clone());
            self.shared.send(Control::StoreSinglePreset {
                slot,
                words: Box::new(words),
            });
            self.notice = Some((
                format!("STORED '{}' TO SLOT {:03}", patch.name, u16::from(slot) + 1),
                false,
            ));
        }
        if revert_clicked {
            let ref_w = *self
                .shared
                .reference_words
                .lock()
                .unwrap_or_else(PoisonError::into_inner);
            self.apply_imported_patch_words(&ref_w, setter);
            self.notice = Some(("REVERTED TO LOADED PRESET".to_owned(), false));
        }
        if import_clicked {
            self.open_file_dialog(DialogKind::ImportPatch);
        }
        if export_clicked {
            self.open_file_dialog(DialogKind::ExportPatch);
        }
        if init_clicked {
            if patch.multi_mode {
                patch.multi = MultiPatch::default();
                let mw = patch.multi.to_words();
                self.persist_patch_only(patch.clone());
                self.shared.send(Control::SetMultiMode {
                    enabled: true,
                    multi_idx: patch.multi.index,
                    multi_words: Box::new(mw),
                });
            } else {
                self.init_patch(setter);
            }
        }

        at(
            ui,
            Rect::from_min_max(pos2(x0, 210.0), pos2(x1, 212.0)),
            rule,
        );

        if patch.multi_mode {
            self.draw_multi_editor(ui, x0, x1, patch);
        } else {
            self.draw_single_browser(ui, x0, x1);
        }
    }

    fn draw_single_browser(&mut self, ui: &mut Ui, x0: f32, x1: f32) {
        let span = x1 - x0;
        let cur = self.shared.program_index.load(Ordering::Relaxed);
        let skin = Skin::current(ui.ctx());

        let mut bank_idx = usize::from(self.patch_bank_b);
        let mut block = self.patch_block.min(3);
        let block_labels = if self.patch_bank_b {
            ["129–160", "161–192", "193–224", "225–256"]
        } else {
            ["001–032", "033–064", "065–096", "097–128"]
        };

        at(
            ui,
            Rect::from_min_size(pos2(x0, 224.0), vec2(span, 42.0)),
            |ui| {
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 20.0;
                    ui.add(Label::caption("FILTER"));
                    ui.add(Field::editable(&mut self.patch_search).width(210.0));
                    if ui
                        .add(
                            Segment::new(&mut bank_idx, &["BANK A", "BANK B"])
                                .caption("BANK")
                                .gap(14.0),
                        )
                        .changed()
                    {
                        self.patch_bank_b = bank_idx == 1;
                    }
                    if ui
                        .add(
                            Segment::new(&mut block, &block_labels)
                                .caption("PAGE")
                                .gap(14.0),
                        )
                        .changed()
                    {
                        self.patch_block = block;
                    }
                });
            },
        );

        let names = self
            .shared
            .preset_names
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .clone();
        let needle = self.patch_search.trim().to_uppercase();

        let cols = 8;
        let rows = 4;
        let gap = 12.0;
        let cell_w = (span - gap * (cols - 1) as f32) / cols as f32;
        let cell_h = 124.0;
        let start_y = 282.0;
        let base_slot = if self.patch_bank_b { 128usize } else { 0usize } + self.patch_block * 32;

        for r in 0..rows {
            for c in 0..cols {
                let slot_idx = base_slot + r * cols + c;
                let prog = slot_idx as u8;
                let rect = Rect::from_min_size(
                    pos2(
                        x0 + c as f32 * (cell_w + gap),
                        start_y + r as f32 * (cell_h + gap),
                    ),
                    vec2(cell_w, cell_h),
                );
                let resp =
                    ui.interact(rect, ui.id().with(("patch_cell_256", prog)), Sense::click());
                let active = cur == prog;
                let slot_name = names.get(slot_idx).map_or("Init Single", String::as_str);
                let matches = needle.is_empty()
                    || slot_name.to_uppercase().contains(&needle)
                    || format!("{:03}", slot_idx + 1).contains(&needle);

                let p = ui.painter();
                if active {
                    p.rect_filled(rect, CornerRadius::same(metrics::RADIUS_MD), skin.field());
                }
                p.rect_stroke(
                    rect,
                    CornerRadius::same(metrics::RADIUS_MD),
                    Stroke::new(
                        if active { 1.5_f32 } else { 1.0_f32 },
                        if active {
                            skin.accent
                        } else if resp.hovered() {
                            skin.ink_2()
                        } else if matches {
                            skin.line_hi()
                        } else {
                            skin.line()
                        },
                    ),
                    StrokeKind::Inside,
                );
                let bank_ch = if slot_idx >= 128 { 'B' } else { 'A' };
                paint_tracked(
                    p,
                    pos2(rect.left() + 12.0, rect.top() + 26.0),
                    Align2::LEFT_CENTER,
                    &format!("{bank_ch}·{:03}", (slot_idx % 128) + 1),
                    Type::READOUT,
                    if active {
                        skin.accent
                    } else if matches {
                        skin.ink
                    } else {
                        skin.ink_off()
                    },
                );
                paint_tracked(
                    p,
                    pos2(rect.left() + 12.0, rect.bottom() - 28.0),
                    Align2::LEFT_CENTER,
                    &slot_name.to_uppercase(),
                    Type::SUBLABEL,
                    if matches {
                        skin.ink_2()
                    } else {
                        skin.ink_off()
                    },
                );

                if resp.clicked() {
                    self.shared.send(Control::SelectSinglePreset(prog));
                }
            }
        }
    }

    fn draw_multi_editor(
        &mut self,
        ui: &mut Ui,
        x0: f32,
        x1: f32,
        mut patch: crate::params::PersistedPatch,
    ) {
        let span = x1 - x0;
        let skin = Skin::current(ui.ctx());
        let mut multi_changed = false;
        let mut loaded_multi = None;

        at(
            ui,
            Rect::from_min_size(pos2(x0, 224.0), vec2(span, 44.0)),
            |ui| {
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 20.0;
                    let mut m_idx = i32::from(patch.multi.index & 0x7F);
                    if named_stepper(
                        ui,
                        "",
                        &mut m_idx,
                        0,
                        127,
                        0,
                        164.0,
                        &|v| format!("MULTI {:03}", v + 1),
                        "multi-slot-idx",
                    ) {
                        let index = m_idx.clamp(0, 127) as u8;
                        let words = self
                            .shared
                            .multi_presets
                            .lock()
                            .unwrap_or_else(PoisonError::into_inner)[usize::from(index)];
                        patch.multi = MultiPatch::from_words(index, &words);
                        loaded_multi = Some(words);
                    }
                    ui.add(Label::sub(
                        "8-PART MULTITIMBRAL ALLOCATION · SINGLE PRG · MIDI CH · VOL · OUT · TRANSPOSE · PAN",
                    ));
                });
            },
        );

        // Column headers via `zerosize_ui::table_header`
        let col_x = [
            x0 + 12.0,   // PART + VOICE EN
            x0 + 178.0,  // SINGLE PRG
            x0 + 366.0,  // MIDI CH
            x0 + 522.0,  // VOLUME
            x0 + 668.0,  // OUTPUT
            x0 + 846.0,  // TRANSPOSE
            x0 + 1018.0, // PAN
        ];
        let columns = [
            ("PART / VOICE", col_x[0] - x0),
            ("SINGLE PROGRAM", col_x[1] - x0),
            ("MIDI CH", col_x[2] - x0),
            ("VOLUME", col_x[3] - x0),
            ("OUTPUT BUS", col_x[4] - x0),
            ("TRANSPOSE", col_x[5] - x0),
            ("VOICE PAN", col_x[6] - x0),
        ];
        at(
            ui,
            Rect::from_min_size(pos2(x0, 276.0), vec2(span, 24.0)),
            |ui| {
                table_header(ui, &columns);
            },
        );

        let row_h = 62.0;
        let gap = 6.0;
        let start_y = 304.0;
        for i in 0..8 {
            let rect = Rect::from_min_size(
                pos2(x0, start_y + i as f32 * (row_h + gap)),
                vec2(span, row_h),
            );
            ui.painter().rect_stroke(
                rect,
                CornerRadius::same(metrics::RADIUS_SM),
                Stroke::new(1.0_f32, skin.line()),
                StrokeKind::Inside,
            );
            let part = &mut patch.multi.parts[i];

            // Part voice toggle
            at(
                ui,
                Rect::from_min_size(pos2(col_x[0], rect.top() + 13.0), vec2(150.0, 36.0)),
                |ui| {
                    if ui
                        .add(Capsule::new(
                            &mut part.voice_enabled,
                            &format!("PART {}", i + 1),
                        ))
                        .changed()
                    {
                        multi_changed = true;
                    }
                },
            );

            // Assigned Single Program (0..=255)
            at(
                ui,
                Rect::from_min_size(pos2(col_x[1], rect.top() + 15.0), vec2(170.0, 34.0)),
                |ui| {
                    let mut prg = i32::from(part.single_program);
                    if named_stepper(
                        ui,
                        "",
                        &mut prg,
                        0,
                        255,
                        i as i32,
                        166.0,
                        &|v| {
                            let bank = if v >= 128 { 'B' } else { 'A' };
                            format!("{bank}·{:03}", (v % 128) + 1)
                        },
                        ("multi-prg", i),
                    ) {
                        part.single_program = prg.clamp(0, 255) as u8;
                        multi_changed = true;
                    }
                },
            );

            // MIDI Channel (1..=16)
            at(
                ui,
                Rect::from_min_size(pos2(col_x[2], rect.top() + 15.0), vec2(138.0, 34.0)),
                |ui| {
                    let mut ch = i32::from(part.midi_channel & 0x0F);
                    if named_stepper(
                        ui,
                        "",
                        &mut ch,
                        0,
                        15,
                        i as i32,
                        134.0,
                        &|v| format!("CH {:02}", v + 1),
                        ("multi-ch", i),
                    ) {
                        part.midi_channel = ch.clamp(0, 15) as u8;
                        multi_changed = true;
                    }
                },
            );

            // Volume (0..=127)
            at(
                ui,
                Rect::from_min_size(pos2(col_x[3], rect.top() + 15.0), vec2(126.0, 34.0)),
                |ui| {
                    let mut vol = i32::from(part.volume.min(127));
                    if draw_typed_pill(
                        ui,
                        "",
                        &mut vol,
                        0,
                        127,
                        127,
                        116.0,
                        &|v| format!("{v:03}"),
                        ("multi-vol", i),
                    ) {
                        part.volume = vol.clamp(0, 127) as u8;
                        multi_changed = true;
                    }
                },
            );

            // Output Bus (MIX / OUT 1..8)
            at(
                ui,
                Rect::from_min_size(pos2(col_x[4], rect.top() + 15.0), vec2(158.0, 34.0)),
                |ui| {
                    let mut out_no = i32::from(part.output.min(8));
                    if named_stepper(
                        ui,
                        "",
                        &mut out_no,
                        0,
                        8,
                        (i + 1) as i32,
                        154.0,
                        &|v| OUTPUT_LABELS[v.clamp(0, 8) as usize].to_owned(),
                        ("multi-out", i),
                    ) {
                        part.output = out_no.clamp(0, 8) as u8;
                        multi_changed = true;
                    }
                },
            );

            // Transpose (-24..=+24 st)
            at(
                ui,
                Rect::from_min_size(pos2(col_x[5], rect.top() + 15.0), vec2(152.0, 34.0)),
                |ui| {
                    let mut tr = i32::from(part.transpose.clamp(-24, 24));
                    if named_stepper(
                        ui,
                        "",
                        &mut tr,
                        -24,
                        24,
                        0,
                        146.0,
                        &|v| {
                            if v > 0 {
                                format!("+{v} ST")
                            } else {
                                format!("{v} ST")
                            }
                        },
                        ("multi-tr", i),
                    ) {
                        part.transpose = tr.clamp(-24, 24) as i8;
                        multi_changed = true;
                    }
                },
            );

            // Voice Pan (0..=127 -> L64..C..R63)
            at(
                ui,
                Rect::from_min_size(pos2(col_x[6], rect.top() + 15.0), vec2(142.0, 34.0)),
                |ui| {
                    let mut pan = i32::from(part.pan.min(127));
                    let def_pan = if i % 2 == 0 { 80 } else { 48 };
                    if draw_typed_pill(
                        ui,
                        "",
                        &mut pan,
                        0,
                        127,
                        def_pan,
                        128.0,
                        &|v| {
                            let d = v - 64;
                            match d.cmp(&0) {
                                std::cmp::Ordering::Equal => "CENTER".to_owned(),
                                std::cmp::Ordering::Less => format!("L{:02}", -d),
                                std::cmp::Ordering::Greater => format!("R{d:02}"),
                            }
                        },
                        ("multi-pan", i),
                    ) {
                        part.pan = pan.clamp(0, 127) as u8;
                        multi_changed = true;
                    }
                },
            );
        }

        if multi_changed || loaded_multi.is_some() {
            // A freshly loaded multi is sent as stored, including fields the editor does not show.
            let mw = loaded_multi.unwrap_or_else(|| patch.multi.to_words());
            let m_idx = patch.multi.index;
            self.persist_patch_only(patch);
            self.shared.send(Control::SetMultiMode {
                enabled: true,
                multi_idx: m_idx,
                multi_words: Box::new(mw),
            });
        }
    }
}

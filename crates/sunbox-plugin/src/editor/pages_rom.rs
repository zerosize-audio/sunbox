//! `ROM` tab: Sunbox RCO Wave Flash ROM Builder & Custom `.wav` / `.bin` Wave Loader
//! (mandatory when `has_pcm_rom = true`).
//!
//! Users can:
//! - Use the built-in open CC0 1.0 Public Domain 8-bank Wave Flash out of the box,
//! - Import any 8/16/24/32-bit PCM or 32/64-bit IEEE float (incl. `WAVE_FORMAT_EXTENSIBLE`)
//!   `.wav` file into any Wave Bank (`1..8`) & Slot (`1..252`) as a single-cycle 256-sample
//!   wavetable or multi-page PCM wave (honoring RIFF `smpl` loop points!),
//! - Load an external 1 MB / 128 KB hardware `.bin` Wave ROM dump,
//! - Export their custom-built 8-bank 1 MB `.bin` Wave ROM to disk, and
//! - Audition any wave slot immediately on RCO 1!

use std::sync::PoisonError;
use std::sync::atomic::Ordering;

use nih_plug::prelude::ParamSetter;
use nih_plug_egui::egui::{Align2, CornerRadius, Rect, Sense, Stroke, StrokeKind, Ui, pos2, vec2};
use zerosize_ui::{Button, DotGraph, Label, Segment, Skin, Type, metrics, paint_tracked, rule};

use crate::editor::widgets::{at, named_stepper};
use crate::editor::{DialogKind, EditorUi};
use crate::engine::Control;
use crate::patch_model::WAVE_BANK_NAMES;
use crate::wav_rom::WaveImportMode;

impl EditorUi {
    pub(super) fn draw_rom(&mut self, ui: &mut Ui, plate: Rect, setter: &ParamSetter) {
        let x0 = plate.left() + metrics::SPACE_10;
        let x1 = plate.right() - metrics::SPACE_10;
        let span = x1 - x0;
        let skin = Skin::current(ui.ctx());

        let rom_custom = self.shared.wave_rom_custom.load(Ordering::Relaxed);
        let rom_status = if rom_custom {
            "ACTIVE: CUSTOM / USER WAVE ROM"
        } else {
            "ACTIVE: BUILT-IN CC0 1.0 PUBLIC DOMAIN 8-BANK WAVE FLASH"
        };

        at(
            ui,
            Rect::from_min_size(pos2(x0, 88.0), vec2(span, 60.0)),
            |ui| {
                ui.add(Label::title("RCO WAVE ROM BUILDER").style(Type::TITLE.sized(36.0)));
                ui.add(Label::sub(&format!(
                    "8 BANKS × 252 WAVES × 256 SAMPLES (16-BIT Q15) · {rom_status}"
                )));
            },
        );

        let mut import_wav = false;
        let mut load_bin = false;
        let mut export_bin = false;
        let mut restore_cc0 = false;
        let mut audition_on_rco1 = false;

        // Bank selector & ROM action bar
        let bank_labels = ["B1", "B2", "B3", "B4", "B5", "B6", "B7", "B8"];
        let mut bank_idx = usize::from(self.rom_bank.min(7));
        at(
            ui,
            Rect::from_min_size(pos2(x0, 158.0), vec2(span, 86.0)),
            |ui| {
                ui.spacing_mut().item_spacing.y = 12.0;
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 24.0;
                    if ui
                        .add(Segment::new(&mut bank_idx, &bank_labels).caption("WAVE BANK"))
                        .changed()
                    {
                        self.rom_bank = bank_idx as u8;
                    }
                    if !rom_custom {
                        ui.add(Label::sub(WAVE_BANK_NAMES[bank_idx]));
                    }
                });
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 14.0;
                    if ui
                        .add(Button::new("IMPORT .WAV INTO SLOT").strong(true))
                        .clicked()
                    {
                        import_wav = true;
                    }
                    if ui.add(Button::new("LOAD WAVESET .MID / .BIN")).clicked() {
                        load_bin = true;
                    }
                    if ui.add(Button::new("EXPORT .BIN ROM")).clicked() {
                        export_bin = true;
                    }
                    if ui.add(Button::new("RESTORE CC0 DEFAULT")).clicked() {
                        restore_cc0 = true;
                    }
                });
            },
        );

        // Request live WaveFlash sample snapshot for the inspected (rom_bank, rom_wave)
        let patch_cur = self
            .params
            .persisted_patch
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .clone();
        self.request_wave_preview_if_needed(
            patch_cur.rco_bank & 7,
            patch_cur.deep.rco1_wave_full.min(251),
            patch_cur.deep.rco2_wave_full.min(251),
        );
        let snap = self
            .shared
            .wave_preview
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .clone();

        // Middle Section: Slot Controls (left 350 px) + Large Live Q15 Waveform Inspector (right 798 px)
        let left_w = 350.0;
        let right_x = x0 + left_w + 32.0;
        let right_w = x1 - right_x;

        at(
            ui,
            Rect::from_min_size(pos2(x0, 260.0), vec2(left_w, 340.0)),
            |ui| {
                ui.spacing_mut().item_spacing.y = 14.0;
                ui.add(Label::section("WAVE SLOT & WAV IMPORT"));

                let mut slot = i32::from(self.rom_wave.min(251));
                if named_stepper(
                    ui,
                    "INSPECT / TARGET SLOT (1..252)",
                    &mut slot,
                    0,
                    251,
                    2,
                    220.0,
                    &|v| format!("WAVE #{:03}", v + 1),
                    "rom-wave-slot",
                ) {
                    self.rom_wave = slot.clamp(0, 251) as u8;
                }

                let mut mode_idx = match self.rom_import_mode {
                    WaveImportMode::SingleCycle => 0,
                    WaveImportMode::MultiPagePcm => 1,
                };
                if ui
                    .add(
                        Segment::new(&mut mode_idx, &["SINGLE CYCLE", "MULTI-PAGE"])
                            .caption("MODE")
                            .gap(16.0),
                    )
                    .changed()
                {
                    self.rom_import_mode = if mode_idx == 1 {
                        WaveImportMode::MultiPagePcm
                    } else {
                        WaveImportMode::SingleCycle
                    };
                }

                let mut loop_idx = usize::from(!self.rom_use_smpl_loop);
                if ui
                    .add(
                        Segment::new(&mut loop_idx, &["LOOPED (SMPL)", "ONE-SHOT"])
                            .caption("LOOP")
                            .gap(16.0),
                    )
                    .changed()
                {
                    self.rom_use_smpl_loop = loop_idx == 0;
                }

                if ui
                    .add(Button::new("AUDITION ON RCO 1").width(220.0))
                    .clicked()
                {
                    audition_on_rco1 = true;
                }

                if let Some(info) = &self.rom_last_import {
                    ui.add(Label::caption("LAST IMPORT"));
                    ui.add(Label::sub(info));
                } else {
                    ui.add(Label::sub("SUPPORTS 8/16/24/32 PCM · 32/64 FLOAT · SMPL LOOP"));
                }

                if let Some((msg, is_err)) = &self.notice {
                    let mut l = Label::sub(msg);
                    if *is_err {
                        l = l.color(skin.danger);
                    }
                    ui.add(l);
                }
            },
        );

        let pts: Vec<[f32; 2]> = (0..256)
            .map(|i| {
                let x = i as f32 / 255.0;
                let y = (snap.rom_samples[i] * 0.45 + 0.5).clamp(0.03, 0.97);
                [x, y]
            })
            .collect();
        let axis = [
            (0.0, "0°"),
            (0.25, "90°"),
            (0.5, "180°"),
            (0.75, "270°"),
            (1.0, "360°"),
        ];
        at(
            ui,
            Rect::from_min_size(pos2(right_x, 260.0), vec2(right_w, 340.0)),
            |ui| {
                ui.add(Label::caption(&format!(
                    "LIVE TMS320C25 WAVE FLASH · BANK {} · WAVE #{:03} (ADDR 0x{:04X})",
                    self.rom_bank + 1,
                    self.rom_wave + 1,
                    (u16::from(self.rom_wave) + 4) << 8
                )));
                ui.add(
                    DotGraph::new(&pts)
                        .size(right_w, 286.0)
                        .rows(5)
                        .axis(&axis),
                );
            },
        );

        // Quick-pick 16-slot wave bank browser strip (2 × 8)
        at(
            ui,
            Rect::from_min_max(pos2(x0, 616.0), pos2(x1, 618.0)),
            rule,
        );
        let page_base = (usize::from(self.rom_wave) / 16) * 16;
        let page_end = (page_base + 16).min(252);
        at(
            ui,
            Rect::from_min_size(pos2(x0, 630.0), vec2(span, 24.0)),
            |ui| {
                ui.add(Label::section(&format!(
                    "BANK {} QUICK SLOTS · #{:03}–#{:03}",
                    self.rom_bank + 1,
                    page_base + 1,
                    page_end
                )));
            },
        );

        let cols = 8;
        let rows = 2;
        let gap = 12.0;
        let cell_w = (span - gap * (cols - 1) as f32) / cols as f32;
        let cell_h = 74.0;
        let start_y = 666.0;
        for r in 0..rows {
            for c in 0..cols {
                let w_idx = page_base + r * cols + c;
                if w_idx >= 252 {
                    continue;
                }
                let rect = Rect::from_min_size(
                    pos2(
                        x0 + c as f32 * (cell_w + gap),
                        start_y + r as f32 * (cell_h + gap),
                    ),
                    vec2(cell_w, cell_h),
                );
                let resp = ui.interact(
                    rect,
                    ui.id().with(("rom_quick_slot", self.rom_bank, w_idx)),
                    Sense::click(),
                );
                let active = usize::from(self.rom_wave) == w_idx;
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
                        } else {
                            skin.line_hi()
                        },
                    ),
                    StrokeKind::Inside,
                );
                paint_tracked(
                    p,
                    pos2(rect.left() + 12.0, rect.top() + 24.0),
                    Align2::LEFT_CENTER,
                    &format!("#{:03}", w_idx + 1),
                    Type::READOUT,
                    if active { skin.accent } else { skin.ink },
                );
                let tag = match (self.rom_bank, w_idx) {
                    (0, 0) => "SINE",
                    (0, 1) => "TRIANGLE",
                    (0, 2) => "WARM SAW",
                    (0, 3) => "SQUARE",
                    _ => "WAVE PAGE",
                };
                paint_tracked(
                    p,
                    pos2(rect.left() + 12.0, rect.bottom() - 20.0),
                    Align2::LEFT_CENTER,
                    tag,
                    Type::SUBLABEL,
                    skin.ink_3(),
                );
                if resp.clicked() {
                    self.rom_wave = w_idx as u8;
                }
            }
        }

        if import_wav {
            self.open_file_dialog(DialogKind::ImportWav);
        }
        if load_bin {
            self.open_file_dialog(DialogKind::PickWaveRom);
        }
        if export_bin {
            self.open_file_dialog(DialogKind::ExportWaveRom);
        }
        if restore_cc0 {
            self.settings.wave_rom_path = None;
            self.persist_settings();
            self.shared.send(Control::ReloadWaveRom(None));
            self.rom_last_import = None;
            self.notice = Some(("RESTORED CC0 1.0 DEFAULT WAVE ROM".to_owned(), false));
        }
        if audition_on_rco1 {
            let mut p_edit = patch_cur;
            p_edit.rco_bank = self.rom_bank & 7;
            p_edit.deep.rco1_wave_full = self.rom_wave.min(251);
            let cc_v = i32::from(self.rom_wave.min(127));
            setter.begin_set_parameter(&self.params.rco1_wave);
            setter.set_parameter(&self.params.rco1_wave, cc_v);
            setter.end_set_parameter(&self.params.rco1_wave);
            self.commit_persisted_patch(p_edit);
            self.notice = Some((
                format!(
                    "ROUTED BANK {} WAVE #{:03} TO RCO 1",
                    self.rom_bank + 1,
                    self.rom_wave + 1
                ),
                false,
            ));
        }
    }
}

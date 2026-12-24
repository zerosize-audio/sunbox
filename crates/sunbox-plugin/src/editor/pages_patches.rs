//! `PATCHES` tab: the banks of the library with the Singles of one, a list to manage the banks,
//! and the 8-part editor for the Multis of the bank in the synth's memory.

use std::sync::PoisonError;
use std::sync::atomic::Ordering;

use nih_plug::prelude::ParamSetter;
use nih_plug_egui::egui::{
    Align2, CornerRadius, Key, Rect, Sense, Stroke, StrokeKind, Ui, pos2, vec2,
};
use zerosize_ui::{
    Button, Capsule, Field, Label, RowEvent, Segment, Skin, TableRow, Type, metrics, rule,
    table_header,
};

use crate::banks::{self, Bank, Id, count};
use crate::editor::library::slot_label;
use crate::editor::widgets::{at, draw_typed_pill, named_stepper};
use crate::editor::{DialogKind, EditorUi, body};
use crate::engine::Control;
use crate::init_patch;
use crate::patch_model::{MultiPatch, OUTPUT_LABELS};

/// Rows of a list, and the patches of a page in two columns of them.
const ROWS: usize = 12;
pub(super) const PATCHES_PER_PAGE: usize = 2 * ROWS;
const ROW_H: f32 = 48.0;
const LIST_Y: f32 = 280.0;
/// The panel beside a list.
const PANEL_X: f32 = 900.0;
const PANEL_W: f32 = 330.0;
/// Longest name of a patch, in characters.
const PATCH_NAME_LEN: usize = 12;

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

        at(
            ui,
            Rect::from_min_size(pos2(x0, 88.0), vec2(span, 60.0)),
            |ui| {
                ui.add(Label::title("PATCHES & MULTI").style(Type::TITLE.sized(36.0)));
                let hint = "BANKS OF 256 SINGLES AND 128 MULTIS, FROM YOUR OWN FILES";
                ui.add(match &self.notice {
                    Some((msg, true)) => Label::sub(msg).color(Skin::current(ui.ctx()).danger),
                    Some((msg, false)) => Label::sub(msg),
                    None => Label::sub(hint),
                });
            },
        );

        let mut mode_switched = false;
        let mut manage_clicked = false;
        let mut import_clicked = false;
        let mut bank_chosen = None;
        let managing = self.library.managing;
        at(
            ui,
            Rect::from_min_size(pos2(x0, 156.0), vec2(span, 44.0)),
            |ui| {
                ui.horizontal_centered(|ui| {
                    ui.spacing_mut().item_spacing.x = 14.0;
                    let mut mode = usize::from(patch.multi_mode);
                    if ui
                        .add(
                            Segment::new(&mut mode, &["SINGLE", "MULTI"])
                                .caption("MODE")
                                .gap(16.0),
                        )
                        .changed()
                    {
                        patch.multi_mode = mode == 1;
                        mode_switched = true;
                    }
                    ui.add_space(24.0);
                    ui.add(Label::caption("BANK"));
                    bank_chosen = self.draw_bank_stepper(ui, patch.multi_mode);
                });
            },
        );
        at(
            ui,
            Rect::from_min_size(pos2(PANEL_X, 156.0), vec2(PANEL_W, 44.0)),
            |ui| {
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 14.0;
                    let label = if managing { "DONE" } else { "MANAGE" };
                    manage_clicked = ui
                        .add(Button::new(label).strong(managing).width(158.0))
                        .clicked();
                    import_clicked = ui.add(Button::new("IMPORT").width(158.0)).clicked();
                });
            },
        );
        at(
            ui,
            Rect::from_min_max(pos2(x0, 210.0), pos2(x1, 212.0)),
            rule,
        );

        if mode_switched {
            self.library.managing = false;
            self.library.close_questions();
            let multi_words = Box::new(patch.multi.to_words());
            self.persist_patch_only(patch.clone());
            self.shared.send(Control::SetMultiMode {
                enabled: patch.multi_mode,
                multi_idx: patch.multi.index,
                multi_words,
            });
        }
        if let Some(id) = bank_chosen {
            self.library.show(id);
            if patch.multi_mode {
                self.open(id);
                // A Multi plays the Singles of its own bank, so it changes with the bank.
                let index = patch.multi.index;
                let words = self
                    .library
                    .shown_bank()
                    .and_then(|b| b.presets.multis.get(usize::from(index)).copied())
                    .unwrap_or_else(init_patch::multi);
                patch.multi = MultiPatch::from_words(index, &words);
                self.persist_patch_only(patch.clone());
                self.shared.send(Control::SetMultiMode {
                    enabled: true,
                    multi_idx: index,
                    multi_words: Box::new(words),
                });
            }
        }
        if manage_clicked {
            self.library.managing = !managing;
            self.library.bank_page = self.library.position(self.library.shown).unwrap_or(0) / ROWS;
            self.library.close_questions();
            self.notice = None;
        }
        if import_clicked {
            self.open_file_dialog(DialogKind::ImportPatch);
        }

        if self.library.managing {
            self.draw_bank_list(ui, x0);
        } else if patch.multi_mode {
            self.draw_multi_editor(ui, x0, x1, patch);
        } else {
            self.draw_patch_list(ui, x0);
            self.draw_patch_panel(ui, setter);
        }
    }

    /// The bank shown, or with `multi_mode` the one in the synth's memory, which plays the
    /// Multis: the arrows, dragging, scrolling or typing a name choose another. Returns the
    /// choice.
    fn draw_bank_stepper(&self, ui: &mut Ui, multi_mode: bool) -> Option<Id> {
        let shown = if multi_mode {
            self.open_bank()
        } else {
            self.library.shown
        };
        let banks = &self.library.banks;
        let Some(now) = self.library.position(shown) else {
            if banks.is_empty() {
                ui.add(Label::sub("NONE YET"));
                return None;
            }
            // The bank in memory is no longer in the library.
            let first = ui.add(Button::new("OPEN THE FIRST BANK")).clicked();
            return first.then(|| banks[0].id);
        };
        let index = |i: usize| i32::try_from(i).unwrap_or(0);
        let bank = |v: i32| usize::try_from(v).ok().and_then(|i| banks.get(i));
        let mut value = index(now);
        if ui.add(Button::new("‹").width(32.0)).clicked() {
            value -= 1;
        }
        draw_typed_pill(
            ui,
            "",
            &mut value,
            0,
            index(banks.len() - 1),
            index(now),
            280.0,
            &|v| bank(v).map_or_else(String::new, |b| b.name.clone()),
            "bank",
        );
        if ui.add(Button::new("›").width(32.0)).clicked() {
            value += 1;
        }
        bank(value).map(|b| b.id).filter(|&id| Some(id) != shown)
    }

    /// The Singles of the bank shown: a click selects one, a double click plays it.
    fn draw_patch_list(&mut self, ui: &mut Ui, x0: f32) {
        let open = self.open_bank();
        let playing = self.shared.program_index.load(Ordering::Relaxed);
        at(
            ui,
            Rect::from_min_size(pos2(x0, 224.0), vec2(420.0, 42.0)),
            |ui| {
                ui.horizontal_centered(|ui| {
                    ui.spacing_mut().item_spacing.x = 20.0;
                    ui.add(Label::caption("FILTER"));
                    if ui
                        .add(Field::editable(&mut self.library.search).width(210.0))
                        .changed()
                    {
                        self.library.page = 0;
                    }
                });
            },
        );
        let Some(bank) = self.library.shown_bank() else {
            at(
                ui,
                Rect::from_min_size(pos2(x0, LIST_Y + 20.0), vec2(760.0, 120.0)),
                |ui| {
                    body(
                        ui,
                        "No banks yet. IMPORT adds them from .mid, .syx or .zip files. STORE keeps \
                         the current sound in a bank of your own.",
                    );
                },
            );
            return;
        };
        let id = bank.id;
        let needle = self.library.search.trim().to_uppercase();
        let found: Vec<(u8, String, String)> = (0u8..=255)
            .take(bank.presets.singles.len())
            .map(|slot| (slot, slot_label(slot), bank.single_name(slot)))
            .filter(|(_, label, name)| {
                label.contains(&needle) || name.to_uppercase().contains(&needle)
            })
            .collect();
        pager(
            ui,
            &mut self.library.page,
            found.len().div_ceil(PATCHES_PER_PAGE),
        );
        let first = self.library.page * PATCHES_PER_PAGE;
        let (mut select, mut load) = (None, None);
        for (i, (slot, label, name)) in found.iter().skip(first).take(PATCHES_PER_PAGE).enumerate()
        {
            #[allow(clippy::cast_precision_loss)]
            let min = pos2(
                x0 + (i / ROWS) as f32 * 415.0,
                LIST_Y + (i % ROWS) as f32 * ROW_H,
            );
            let rect = Rect::from_min_size(min, vec2(385.0, ROW_H));
            let mut event = RowEvent::default();
            at(ui, rect, |ui| {
                event = TableRow::new(label, &[name], &[("", 10.0), ("", 100.0)])
                    .selected(*slot == self.library.selected)
                    .marked(open == Some(id) && *slot == playing)
                    .show(ui);
            });
            if event.clicked {
                select = Some(*slot);
            }
            if event.double_clicked {
                load = Some(*slot);
            }
        }
        if let Some(slot) = select.or(load) {
            self.library.selected = slot;
            self.library.storing = false;
        }
        if let Some(slot) = load {
            self.load_preset(id, slot);
        }
    }

    /// What can be done with the patch selected, and with the current sound.
    fn draw_patch_panel(&mut self, ui: &mut Ui, setter: &ParamSetter) {
        panel_rule(ui);
        let slot = self.library.selected;
        let chosen = self
            .library
            .shown_bank()
            .filter(|b| usize::from(slot) < b.presets.singles.len())
            .map(|b| (b.id, b.name.to_uppercase(), b.single_name(slot)));
        if let Some((id, bank, name)) = &chosen {
            let mut load = false;
            at(ui, panel(224.0, 200.0), |ui| {
                ui.spacing_mut().item_spacing.y = 10.0;
                ui.add(Label::caption(bank));
                ui.add(Label::title(&slot_label(slot)).style(Type::PATCH_NUMBER.sized(64.0)));
                ui.add(Label::title(name).style(Type::TITLE.sized(24.0)));
                load = ui
                    .add(Button::new("LOAD").strong(true).width(PANEL_W))
                    .clicked();
            });
            if load {
                self.load_preset(*id, slot);
            }
        }

        let mut named = false;
        at(ui, panel(460.0, 70.0), |ui| {
            ui.spacing_mut().item_spacing.y = 10.0;
            ui.add(Label::caption("CURRENT SOUND"));
            named = ui
                .add(Field::editable(&mut self.patch_name_buf).width(PANEL_W))
                .changed();
        });
        if named {
            self.name_current_sound();
        }

        if self.library.storing {
            let over = chosen.map(|(id, _, name)| (id, slot, name));
            self.draw_store_question(ui, over.as_ref());
            return;
        }
        let [mut store, mut revert, mut init, mut export] = [false; 4];
        at(ui, panel(544.0, 110.0), |ui| {
            ui.spacing_mut().item_spacing = vec2(14.0, 14.0);
            ui.horizontal(|ui| {
                store = ui.add(Button::new("STORE").width(158.0)).clicked();
                revert = ui.add(Button::new("REVERT").width(158.0)).clicked();
            });
            ui.horizontal(|ui| {
                init = ui.add(Button::new("INIT").width(158.0)).clicked();
                export = ui.add(Button::new("EXPORT .SYX").width(158.0)).clicked();
            });
        });
        at(ui, panel(672.0, 180.0), |ui| {
            body(
                ui,
                "Double-click a patch to play it. Edits stay in your project until you STORE them \
                 in a bank. On the hardware, an exported patch is stored as A·001.",
            );
        });
        if store {
            self.library.storing = true;
        }
        if revert {
            let words = *self
                .shared
                .reference_words
                .lock()
                .unwrap_or_else(PoisonError::into_inner);
            self.apply_imported_patch_words(&words, setter);
            self.notice = Some(("REVERTED TO LOADED PRESET".to_owned(), false));
        }
        if init {
            self.init_patch(setter);
        }
        if export {
            self.open_file_dialog(DialogKind::ExportPatch);
        }
    }

    /// The name typed becomes the current sound's.
    fn name_current_sound(&mut self) {
        let name: String = self.patch_name_buf.chars().take(PATCH_NAME_LEN).collect();
        self.patch_name_buf.clone_from(&name);
        self.shared
            .patch_name
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .clone_from(&name);
        let mut patch = self
            .params
            .persisted_patch
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .clone();
        patch.name = name;
        self.commit_persisted_patch(patch);
    }

    /// Asks where STORE puts the current sound: `over` the patch selected, or as a new one.
    fn draw_store_question(&mut self, ui: &mut Ui, over: Option<&(Id, u8, String)>) {
        let [mut replace, mut add, mut cancel] = [false; 3];
        question(ui, 552.0, |ui| {
            if let Some((_, slot, name)) = over {
                body(ui, "Store over the patch selected, or keep both?");
                let label = format!("REPLACE {} {}", slot_label(*slot), name.to_uppercase());
                replace = ui.add(Button::new(&label).width(PANEL_W)).clicked();
            } else {
                body(ui, "Keep the current sound in a bank of your own?");
            }
            add = ui
                .add(
                    Button::new("ADD AS A NEW PATCH")
                        .strong(true)
                        .width(PANEL_W),
                )
                .clicked();
            cancel = ui.add(Button::new("CANCEL").width(PANEL_W)).clicked()
                || ui.input(|i| i.key_pressed(Key::Escape));
        });
        if cancel {
            self.library.storing = false;
        } else if add {
            self.store_as_new();
        } else if replace && let Some((id, slot, _)) = over {
            self.store_in_slot(*id, *slot);
        }
    }

    /// The banks, in place of the patches: open, rename, reorder, export and remove them.
    fn draw_bank_list(&mut self, ui: &mut Ui, x0: f32) {
        panel_rule(ui);
        let open = self.open_bank();
        let banks = self.library.banks.len();
        pager(ui, &mut self.library.bank_page, banks.div_ceil(ROWS));
        let (mut select, mut show, mut moved) = (None, None, None);
        let first = self.library.bank_page * ROWS;
        for (row, (i, bank)) in self
            .library
            .banks
            .iter()
            .enumerate()
            .skip(first)
            .take(ROWS)
            .enumerate()
        {
            #[allow(clippy::cast_precision_loss)]
            let min = pos2(x0, LIST_Y + row as f32 * ROW_H);
            let mut event = RowEvent::default();
            at(ui, Rect::from_min_size(min, vec2(800.0, ROW_H)), |ui| {
                let columns = [("", 10.0), ("", 66.0), ("", 420.0)];
                event = TableRow::new(
                    &(i + 1).to_string(),
                    &[&bank.name, &contents(bank)],
                    &columns,
                )
                .small_from(1)
                .selected(self.library.shown == Some(bank.id))
                .marked(open == Some(bank.id))
                .reorder(i > 0, i + 1 < banks)
                .show(ui);
            });
            if event.clicked {
                select = Some(bank.id);
            }
            if event.double_clicked {
                show = Some(bank.id);
            }
            if let Some(d) = event.moved {
                moved = Some((bank.id, d < 0));
            }
        }
        if let Some(id) = select
            && self.library.shown != Some(id)
        {
            self.library.show(id);
        }
        if let Some(bank) = self.library.shown_bank().cloned()
            && self.draw_bank_panel(ui, &bank)
        {
            show = Some(bank.id);
        }
        if let Some((id, up)) = moved {
            self.change_library(None, |place| place.shift(id, up));
        }
        if let Some(id) = show {
            self.library.managing = false;
            self.library.show(id);
            self.notice = None;
        }
    }

    /// What can be done with `bank`, the one selected in the list. Returns whether to open it.
    fn draw_bank_panel(&mut self, ui: &mut Ui, bank: &Bank) -> bool {
        let id = bank.id;
        let place = self.library.position(Some(id)).unwrap_or(0) + 1;
        let (mut save, mut cancel) = (false, false);
        at(ui, panel(224.0, 130.0), |ui| {
            ui.spacing_mut().item_spacing.y = 10.0;
            let total = self.library.banks.len();
            ui.add(Label::caption(&format!("BANK {place} OF {total}")));
            if let Some(name) = &mut self.library.renaming {
                let field = ui.add(Field::editable(name).width(PANEL_W));
                if name.chars().count() > banks::NAME_LEN {
                    *name = name.chars().take(banks::NAME_LEN).collect();
                }
                save = field.lost_focus() && ui.input(|i| i.key_pressed(Key::Enter));
                cancel = ui.input(|i| i.key_pressed(Key::Escape));
                if !field.has_focus() && !field.lost_focus() {
                    field.request_focus();
                }
            } else {
                ui.add(Label::title(&bank.name).style(Type::TITLE.sized(24.0)));
            }
            ui.add(Label::sub(&contents(bank)));
        });

        if self.library.removing == Some(id) {
            let mut delete = false;
            question(ui, 364.0, |ui| {
                let patches = count(bank.presets.singles.len(), "PATCH").to_lowercase();
                body(
                    ui,
                    &format!("Delete this bank and its {patches}? This cannot be undone."),
                );
                delete = ui.add(Button::new("DELETE BANK").width(PANEL_W)).clicked();
                cancel = ui
                    .add(Button::new("CANCEL").strong(true).width(PANEL_W))
                    .clicked()
                    || ui.input(|i| i.key_pressed(Key::Escape));
            });
            if cancel {
                self.library.removing = None;
            } else if delete {
                let done = format!("DELETED {}", bank.name);
                self.change_library(Some(done), |place| place.remove(id));
            }
            return false;
        }

        let [mut open, mut rename, mut export, mut remove] = [false; 4];
        let renaming = self.library.renaming.is_some();
        at(ui, panel(364.0, 110.0), |ui| {
            ui.spacing_mut().item_spacing = vec2(14.0, 14.0);
            ui.horizontal(|ui| {
                open = ui
                    .add(Button::new("OPEN").strong(!renaming).width(158.0))
                    .clicked();
                let label = if renaming { "SAVE NAME" } else { "RENAME" };
                rename = ui
                    .add(Button::new(label).strong(renaming).width(158.0))
                    .clicked();
            });
            ui.horizontal(|ui| {
                export = ui.add(Button::new("EXPORT .SYX").width(158.0)).clicked();
                remove = ui.add(Button::new("REMOVE").width(158.0)).clicked();
            });
        });
        at(ui, panel(520.0, 260.0), |ui| {
            ui.spacing_mut().item_spacing.y = 14.0;
            body(
                ui,
                "The arrows set the order, also for the steps on HOME. Banks stay on this computer \
                 and are there in every project.",
            );
            body(
                ui,
                "Removing a bank does not change Singles saved in projects. Multis play the \
                 Singles of their bank, so they need it.",
            );
            body(
                ui,
                "On the hardware, an exported bank replaces the presets in memory.",
            );
        });
        if cancel {
            self.library.renaming = None;
        } else if save || (rename && renaming) {
            let name = self.library.renaming.take().unwrap_or_default();
            self.change_library(None, |place| place.rename(id, &name));
        } else if rename {
            self.library.renaming = Some(bank.name.clone());
        }
        if export {
            self.open_file_dialog(DialogKind::ExportBank(id));
        }
        if remove {
            self.library.renaming = None;
            self.library.removing = Some(id);
        }
        open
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
                    let name = Field::editable(&mut patch.multi.name).width(210.0);
                    if ui.add(name).changed() {
                        patch.multi.name = patch.multi.name.chars().take(12).collect();
                        multi_changed = true;
                    }
                    if ui.add(Button::new("INIT")).clicked() {
                        patch.multi = MultiPatch::default();
                        multi_changed = true;
                    }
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

/// What a bank holds, in words.
fn contents(bank: &Bank) -> String {
    let singles = count(bank.presets.singles.len(), "SINGLE");
    match bank.presets.multis.len() {
        0 => singles,
        n => format!("{singles} · {}", count(n, "MULTI")),
    }
}

/// A part of the panel beside a list.
fn panel(y: f32, h: f32) -> Rect {
    Rect::from_min_size(pos2(PANEL_X, y), vec2(PANEL_W, h))
}

/// The line between a list and its panel.
fn panel_rule(ui: &Ui) {
    let line = Stroke::new(1.0_f32, Skin::current(ui.ctx()).line());
    ui.painter().vline(PANEL_X - 26.0, 224.0..=856.0, line);
}

/// A framed question in the panel, from `y` down.
fn question(ui: &mut Ui, y: f32, add: impl FnOnce(&mut Ui)) {
    let mut asked = panel(y, 0.0);
    at(ui, panel(y, 280.0), |ui| {
        ui.spacing_mut().item_spacing.y = 14.0;
        add(ui);
        asked = ui.min_rect();
    });
    ui.painter().rect_stroke(
        asked.expand(14.0),
        CornerRadius::same(metrics::RADIUS_MD),
        Stroke::new(1.0_f32, Skin::current(ui.ctx()).accent),
        StrokeKind::Inside,
    );
}

/// `‹ PAGE n OF m ›` over a list, stepping `page` (0-based).
fn pager(ui: &mut Ui, page: &mut usize, pages: usize) {
    *page = (*page).min(pages.saturating_sub(1));
    if pages < 2 {
        return;
    }
    let right = PANEL_X - 50.0;
    let ink = Skin::current(ui.ctx()).ink_2();
    let label = format!("PAGE {} OF {pages}", *page + 1);
    ui.painter().text(
        pos2(right - 100.0, 246.0),
        Align2::CENTER_CENTER,
        label,
        zerosize_ui::text::resolve_in(ui.ctx(), zerosize_ui::text::mono(12.0)),
        ink,
    );
    for (sign, x, step) in [("‹", right - 186.0, -1_isize), ("›", right - 14.0, 1)] {
        let hit = Rect::from_center_size(pos2(x, 246.0), vec2(32.0, 36.0));
        let clicked = ui
            .interact(hit, ui.id().with(("page", step)), Sense::click())
            .clicked();
        ui.painter().text(
            hit.center(),
            Align2::CENTER_CENTER,
            sign,
            zerosize_ui::text::resolve_in(ui.ctx(), zerosize_ui::text::mono(22.0)),
            ink,
        );
        if clicked {
            *page = page.saturating_add_signed(step).min(pages - 1);
        }
    }
}

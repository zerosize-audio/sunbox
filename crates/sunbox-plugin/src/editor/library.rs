//! What the editor knows of the library of preset banks ([`crate::banks`]), and what it does
//! with it: importing, exporting, storing, and choosing what the synth's memory holds.

use std::path::{Path, PathBuf};
use std::sync::PoisonError;
use std::sync::atomic::Ordering;

use nih_plug::prelude::ParamSetter;
use zerosize_ui::Step;

use crate::banks::{self, Bank, Id, Place};
use crate::editor::EditorUi;
use crate::engine::Control;
use crate::settings;

/// The library as `PATCHES` shows it.
#[derive(Default)]
pub(super) struct LibraryView {
    pub(super) banks: Vec<Bank>,
    /// [`banks::changes`] when the library was read (`None`: not read yet).
    seen: Option<u64>,
    /// The bank whose patches are listed, or that is selected in the list of banks.
    pub(super) shown: Option<Id>,
    /// The Single selected in the shown bank.
    pub(super) selected: u8,
    pub(super) page: usize,
    pub(super) search: String,
    /// Lists the banks instead of the patches of one.
    pub(super) managing: bool,
    pub(super) bank_page: usize,
    /// The bank name being typed.
    pub(super) renaming: Option<String>,
    /// The bank whose removal waits for an answer.
    pub(super) removing: Option<Id>,
    /// STORE waits for where to.
    pub(super) storing: bool,
}

impl LibraryView {
    /// Where `id` is in the list.
    pub(super) fn position(&self, id: Option<Id>) -> Option<usize> {
        self.banks.iter().position(|b| Some(b.id) == id)
    }

    pub(super) fn shown_bank(&self) -> Option<&Bank> {
        self.banks.get(self.position(self.shown)?)
    }

    /// Shows `bank` from its first patch.
    pub(super) fn show(&mut self, bank: Id) {
        self.show_patch(bank, 0);
    }

    /// Shows the patch in `slot` of `bank`, selected.
    pub(super) fn show_patch(&mut self, bank: Id, slot: u8) {
        self.shown = Some(bank);
        self.selected = slot;
        self.search.clear();
        self.page = usize::from(slot) / super::pages_patches::PATCHES_PER_PAGE;
        self.close_questions();
    }

    /// Drops what waits for an answer.
    pub(super) fn close_questions(&mut self) {
        self.renaming = None;
        self.removing = None;
        self.storing = false;
    }
}

impl EditorUi {
    /// The bank in the synth's memory.
    pub(super) fn open_bank(&self) -> Option<Id> {
        *self
            .shared
            .open_bank
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
    }

    /// The name of a bank; empty if it is gone.
    pub(super) fn bank_name(&self, id: Id) -> String {
        self.library
            .position(Some(id))
            .map(|i| self.library.banks[i].name.clone())
            .unwrap_or_default()
    }

    /// Follows changes of the library, made here or by another instance, and lets the project
    /// remember which bank is open.
    pub(super) fn sync_library(&mut self) {
        if self.library.seen != Some(banks::changes()) {
            self.read_library();
        }
        let open = self.open_bank();
        if open.is_some() {
            self.params
                .persisted_patch
                .lock()
                .unwrap_or_else(PoisonError::into_inner)
                .bank = open;
        }
        if self.library.shown.is_none() {
            self.library.shown = open.filter(|_| self.library.position(open).is_some());
        }
    }

    /// Reads the library. The bank shown stays while it is there.
    fn read_library(&mut self) {
        self.library.seen = Some(banks::changes());
        let old = std::mem::replace(&mut self.library.banks, self.shared.place.load().banks);
        let shown = self.library.shown;
        if self.library.position(shown).is_none() {
            // With its bank gone, the one now in its place (or the last) is shown.
            let place = old.iter().position(|b| Some(b.id) == shown).unwrap_or(0);
            let last = self.library.banks.len().saturating_sub(1);
            self.library.shown = self.library.banks.get(place.min(last)).map(|b| b.id);
            self.library.selected = 0;
            self.library.page = 0;
            self.library.close_questions();
        }

        // The synth's memory follows its bank.
        let open = self.open_bank();
        let before = old.iter().find(|b| Some(b.id) == open);
        let now = self.library.position(open).map(|i| &self.library.banks[i]);
        if let (Some(before), Some(now)) = (before, now)
            && before.presets != now.presets
        {
            self.send_bank(now);
        }
    }

    fn send_bank(&self, bank: &Bank) {
        self.shared.send(Control::OpenBank {
            id: bank.id,
            presets: Box::new(bank.presets.clone()),
        });
    }

    /// Puts a bank into the synth's memory, if another one is there.
    pub(super) fn open(&self, id: Id) {
        if self.open_bank() != Some(id)
            && let Some(i) = self.library.position(Some(id))
        {
            self.send_bank(&self.library.banks[i]);
        }
    }

    /// Plays the Single in `slot` of a bank.
    pub(super) fn load_preset(&mut self, id: Id, slot: u8) {
        self.open(id);
        self.shared.send(Control::SelectSinglePreset(slot));
    }

    /// The synth has loaded the Single in `slot` of its memory: `PATCHES` shows it.
    pub(super) fn show_loaded_preset(&mut self, slot: u8) {
        if let Some(open) = self.open_bank()
            && (self.library.shown, self.library.selected) != (Some(open), slot)
        {
            self.library.show_patch(open, slot);
        }
    }

    /// Plays the Single before or after the loaded one, through all banks in their order.
    pub(super) fn step_program(&mut self, dir: Step) {
        self.sync_library();
        let slot = self.shared.program_index.load(Ordering::Relaxed);
        let library = &self.library.banks;
        let last = |i: usize| {
            let singles = library[i].presets.singles.len();
            u8::try_from(singles.saturating_sub(1)).unwrap_or(u8::MAX)
        };
        let (bank, slot) = match (self.library.position(self.open_bank()), dir) {
            _ if library.is_empty() => {
                let next = match dir {
                    Step::Prev => slot.wrapping_sub(1),
                    Step::Next => slot.wrapping_add(1),
                };
                self.shared.send(Control::SelectSinglePreset(next));
                return;
            }
            (None, _) => (0, 0),
            (Some(i), Step::Prev) if slot == 0 => {
                let i = i.checked_sub(1).unwrap_or(library.len() - 1);
                (i, last(i))
            }
            (Some(i), Step::Prev) => (i, (slot - 1).min(last(i))),
            (Some(i), Step::Next) if slot >= last(i) => ((i + 1) % library.len(), 0),
            (Some(i), Step::Next) => (i, slot + 1),
        };
        self.load_preset(library[bank].id, slot);
    }

    /// Imports preset files into the library and shows the first patch they hold; a dump of an
    /// edit buffer plays at once.
    pub(super) fn import_presets(&mut self, paths: &[PathBuf], setter: &ParamSetter) {
        let report = self.shared.place.import(paths);
        self.notice = Some((report.summary(), report.failed()));
        self.sync_library();
        if let Some((id, slot)) = report.show {
            self.library.managing = false;
            self.library.show_patch(id, slot);
            // The first bank there is goes into the synth's memory at once.
            if self.open_bank().is_none() {
                self.open(id);
            }
        }
        if let Some(words) = report.edit_buffer {
            self.apply_imported_patch_words(&words, setter);
        }
    }

    /// Writes a bank to `path` as one dump.
    pub(super) fn export_bank(&mut self, id: Id, path: &Path) {
        let Some(i) = self.library.position(Some(id)) else {
            return;
        };
        let bank = &self.library.banks[i];
        self.notice = Some(match bank.presets.save_to(path) {
            Ok(()) => (
                format!("EXPORTED {} TO {}", bank.name, settings::shown_path(path)),
                false,
            ),
            Err(e) => (format!("EXPORT FAILED: {e}"), true),
        });
    }

    /// Changes the library with `change`; `done` is what to say when that worked.
    pub(super) fn change_library(
        &mut self,
        done: Option<String>,
        change: impl FnOnce(&Place) -> Result<(), String>,
    ) {
        self.notice = match change(&self.shared.place) {
            Ok(()) => done.map(|d| (d, false)),
            Err(e) => Some((format!("FAILED: {e}"), true)),
        };
        self.sync_library();
    }

    /// Stores the current sound over the Single in `slot` of a bank.
    pub(super) fn store_in_slot(&mut self, id: Id, slot: u8) {
        let words = self.current_words();
        match self.shared.place.store(id, slot, &words) {
            Ok(()) => self.stored(id, slot, &words),
            Err(e) => self.notice = Some((format!("NOT STORED: {e}"), true)),
        }
    }

    /// Adds the current sound to the singles.
    pub(super) fn store_as_new(&mut self) {
        let words = self.current_words();
        let report = self.shared.place.keep_single(&words);
        match report.show {
            Some((id, slot)) if !report.failed() => self.stored(id, slot, &words),
            _ => self.notice = Some((report.summary(), true)),
        }
    }

    fn current_words(&self) -> [u16; 64] {
        let mut patch = self
            .params
            .persisted_patch
            .lock()
            .unwrap_or_else(PoisonError::into_inner);
        self.pack_current_single_words(&mut patch)
    }

    /// The library has `words`, the current sound, in `slot` of a bank: the synth loads that.
    fn stored(&mut self, id: Id, slot: u8, words: &[u16; 64]) {
        self.sync_library();
        self.library.show_patch(id, slot);
        self.open(id);
        self.shared.send(Control::StoreSinglePreset {
            slot,
            words: Box::new(*words),
        });
        self.params
            .persisted_patch
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .program = slot;
        self.notice = Some((
            format!(
                "STORED '{}' AS {} OF {}",
                self.patch_name_buf,
                slot_label(slot),
                self.bank_name(id)
            ),
            false,
        ));
    }
}

/// A slot as the synth shows it: its half of the memory and its number there.
pub(super) fn slot_label(slot: u8) -> String {
    let half = if slot >= 128 { 'B' } else { 'A' };
    format!("{half}·{:03}", slot % 128 + 1)
}

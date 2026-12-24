//! The library of preset banks: any number of banks imported from the user's own files.
//!
//! A bank is what one `SunSyn` memory holds: up to 256 Singles and the 128 Multis that refer to
//! them by slot. Every bank is a file of its own in the data folder (`banks/bank-<n>.syx`, a
//! plain preset dump), with the names and the order of all banks in `banks/library.json`.

use std::collections::HashSet;
use std::fs;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Mutex, PoisonError};

use serde::{Deserialize, Serialize};

use crate::os_files::{self, NUM_SINGLES, PresetBank, write_atomically};
use crate::patch_model::decode_ascii_name;
use crate::settings::{self, Settings};

/// The library's folder in the data folder, and its index there.
const FOLDER: &str = "banks";
const INDEX: &str = "library.json";

/// Longest name of a bank, in characters.
pub const NAME_LEN: usize = 24;
/// The bank that collects patches added one by one.
const SINGLES: &str = "SINGLES";
/// The bank made of the presets that versions up to 0.1.3 kept.
const OLD_PRESETS: &str = "MY PRESETS";

/// Which bank: the `<n>` of its file. It stays the same while banks are renamed and moved.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct Id(u32);

/// A bank as the index lists it.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
struct Entry {
    id: Id,
    name: String,
    /// It collects patches added one by one.
    #[serde(default)]
    singles: bool,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
#[serde(default)]
struct Index {
    banks: Vec<Entry>,
    /// Above every bank there has been, so no number is used twice.
    next: u32,
}

/// A bank of the library.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Bank {
    pub id: Id,
    pub name: String,
    pub presets: PresetBank,
    collects_singles: bool,
}

impl Bank {
    /// The name stored in the Single in `slot`.
    #[must_use]
    pub fn single_name(&self, slot: u8) -> String {
        let name = self
            .presets
            .singles
            .get(usize::from(slot))
            .map(|words| decode_ascii_name(&words[0x3A..0x40]))
            .unwrap_or_default();
        if name.is_empty() {
            format!("Single {:03}", u16::from(slot) + 1)
        } else {
            name
        }
    }
}

/// The banks, in the user's order.
#[derive(Debug, Default)]
pub struct Library {
    pub banks: Vec<Bank>,
    index: Index,
}

/// Where the library is.
#[derive(Debug, Clone)]
pub struct Place {
    /// The data folder.
    pub data: PathBuf,
    /// The one preset bank that versions up to 0.1.3 kept.
    pub old_bank: Option<PathBuf>,
}

/// Held while the library changes: instances share it.
static LOCK: Mutex<()> = Mutex::new(());

/// How often this process has changed the library: every open editor watches it.
static CHANGES: AtomicU64 = AtomicU64::new(0);

#[must_use]
pub fn changes() -> u64 {
    CHANGES.load(Ordering::Acquire)
}

impl Place {
    /// The library in the user's data folder.
    #[must_use]
    pub fn of_user(settings: &Settings) -> Self {
        Self {
            data: settings::data_dir(),
            old_bank: settings.preset_bank_path.clone(),
        }
    }

    fn folder(&self) -> PathBuf {
        self.data.join(FOLDER)
    }

    fn bank_file(&self, Id(n): Id) -> PathBuf {
        self.folder().join(format!("bank-{n}.syx"))
    }

    /// The banks that have a file, in order of their numbers.
    fn bank_files(&self) -> Vec<Id> {
        let mut found: Vec<u32> = fs::read_dir(self.folder())
            .into_iter()
            .flatten()
            .flatten()
            .filter_map(|e| {
                let name = e.file_name();
                let n = name.to_str()?.strip_prefix("bank-")?;
                n.strip_suffix(".syx")?.parse().ok()
            })
            .collect();
        found.sort_unstable();
        found.into_iter().map(Id).collect()
    }

    /// Reads the library.
    #[must_use]
    pub fn load(&self) -> Library {
        let mut index: Index = fs::read(self.folder().join(INDEX))
            .ok()
            .and_then(|b| serde_json::from_slice(&b).ok())
            .unwrap_or_default();
        // A bank whose place in the index was lost is still listed.
        let mut listed: HashSet<Id> = index.banks.iter().map(|e| e.id).collect();
        for id in self.bank_files() {
            index.next = index.next.max(id.0 + 1);
            if listed.insert(id) {
                index.banks.push(Entry {
                    id,
                    name: format!("BANK {}", id.0 + 1),
                    singles: false,
                });
            }
        }
        let banks = index
            .banks
            .iter()
            .filter_map(|e| {
                Some(Bank {
                    id: e.id,
                    name: e.name.clone(),
                    presets: PresetBank::load(&self.bank_file(e.id)).ok()?,
                    collects_singles: e.singles,
                })
            })
            .collect();
        Library { banks, index }
    }

    /// Makes a bank of the presets an older version kept, the first time there is a library.
    /// The old file stays.
    pub fn adopt_old_bank(&self) {
        let Some(old) = &self.old_bank else { return };
        let _ = self.change(|library| {
            if !self.folder().join(INDEX).exists()
                && library.banks.is_empty()
                && let Ok(presets) = PresetBank::load(old)
            {
                self.add(library, OLD_PRESETS, presets, false)?;
                return Ok(true);
            }
            Ok(false)
        });
    }

    /// Reads the library, lets `change` work on it and saves its index if that returns `true`.
    fn change(
        &self,
        change: impl FnOnce(&mut Library) -> Result<bool, String>,
    ) -> Result<(), String> {
        let _lock = LOCK.lock().unwrap_or_else(PoisonError::into_inner);
        let mut library = self.load();
        if change(&mut library)? {
            let bytes = serde_json::to_vec_pretty(&library.index)
                .map_err(|e| format!("cannot write the bank list: {e}"))?;
            write_atomically(&self.folder().join(INDEX), &bytes)?;
            CHANGES.fetch_add(1, Ordering::AcqRel);
        }
        Ok(())
    }

    /// Adds what the files in `picked` hold to the library. A dump of a whole memory becomes a
    /// bank named after its file; patches saved one by one go to the singles. Banks and singles
    /// the library already has are left out, and nothing in it is replaced.
    #[must_use]
    pub fn import(&self, picked: &[PathBuf]) -> Report {
        let mut report = Report::default();
        let mut files = Vec::new();
        for path in picked {
            let read = os_files::read_import_file(path)
                .and_then(|bytes| os_files::decode_preset_file(&bytes));
            match read {
                Ok(mut found) => {
                    report.edit_buffer = found.edit_buffer.take().or(report.edit_buffer);
                    if !found.banks.is_empty() || !found.singles.is_empty() {
                        files.push((bank_name_of(path), found));
                    }
                }
                Err(e) => report.problems.push(e),
            }
        }
        if files.is_empty() {
            return report;
        }
        let done = self.change(|library| {
            let add = || -> Result<(), String> {
                for (name, found) in files {
                    for presets in found.banks {
                        self.add_bank(library, &name, presets, &mut report)?;
                    }
                    for words in found.singles {
                        self.add_single(library, &words, &mut report)?;
                    }
                }
                Ok(())
            };
            // What was added before an error stays: its files are written.
            if let Err(e) = add() {
                report.problems.push(e);
            }
            Ok(true)
        });
        if let Err(e) = done {
            report.problems.push(e);
        }
        report
    }

    fn add_bank(
        &self,
        library: &mut Library,
        name: &str,
        presets: PresetBank,
        report: &mut Report,
    ) -> Result<(), String> {
        if let Some(same) = library.banks.iter().find(|b| b.presets == presets) {
            report.known += 1;
            report.show.get_or_insert((same.id, 0));
            return Ok(());
        }
        let bank = self.add(library, name, presets, false)?;
        report.added.push(bank.name.clone());
        report.show.get_or_insert((bank.id, 0));
        Ok(())
    }

    /// Puts `words` after the last of the singles, starting a bank when there is no room.
    fn add_single(
        &self,
        library: &mut Library,
        words: &[u16; 64],
        report: &mut Report,
    ) -> Result<(), String> {
        let slot_of = |i: usize| u8::try_from(i).expect("a bank has at most 256 singles");
        let mut collecting = library.banks.iter_mut().filter(|b| b.collects_singles);
        if let Some(known) = collecting.find_map(|b| {
            let i = b.presets.singles.iter().position(|w| w == words)?;
            Some((b.id, slot_of(i)))
        }) {
            report.known_singles += 1;
            report.show.get_or_insert(known);
            return Ok(());
        }
        let room = library
            .banks
            .iter_mut()
            .find(|b| b.collects_singles && b.presets.singles.len() < NUM_SINGLES);
        let slot = if let Some(bank) = room {
            let mut presets = bank.presets.clone();
            presets.singles.push(*words);
            presets.save_to(&self.bank_file(bank.id))?;
            bank.presets = presets;
            (bank.id, slot_of(bank.presets.singles.len() - 1))
        } else {
            let first = PresetBank {
                singles: vec![*words],
                multis: Vec::new(),
            };
            (self.add(library, SINGLES, first, true)?.id, 0)
        };
        report.singles += 1;
        report.show.get_or_insert(slot);
        Ok(())
    }

    /// Writes a new bank and lists it last, under `name` or the nearest free one.
    fn add<'a>(
        &self,
        library: &'a mut Library,
        name: &str,
        presets: PresetBank,
        singles: bool,
    ) -> Result<&'a Bank, String> {
        let id = Id(library.index.next);
        presets.save_to(&self.bank_file(id))?;
        library.index.next += 1;
        let name = library.free_name(name, None);
        library.index.banks.push(Entry {
            id,
            name: name.clone(),
            singles,
        });
        Ok(library.banks.push_mut(Bank {
            id,
            name,
            presets,
            collects_singles: singles,
        }))
    }

    /// Adds one patch to the singles.
    #[must_use]
    pub fn keep_single(&self, words: &[u16; 64]) -> Report {
        let mut report = Report::default();
        let done = self.change(|library| {
            self.add_single(library, words, &mut report)?;
            Ok(true)
        });
        report.problems.extend(done.err());
        report
    }

    /// Replaces the Single in `slot` of a bank.
    ///
    /// # Errors
    /// Returns a message if the bank or slot is gone or the file cannot be written.
    pub fn store(&self, id: Id, slot: u8, words: &[u16; 64]) -> Result<(), String> {
        self.change(|library| {
            let bank = library.banks.iter_mut().find(|b| b.id == id);
            let presets = bank.map(|b| &mut b.presets).ok_or("the bank is gone")?;
            *presets
                .singles
                .get_mut(usize::from(slot))
                .ok_or("the bank has no such slot")? = *words;
            presets.save_to(&self.bank_file(id))?;
            Ok(true)
        })
    }

    /// Takes a bank out of the library and deletes its file.
    ///
    /// # Errors
    /// Returns a message if the file cannot be deleted or the index not written.
    pub fn remove(&self, id: Id) -> Result<(), String> {
        self.change(|library| {
            match fs::remove_file(self.bank_file(id)) {
                Err(e) if e.kind() != std::io::ErrorKind::NotFound => {
                    return Err(format!("cannot delete the bank: {e}"));
                }
                _ => {}
            }
            library.index.banks.retain(|e| e.id != id);
            Ok(true)
        })
    }

    /// Names a bank; a name another bank has gets a number. A blank name changes nothing.
    ///
    /// # Errors
    /// Returns a message if the index cannot be written.
    pub fn rename(&self, id: Id, name: &str) -> Result<(), String> {
        if name.trim().is_empty() {
            return Ok(());
        }
        self.change(|library| {
            let name = library.free_name(name, Some(id));
            if let Some(e) = library.index.banks.iter_mut().find(|e| e.id == id) {
                e.name = name;
            }
            Ok(true)
        })
    }

    /// Moves a bank one place up or down the list.
    ///
    /// # Errors
    /// Returns a message if the index cannot be written.
    pub fn shift(&self, id: Id, up: bool) -> Result<(), String> {
        self.change(|library| {
            // Its neighbour on screen: the index may also hold banks whose file is unreadable.
            let shown = library.banks.iter().position(|b| b.id == id);
            let other = shown
                .and_then(|i| if up { i.checked_sub(1) } else { Some(i + 1) })
                .and_then(|j| library.banks.get(j))
                .map(|b| b.id);
            let at = |id: Id| library.index.banks.iter().position(|e| e.id == id);
            if let (Some(a), Some(b)) = (at(id), other.and_then(at)) {
                library.index.banks.swap(a, b);
            }
            Ok(true)
        })
    }
}

impl Library {
    /// The bank `id`, or the first one if it is not there.
    #[must_use]
    pub fn bank_or_first(&self, id: Option<Id>) -> Option<&Bank> {
        self.banks
            .iter()
            .find(|b| Some(b.id) == id)
            .or_else(|| self.banks.first())
    }

    /// `name`, cut to [`NAME_LEN`], with a number after it if a bank other than `own` has it.
    fn free_name(&self, name: &str, own: Option<Id>) -> String {
        let cut = |len: usize| -> String {
            let cut: String = name.trim().chars().take(len).collect();
            cut.trim_end().to_owned()
        };
        let taken = |n: &str| {
            let same = |e: &Entry| Some(e.id) != own && e.name.eq_ignore_ascii_case(n);
            self.index.banks.iter().any(same)
        };
        let plain = cut(NAME_LEN);
        if !taken(&plain) {
            return plain;
        }
        // One more number than there are banks, so one of them is free.
        (2..self.index.banks.len() + 3)
            .map(|k| {
                let k = format!(" {k}");
                format!("{}{k}", cut(NAME_LEN - k.len()))
            })
            .find(|n| !taken(n))
            .unwrap_or(plain)
    }
}

/// The bank name a file gives: its name without the ending.
fn bank_name_of(path: &Path) -> String {
    let stem = path.file_stem().unwrap_or_default().to_string_lossy();
    let stem = stem.replace(|c: char| c == '_' || c.is_control(), " ");
    let stem = stem.trim();
    if stem.is_empty() { "BANK" } else { stem }.to_owned()
}

/// The outcome of an import.
#[derive(Debug, Default)]
pub struct Report {
    /// The names of the banks added.
    added: Vec<String>,
    /// Patches added to the singles.
    singles: usize,
    /// Banks and singles the library already had.
    known: usize,
    known_singles: usize,
    /// The first patch imported: its bank and slot.
    pub show: Option<(Id, u8)>,
    /// An edit-buffer dump, to play at once.
    pub edit_buffer: Option<Box<[u16; 64]>>,
    /// Why files, or parts of them, were not imported.
    problems: Vec<String>,
}

impl Report {
    /// Whether anything went wrong.
    #[must_use]
    pub fn failed(&self) -> bool {
        !self.problems.is_empty()
    }

    /// A one-line summary for the UI.
    #[must_use]
    pub fn summary(&self) -> String {
        let mut parts = Vec::new();
        match &self.problems[..] {
            [] => {}
            [one] => parts.push(format!("NOT IMPORTED: {one}")),
            [first, ..] => parts.push(format!(
                "{} FILES NOT IMPORTED, THE FIRST BECAUSE {first}",
                self.problems.len()
            )),
        }
        match &self.added[..] {
            [] => {}
            [name] => parts.push(format!("ADDED {name}")),
            all => parts.push(format!("ADDED {}", count(all.len(), "BANK"))),
        }
        if self.singles > 0 {
            parts.push(format!("ADDED {} TO SINGLES", count(self.singles, "PATCH")));
        }
        if self.edit_buffer.is_some() {
            parts.push("LOADED THE PATCH".to_owned());
        }
        for (n, what) in [(self.known, "BANK"), (self.known_singles, "PATCH")] {
            if n > 0 {
                parts.push(format!("{} ALREADY HERE", count(n, what)));
            }
        }
        parts.join(" · ")
    }
}

/// `n` of `what`, in words.
#[must_use]
pub fn count(n: usize, what: &str) -> String {
    let plural = match what {
        _ if n == 1 => "",
        "PATCH" => "ES",
        _ => "S",
    };
    format!("{n} {what}{plural}")
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::os_files::encode_single_patch_sysex;

    fn single(v: u16) -> [u16; 64] {
        let mut words = [v; 64];
        words[0x3A..].fill(0x2020);
        words
    }

    fn presets(from: u16, singles: u16, multis: u16) -> PresetBank {
        PresetBank {
            singles: (from..from + singles).map(single).collect(),
            multis: (from..from + multis).map(|v| [v; 34]).collect(),
        }
    }

    /// An empty library in a scratch folder, deleted when dropped.
    struct Scratch(Place);

    impl std::ops::Deref for Scratch {
        type Target = Place;
        fn deref(&self) -> &Place {
            &self.0
        }
    }

    impl Drop for Scratch {
        fn drop(&mut self) {
            let _ = fs::remove_dir_all(&self.0.data);
        }
    }

    fn scratch(name: &str) -> Scratch {
        let data = std::env::temp_dir().join(format!("sunbox-banks-{name}-{}", std::process::id()));
        let _ = fs::remove_dir_all(&data);
        fs::create_dir_all(&data).unwrap();
        Scratch(Place {
            data,
            old_bank: None,
        })
    }

    impl Scratch {
        fn file(&self, name: &str, bytes: &[u8]) -> PathBuf {
            let path = self.data.join(name);
            fs::write(&path, bytes).unwrap();
            path
        }

        fn import_file(&self, name: &str, presets: &PresetBank) -> String {
            self.import(&[self.file(name, &presets.to_sysex())])
                .summary()
        }

        fn names(&self) -> Vec<String> {
            self.load().banks.into_iter().map(|b| b.name).collect()
        }

        fn id(&self, name: &str) -> Id {
            self.load()
                .banks
                .iter()
                .find(|b| b.name == name)
                .unwrap()
                .id
        }
    }

    #[test]
    fn imported_banks_are_added_whole_and_replace_nothing() {
        let p = scratch("add");
        let (a, b) = (presets(0, 256, 128), presets(500, 200, 0));
        assert_eq!(p.import_file("Night_Set.syx", &a), "ADDED Night Set");
        // Another file with the same name is another bank.
        assert_eq!(p.import_file("Night Set.syx", &b), "ADDED Night Set 2");
        let banks = p.load().banks;
        assert_eq!((&banks[0].presets, &banks[1].presets), (&a, &b));
        // The same bank again changes nothing, whatever the file is called.
        assert_eq!(p.import_file("again.syx", &a), "1 BANK ALREADY HERE");
        assert_eq!(p.names(), ["Night Set", "Night Set 2"]);
    }

    #[test]
    fn single_patches_collect_in_one_bank() {
        let p = scratch("singles");
        let r = p.import(&[
            p.file("a.syx", &encode_single_patch_sysex(&single(40))),
            p.file("b.syx", &encode_single_patch_sysex(&single(41))),
        ]);
        assert_eq!(r.summary(), "ADDED 2 PATCHES TO SINGLES");
        assert_eq!(r.show, Some((p.id("SINGLES"), 0)));
        // Renamed, it still collects them, also several from one file.
        p.rename(p.id("SINGLES"), "Finds").unwrap();
        let two = [42, 41].map(|v| encode_single_patch_sysex(&single(v)));
        let r = p.import(&[p.file("c.syx", &two.concat())]);
        assert_eq!(
            r.summary(),
            "ADDED 1 PATCH TO SINGLES · 1 PATCH ALREADY HERE"
        );
        assert_eq!(p.load().banks[0].presets, presets(40, 3, 0));
        // A full bank starts another.
        let id = p.id("Finds");
        presets(0, 256, 0).save_to(&p.bank_file(id)).unwrap();
        assert_eq!(p.keep_single(&single(999)).show, Some((p.id("SINGLES"), 0)));
        assert_eq!(p.names(), ["Finds", "SINGLES"]);
    }

    #[test]
    fn storing_replaces_one_slot_for_good() {
        let p = scratch("store");
        p.import_file("Set.syx", &presets(0, 256, 128));
        let id = p.id("Set");
        p.store(id, 200, &single(777)).unwrap();
        let mut expected = presets(0, 256, 128);
        expected.singles[200] = single(777);
        assert_eq!(p.load().banks[0].presets, expected);
        p.remove(id).unwrap();
        assert!(p.store(id, 0, &single(1)).is_err());
        assert!(p.names().is_empty());
    }

    #[test]
    fn removing_deletes_the_file_and_never_reuses_its_number() {
        let p = scratch("remove");
        p.import_file("Set.syx", &presets(0, 2, 0));
        let id = p.id("Set");
        assert!(p.bank_file(id).is_file());
        p.remove(id).unwrap();
        assert!(!p.bank_file(id).exists());
        p.import_file("Set.syx", &presets(0, 2, 0));
        assert_eq!(p.id("Set"), Id(id.0 + 1));
    }

    #[test]
    fn banks_are_renamed_and_moved() {
        let p = scratch("order");
        for (i, name) in (0u16..).zip(["One", "Two", "Three"]) {
            p.import_file(&format!("{name}.syx"), &presets(i * 10, 2, 0));
        }
        let id = p.id("Three");
        p.rename(id, "  one ").unwrap();
        assert_eq!(p.names()[2], "one 2");
        p.rename(id, "   ").unwrap();
        assert_eq!(p.names()[2], "one 2");
        p.rename(id, &"x".repeat(40)).unwrap();
        assert_eq!(p.names()[2], "x".repeat(NAME_LEN));
        p.rename(id, "Three").unwrap();
        p.shift(id, true).unwrap();
        p.shift(p.id("One"), true).unwrap();
        assert_eq!(p.names(), ["One", "Three", "Two"]);
        p.shift(id, false).unwrap();
        p.shift(id, false).unwrap();
        assert_eq!(p.names(), ["One", "Two", "Three"]);
    }

    #[test]
    fn a_lost_index_loses_no_bank() {
        let p = scratch("index");
        p.import_file("Set.syx", &presets(0, 2, 0));
        fs::write(p.folder().join(INDEX), b"{broken").unwrap();
        assert_eq!(p.names(), ["BANK 1"]);
        p.import_file("Other.syx", &presets(5, 2, 0));
        assert_eq!(p.names(), ["BANK 1", "Other"]);
    }

    #[test]
    fn the_presets_of_older_versions_become_the_first_bank_once() {
        let mut p = scratch("old");
        let old = p.file("sunbox_presets.syx", &presets(0, 256, 128).to_sysex());
        p.0.old_bank = Some(old.clone());
        p.adopt_old_bank();
        p.adopt_old_bank();
        assert_eq!(p.names(), [OLD_PRESETS]);
        assert_eq!(p.load().banks[0].presets, presets(0, 256, 128));
        assert!(old.is_file());
        // Once removed, it stays away.
        p.remove(p.id(OLD_PRESETS)).unwrap();
        p.adopt_old_bank();
        assert!(p.names().is_empty());
    }

    #[test]
    fn files_without_presets_change_nothing_and_say_why() {
        let p = scratch("none");
        let r = p.import(&[p.file("junk.syx", b"hello"), p.data.join("missing.syx")]);
        assert!(r.failed());
        assert!(r.summary().starts_with("2 FILES NOT IMPORTED"));
        assert!(!p.folder().exists());
    }
}

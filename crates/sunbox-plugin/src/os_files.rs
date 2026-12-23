//! Bring-Your-Own (BYO) OS firmware, RCO Wave ROM, and Patch SysEx import/export helpers.
//!
//! Zero copyrighted vendor firmware or sample ROM bytes are bundled in this plugin.
//! User-supplied OS files (`SUNOS_202.MID`, `.syx`, `.bin`, or `.zip` archives containing any of
//! those) are validated by content via `sunbox_core::FirmwareImage::from_bytes`, copied into the
//! persistent app-support folder, and hot-loaded by the worker thread without restarting the DAW.

use std::fs;
use std::path::{Path, PathBuf};

use sunbox_core::cc0_rom::{BANK_WORDS, WAVE_BANKS, WaveFlash};
use sunbox_core::{FirmwareImage, sysex_messages};

use crate::settings::{self, Settings};

/// Canonical filename stored inside the plugin data directory after OS import.
pub const STORED_OS_FILENAME: &str = "SUNOS_202.MID";
/// Canonical filename stored inside the plugin data directory for an optional user RCO Wave ROM.
pub const STORED_WAVE_ROM_FILENAME: &str = "sunbox_wave_rom.bin";
/// Canonical filename stored inside the plugin data directory for imported presets.
pub const STORED_PRESET_BANK_FILENAME: &str = "sunbox_presets.syx";

/// Number of Single preset slots.
pub const NUM_SINGLES: usize = 256;
/// Number of Multi preset slots.
pub const NUM_MULTIS: usize = 128;
const SINGLE_WORDS: usize = 64;
const MULTI_WORDS: usize = 34;
/// First flash word written by a wave bank dump (`0x0A90`: `TBLPTRH = 0x04`).
const WAVE_DUMP_START: usize = 0x0400;
const FULL_ROM_BYTES: usize = WAVE_BANKS * BANK_WORDS * 2;
const ONE_BANK_BYTES: usize = BANK_WORDS * 2;
/// The largest JoMoX file, the factory waveset, is 1.8 MB.
const MAX_IMPORT_BYTES: u64 = 16 * 1024 * 1024;

/// Result of importing a user-supplied synth OS file.
#[derive(Debug, Clone)]
pub struct OsImportResult {
    /// Destination path written inside the data directory.
    pub dest_path: PathBuf,
    /// Decoded firmware description (e.g. `"SunSyn V2.02"`).
    pub description: String,
    /// SHA-256 hex digest of the validated source file.
    pub sha256: String,
}

/// Resolves the best available synth OS file path for startup:
/// 1. Explicit `settings.firmware_path` if present and existing
/// 2. `SYNTH_FW_PATH` environment variable (testing/CI override)
/// 3. Previously imported copy in `data_dir()`
/// 4. Local development quarantine (`private-os/SUNOS_202.MID`) via `discover_local_firmware`
#[must_use]
pub fn resolve_firmware_path(settings: &Settings) -> Option<PathBuf> {
    if let Some(p) = &settings.firmware_path
        && p.is_file()
    {
        return Some(p.clone());
    }
    if let Ok(env_p) = std::env::var("SYNTH_FW_PATH") {
        let pb = PathBuf::from(env_p);
        if pb.is_file() {
            return Some(pb);
        }
    }
    let dir = settings::data_dir();
    for name in [
        STORED_OS_FILENAME,
        "sunbox_os.mid",
        "sunbox_os.syx",
        "sunbox_os.bin",
    ] {
        let cand = dir.join(name);
        if cand.is_file() {
            return Some(cand);
        }
    }
    sunbox_core::discover_local_firmware()
}

/// Validates a user-selected synth OS file (`.mid`, `.syx`, `.bin`, or `.zip` with automatic
/// extraction inside `FirmwareImage::from_bytes`) and copies it into `dest_dir`.
///
/// # Errors
/// Returns a human-readable validation or I/O error message.
pub fn import_os_file(src: &Path, dest_dir: &Path) -> Result<OsImportResult, String> {
    let meta = fs::metadata(src).map_err(|e| format!("cannot read {}: {e}", src.display()))?;
    if meta.len() > 16 * 1024 * 1024 {
        return Err("file exceeds 16 MB limit for a synth OS image".to_owned());
    }

    let bytes = fs::read(src).map_err(|e| format!("cannot read {}: {e}", src.display()))?;
    let image =
        FirmwareImage::from_bytes(&bytes).map_err(|e| format!("invalid synth OS file: {e}"))?;

    fs::create_dir_all(dest_dir)
        .map_err(|e| format!("cannot create {}: {e}", dest_dir.display()))?;

    // Choose a clean canonical target filename preserving container semantics.
    let target_name = if bytes.len() >= 4 && &bytes[0..4] == b"MThd" {
        STORED_OS_FILENAME
    } else if bytes.first() == Some(&0xF0) {
        "sunbox_os.syx"
    } else if bytes.len() >= 4 && &bytes[0..4] == b"PK\x03\x04" {
        // Store the validated decoded 16-bit LE FRAM image so reloads never need re-unzipping.
        "sunbox_os.bin"
    } else {
        "sunbox_os.bin"
    };

    let dest_path = dest_dir.join(target_name);
    if target_name == "sunbox_os.bin" && bytes.len() >= 4 && &bytes[0..4] == b"PK\x03\x04" {
        let mut raw = Vec::with_capacity(image.words.len() * 2);
        for &w in image.words.iter() {
            raw.extend_from_slice(&w.to_le_bytes());
        }
        fs::write(&dest_path, &raw)
            .map_err(|e| format!("cannot write {}: {e}", dest_path.display()))?;
    } else {
        fs::write(&dest_path, &bytes)
            .map_err(|e| format!("cannot write {}: {e}", dest_path.display()))?;
    }

    Ok(OsImportResult {
        dest_path,
        description: image.description,
        sha256: image.source_sha256,
    })
}

/// Reads a user-picked file, refusing anything far larger than JoMoX files get.
///
/// # Errors
/// Returns a human-readable error if the file is too large or unreadable.
pub fn read_import_file(src: &Path) -> Result<Vec<u8>, String> {
    let len = fs::metadata(src)
        .map_err(|e| format!("cannot read {}: {e}", src.display()))?
        .len();
    if len > MAX_IMPORT_BYTES {
        return Err("file exceeds the 16 MB import limit".to_owned());
    }
    fs::read(src).map_err(|e| format!("cannot read {}: {e}", src.display()))
}

fn write_atomically(dest: &Path, bytes: &[u8]) -> Result<(), String> {
    if let Some(dir) = dest.parent() {
        fs::create_dir_all(dir).map_err(|e| format!("cannot create {}: {e}", dir.display()))?;
    }
    let tmp = dest.with_extension("tmp");
    fs::write(&tmp, bytes).map_err(|e| format!("cannot write {}: {e}", tmp.display()))?;
    fs::rename(&tmp, dest).map_err(|e| format!("cannot write {}: {e}", dest.display()))
}

/// What a Sunbox bulk dump (`F0 31 <40..7F> 66 <flags> ... F7`) writes to, as dispatched by the
/// firmware at `0x0A74..=0x0A98`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum DumpKind {
    /// NVRAM from `0x8500`: Singles, Multis, then globals.
    Presets,
    /// Wave Flash bank `0..=7` from `0x0400`.
    Waves { bank: usize },
    /// Operating system update.
    Os,
}

fn dump_kind(msg: &[u8]) -> Option<DumpKind> {
    let &[0xF0, 0x31, cmd, 0x66, flags, ..] = msg else {
        return None;
    };
    if cmd & 0x40 == 0 {
        return None;
    }
    Some(match flags & 0x30 {
        0x00 => DumpKind::Presets,
        0x20 => DumpKind::Waves {
            bank: usize::from(cmd & 7),
        },
        _ => DumpKind::Os,
    })
}

/// Decodes the payload of a bulk dump (`lo_msb lo_lsb hi_msb hi_lsb` per word, `0x0AC7`).
fn dump_words(msg: &[u8]) -> Result<Vec<u16>, String> {
    let Some((0xF7, payload)) = msg[5..].split_last() else {
        return Err("SysEx dump is cut off (file incomplete?)".to_owned());
    };
    let (quads, rest) = payload.as_chunks::<4>();
    if !rest.is_empty() || payload.iter().step_by(2).any(|&msb| msb > 1) {
        return Err("SysEx dump is damaged".to_owned());
    }
    Ok(quads
        .iter()
        .map(|&[lo_msb, lo, hi_msb, hi]| {
            u16::from_le_bytes([(lo_msb << 7) | lo, (hi_msb << 7) | hi])
        })
        .collect())
}

/// Imports RCO waves into `dest_dir` as a full 8-bank ROM: either a raw `.bin` (128 KB
/// single-bank or 1 MB 8-bank) or a JoMoX waveset SysEx (`.mid`, `.syx`, or a `.zip` of one).
/// A waveset replaces only the banks it contains; the others are kept from `current`, or from the
/// built-in CC0 waves. Returns the stored path and a short summary.
///
/// # Errors
/// Returns a human-readable error if the file holds no waves or I/O fails.
pub fn import_wave_rom(
    src: &Path,
    dest_dir: &Path,
    current: Option<&Path>,
) -> Result<(PathBuf, String), String> {
    let bytes = read_import_file(src)?;
    let dest = dest_dir.join(STORED_WAVE_ROM_FILENAME);
    if bytes.len() == FULL_ROM_BYTES || bytes.len() == ONE_BANK_BYTES {
        write_atomically(&dest, &bytes)?;
        return Ok((dest, "RCO WAVE ROM".to_owned()));
    }

    let mut rom = WaveFlash::generate_cc0().to_le_bytes();
    if let Some(cur) = current.and_then(|p| fs::read(p).ok())
        && (cur.len() == FULL_ROM_BYTES || cur.len() == ONE_BANK_BYTES)
    {
        rom[..cur.len()].copy_from_slice(&cur);
    }
    let banks = overlay_waveset(&bytes, &mut rom)?;
    write_atomically(&dest, &rom)?;
    let list: Vec<String> = banks.iter().map(|b| (b + 1).to_string()).collect();
    Ok((dest, format!("WAVESET INTO BANK {}", list.join(", "))))
}

/// Writes every wave bank dump in `file` into the 1 MB little-endian `rom`; returns the banks.
fn overlay_waveset(file: &[u8], rom: &mut [u8]) -> Result<Vec<usize>, String> {
    let messages = sysex_messages(file)
        .map_err(|e| format!("not a wave ROM (.bin) or Sunbox waveset: {e}"))?;
    let mut banks = Vec::new();
    let mut other = None;
    for msg in &messages {
        match dump_kind(msg) {
            Some(DumpKind::Waves { bank }) => {
                let start = (bank * BANK_WORDS + WAVE_DUMP_START) * 2;
                let end = (bank + 1) * BANK_WORDS * 2;
                // The factory dumps run 1024 words past the bank; the OS drops those (`0x0AE0`).
                for (dst, word) in rom[start..end].chunks_exact_mut(2).zip(dump_words(msg)?) {
                    dst.copy_from_slice(&word.to_le_bytes());
                }
                if !banks.contains(&bank) {
                    banks.push(bank);
                }
            }
            kind => other = other.or(kind),
        }
    }
    if banks.is_empty() {
        return Err(match other {
            Some(DumpKind::Presets) => "this file holds presets: import it on the PATCHES page",
            Some(DumpKind::Os) => "this file holds an OS update: load it under OPERATING SYSTEM",
            _ => "file contains no Sunbox waves",
        }
        .to_owned());
    }
    Ok(banks)
}

/// Single and Multi presets of a bulk dump, in slot order from slot 0.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct PresetBank {
    pub singles: Vec<[u16; SINGLE_WORDS]>,
    pub multis: Vec<[u16; MULTI_WORDS]>,
}

impl PresetBank {
    /// Splits an NVRAM dump starting at `0x8500`. The globals behind the presets (MIDI channel,
    /// tuning, ...) are left out so an import never changes the machine setup.
    fn from_words(words: &[u16]) -> Self {
        let (singles, multis) = words.split_at(words.len().min(NUM_SINGLES * SINGLE_WORDS));
        Self {
            singles: singles.as_chunks().0.to_vec(),
            multis: multis
                .as_chunks()
                .0
                .iter()
                .take(NUM_MULTIS)
                .copied()
                .collect(),
        }
    }

    /// Replaces the slots present in `newer`, keeping the rest.
    #[must_use]
    pub fn overlaid_with(mut self, newer: &Self) -> Self {
        fn overlay<T: Copy>(old: &mut Vec<T>, new: &[T]) {
            let kept = old.split_off(new.len().min(old.len()));
            new.clone_into(old);
            old.extend(kept);
        }
        overlay(&mut self.singles, &newer.singles);
        overlay(&mut self.multis, &newer.multis);
        self
    }

    /// Stores the bank in `dir` as a Sunbox bulk dump SysEx.
    ///
    /// # Errors
    /// Returns an error string if writing fails.
    pub fn save_to(&self, dir: &Path) -> Result<PathBuf, String> {
        let mut words = self.singles.concat();
        words.extend(self.multis.as_flattened());
        let dest = dir.join(STORED_PRESET_BANK_FILENAME);
        write_atomically(&dest, &encode_preset_dump(&words))?;
        Ok(dest)
    }

    /// Loads a bank from disk.
    ///
    /// # Errors
    /// Returns an error string if the file is unreadable or holds no bank.
    pub fn load(path: &Path) -> Result<Self, String> {
        match decode_preset_file(&read_import_file(path)?)? {
            PresetFile::Bank(bank) => Ok(bank),
            PresetFile::Single(_) => Err("file holds a single patch, not a bank".to_owned()),
        }
    }
}

/// Contents of an imported preset file.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum PresetFile {
    /// One patch, meant for the edit buffer.
    Single(Box<[u16; SINGLE_WORDS]>),
    /// Two or more presets, meant for the preset slots.
    Bank(PresetBank),
}

/// Encodes a 64-word Single Patch into a canonical synth OS v2.02 Single Preset Bulk Dump
/// SysEx message (`F0 31 40 66 00 <lo_msb lo_lsb hi_msb hi_lsb × 64> F7`, `0x0AC7..=0x0ACE`),
/// preserving all 16 bits of every word cleanly.
#[must_use]
pub fn encode_single_patch_sysex(words: &[u16; 64]) -> Vec<u8> {
    encode_preset_dump(words)
}

fn encode_preset_dump(words: &[u16]) -> Vec<u8> {
    let mut out = Vec::with_capacity(6 + words.len() * 4);
    out.extend_from_slice(&[0xF0, 0x31, 0x40, 0x66, 0x00]);
    for [lo, hi] in words.iter().map(|w| w.to_le_bytes()) {
        out.extend_from_slice(&[lo >> 7, lo & 0x7F, hi >> 7, hi & 0x7F]);
    }
    out.push(0xF7);
    out
}

/// Decodes a preset file: `.mid`, `.syx`, or a `.zip` of one, holding a preset bulk dump
/// (`F0 31 40..7F 66`) or legacy direct SRAM writes (`F0 31 3E/3F 66`), or a raw 128-byte patch.
///
/// # Errors
/// Returns a human-readable error if the file holds no Sunbox presets.
pub fn decode_preset_file(bytes: &[u8]) -> Result<PresetFile, String> {
    let mut single = [0u16; SINGLE_WORDS];
    if bytes.len() == SINGLE_WORDS * 2 {
        for (dst, &pair) in single.iter_mut().zip(bytes.as_chunks::<2>().0) {
            *dst = u16::from_le_bytes(pair);
        }
        return Ok(PresetFile::Single(Box::new(single)));
    }

    let messages = sysex_messages(bytes).map_err(|e| format!("not a Sunbox preset file: {e}"))?;
    let mut got_part = [false; 2];
    let mut other = None;
    for msg in &messages {
        match dump_kind(msg) {
            Some(DumpKind::Presets) => {
                let words = dump_words(msg)?;
                return match words.len() / SINGLE_WORDS {
                    0 => Err("preset dump is too short".to_owned()),
                    1 => {
                        single.copy_from_slice(&words[..SINGLE_WORDS]);
                        Ok(PresetFile::Single(Box::new(single)))
                    }
                    _ => Ok(PresetFile::Bank(PresetBank::from_words(&words))),
                };
            }
            None => {
                if let Some((part, words)) = sram_patch_half(msg) {
                    single[part * 32..][..32].copy_from_slice(&words);
                    got_part[part] = true;
                }
            }
            kind => other = other.or(kind),
        }
    }

    if got_part == [true; 2] {
        return Ok(PresetFile::Single(Box::new(single)));
    }
    Err(match other {
        Some(DumpKind::Waves { .. }) => "this file holds waves: load it on the ROM page",
        Some(DumpKind::Os) => "this file holds an OS update: load it under OPERATING SYSTEM",
        _ => "file contains no Sunbox presets",
    }
    .to_owned())
}

/// Decodes a direct SRAM write (`F0 31 3E/3F 66 <ch> <addr_hi> <addr_lo> ... F7`) of one half of
/// the edit buffer: `0x8300` (part 0) or `0x8400` (part 1).
fn sram_patch_half(msg: &[u8]) -> Option<(usize, [u16; 32])> {
    let &[
        0xF0,
        0x31,
        0x3E | 0x3F,
        0x66,
        _,
        addr_hi,
        addr_lo,
        ref payload @ ..,
        0xF7,
    ] = msg
    else {
        return None;
    };
    let part = match (u16::from(addr_hi) << 7) | u16::from(addr_lo) {
        0x0300 => 0,
        0x0400 => 1,
        _ => return None,
    };
    let quads = payload.as_chunks::<4>().0.first_chunk::<32>()?;
    Some((
        part,
        quads.map(|[hi_msb, hi, lo_msb, lo]| {
            u16::from_be_bytes([((hi_msb & 1) << 7) | hi, ((lo_msb & 1) << 7) | lo])
        }),
    ))
}

/// Reveals `dir` in the platform file manager (Finder / Explorer / xdg-open).
pub fn open_folder_in_os(dir: &Path) {
    let _ = fs::create_dir_all(dir);
    #[cfg(target_os = "macos")]
    {
        let _ = std::process::Command::new("open").arg(dir).spawn();
    }
    #[cfg(target_os = "windows")]
    {
        let _ = std::process::Command::new("explorer").arg(dir).spawn();
    }
    #[cfg(all(not(target_os = "macos"), not(target_os = "windows")))]
    {
        let _ = std::process::Command::new("xdg-open").arg(dir).spawn();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_invalid_os_file() {
        let dir = std::env::temp_dir().join(format!("sunbox-os-invalid-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        let bad = dir.join("not_os.mid");
        fs::write(&bad, b"garbage data").unwrap();
        assert!(import_os_file(&bad, &dir.join("out")).is_err());
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    #[allow(clippy::cast_possible_truncation)]
    fn single_patch_sysex_roundtrip() {
        let mut words = [0u16; 64];
        for (i, w) in words.iter_mut().enumerate() {
            // Note: direct SRAM SysEx encodes hi<7>=1 (`0x31`), hi<6>=0, hi<5:0> preserved, lo full 8 bits.
            *w = 0x8000 | (((i as u16) & 0x3F) << 8) | ((i as u16 * 3) & 0xFF);
        }
        let syx = encode_single_patch_sysex(&words);
        let decoded = decode_preset_file(&syx).expect("decode sysex");
        assert_eq!(decoded, PresetFile::Single(Box::new(words)));
    }

    /// Wraps SysEx messages into a Standard MIDI File, one track each.
    fn smf(messages: &[Vec<u8>]) -> Vec<u8> {
        let tracks = u16::try_from(messages.len()).unwrap();
        let mut out = b"MThd\0\0\0\x06\0\x01".to_vec();
        out.extend(tracks.to_be_bytes());
        out.extend([0, 24]);
        for m in messages {
            let len = m.len() - 1;
            let mut trk = vec![0x00, 0xF0];
            for shift in [21, 14, 7] {
                trk.push(0x80 | u8::try_from((len >> shift) & 0x7F).unwrap());
            }
            trk.push(u8::try_from(len & 0x7F).unwrap());
            trk.extend(&m[1..]);
            trk.extend([0x00, 0xFF, 0x2F, 0x00]);
            out.extend(b"MTrk");
            out.extend(u32::try_from(trk.len()).unwrap().to_be_bytes());
            out.extend(trk);
        }
        out
    }

    #[allow(clippy::cast_possible_truncation)]
    fn test_nvram(words: usize) -> Vec<u16> {
        (0..words)
            .map(|i| (i as u16).wrapping_mul(0x9E37))
            .collect()
    }

    fn wave_dump(bank: u8, words: &[u16]) -> Vec<u8> {
        let mut msg = encode_preset_dump(words);
        msg[2] = 0x40 | bank;
        msg[4] = 0x20;
        msg
    }

    #[test]
    fn full_nvram_dump_in_a_midi_file_imports_all_presets_and_survives_storage() {
        let nvram = test_nvram(0x7B00);
        let file = smf(&[encode_preset_dump(&nvram)]);
        let PresetFile::Bank(bank) = decode_preset_file(&file).unwrap() else {
            panic!("expected a bank");
        };
        assert_eq!((bank.singles.len(), bank.multis.len()), (256, 128));
        assert_eq!(bank.singles[255], nvram[255 * 64..256 * 64]);
        assert_eq!(
            bank.multis[127],
            nvram[0x4000 + 127 * 34..0x4000 + 128 * 34]
        );

        let dir = std::env::temp_dir().join(format!("sunbox-bank-{}", std::process::id()));
        let path = bank.save_to(&dir).unwrap();
        assert_eq!(PresetBank::load(&path).unwrap(), bank);
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn partial_bank_replaces_only_its_own_slots() {
        let old = PresetBank::from_words(&test_nvram(0x5100));
        let new = PresetBank {
            singles: vec![[7; 64]; 3],
            multis: vec![],
        };
        let merged = old.clone().overlaid_with(&new);
        assert_eq!(merged.singles[..3], new.singles);
        assert_eq!(merged.singles[3..], old.singles[3..]);
        assert_eq!(merged.multis, old.multis);
        assert_eq!(PresetBank::default().overlaid_with(&new), new);
    }

    #[test]
    fn damaged_and_mismatched_files_are_rejected_with_a_reason() {
        let mut cut = smf(&[encode_preset_dump(&test_nvram(0x7B00))]);
        cut.truncate(60_000);
        assert!(decode_preset_file(&cut).unwrap_err().contains("cut off"));

        let waves = smf(&[wave_dump(0, &[1; 256])]);
        assert!(decode_preset_file(&waves).unwrap_err().contains("ROM page"));

        let presets = smf(&[encode_preset_dump(&test_nvram(128))]);
        let mut rom = vec![0; FULL_ROM_BYTES];
        assert!(
            overlay_waveset(&presets, &mut rom)
                .unwrap_err()
                .contains("PATCHES")
        );
        assert!(decode_preset_file(b"garbage").is_err());
    }

    #[test]
    fn waveset_fills_its_banks_from_0x0400_and_keeps_the_others() {
        let waves = test_nvram(BANK_WORDS);
        let file = smf(&[
            vec![0xF0, 0x31, 0x0D, 0x79, 0x02, 0xF7],
            wave_dump(2, &waves),
        ]);
        let mut rom = vec![0xEE; FULL_ROM_BYTES];
        assert_eq!(overlay_waveset(&file, &mut rom).unwrap(), [2]);

        let word = |bank: usize, addr: usize| {
            let i = (bank * BANK_WORDS + addr) * 2;
            u16::from_le_bytes([rom[i], rom[i + 1]])
        };
        assert_eq!(word(2, 0x0400), waves[0]);
        assert_eq!(word(2, 0xFFFF), waves[BANK_WORDS - 0x0400 - 1]);
        assert_eq!(word(2, 0x03FF), 0xEEEE);
        assert_eq!(word(3, 0x0000), 0xEEEE);
        assert_eq!(word(1, 0xFFFF), 0xEEEE);
    }
}

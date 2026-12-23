//! Clean runtime Bring-Your-Own (BYO) OS loader for Sunbox.
//!
//! Supports:
//! - Standard MIDI File (`.mid`) containing the synth OS SysEx (`F0 31 7F 66 10 ... F7`)
//! - Raw SysEx dump (`.syx`)
//! - Decoded 16-bit little-endian binary image (`.bin`, 65,024 or 65,536 bytes)
//! - `.zip` archives containing any of the above (stored or DEFLATE-compressed)
//!
//! ZERO copyrighted firmware bytes are embedded anywhere in this crate.

use std::fmt;
use std::fs;
use std::path::{Path, PathBuf};

/// Expected minimum decoded OS image length in 16-bit words (`0x0000..=0x7EFF`).
pub const OS_MIN_WORDS: usize = 0x7F00;
/// Full FRAM address space in 16-bit words (`0x0000..=0x7FFF`).
pub const FRAM_WORDS: usize = 0x8000;

/// Expected PIC17C44 reset vector word (`GOTO 0x1B40`).
const RESET_VECTOR_WORD: u16 = 0xDB40;
/// `"SunSynOS"` packed big-endian per 16-bit word at `0x0009..=0x000C`.
const MAGIC_WORDS: [u16; 4] = [0x5375, 0x6E53, 0x796E, 0x4F53];
/// Fresh-OS marker at `0x7EFF` in distributed `SUNOS_202.MID`.
const FRESH_OS_MARKER: u16 = 0x5555;

/// Errors returned while loading or validating a user-supplied synth OS file.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum LoadError {
    Io(String),
    UnsupportedFormat(String),
    InvalidSmf(String),
    InvalidSysEx(String),
    InvalidZip(String),
    ValidationFailed(String),
}

impl fmt::Display for LoadError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Io(e) => write!(f, "I/O error: {e}"),
            Self::UnsupportedFormat(e) => write!(f, "Unsupported firmware format: {e}"),
            Self::InvalidSmf(e) => write!(f, "Invalid SMF container: {e}"),
            Self::InvalidSysEx(e) => write!(f, "Invalid synth SysEx: {e}"),
            Self::InvalidZip(e) => write!(f, "Invalid ZIP archive: {e}"),
            Self::ValidationFailed(e) => write!(f, "Firmware validation failed: {e}"),
        }
    }
}

impl std::error::Error for LoadError {}

/// Decoded and validated 32K-word Sunbox FRAM OS image.
#[derive(Clone)]
pub struct FirmwareImage {
    /// 32,768 × 16-bit PIC17C44 program/FRAM words (`0x0000..=0x7FFF`).
    pub words: Box<[u16; FRAM_WORDS]>,
    /// OS version word from `0x000D` (e.g. `0x0200` for OS v2.xx).
    pub header_version: u16,
    /// Human-readable description parsed from the image header.
    pub description: String,
    /// SHA-256 hex digest of the input source bytes.
    pub source_sha256: String,
}

impl fmt::Debug for FirmwareImage {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("FirmwareImage")
            .field(
                "header_version",
                &format_args!("0x{:04X}", self.header_version),
            )
            .field("description", &self.description)
            .field("source_sha256", &self.source_sha256)
            .finish_non_exhaustive()
    }
}

impl FirmwareImage {
    /// Loads and validates a synth OS image from disk (`.mid`, `.syx`, `.bin`, or `.zip`).
    ///
    /// # Errors
    /// Returns [`LoadError`] if the file cannot be read, parsed, or validated.
    pub fn from_file(path: impl AsRef<Path>) -> Result<Self, LoadError> {
        let path = path.as_ref();
        let data = fs::read(path).map_err(|e| LoadError::Io(format!("{}: {e}", path.display())))?;
        Self::from_bytes(&data)
    }

    /// Loads and validates a synth OS image from in-memory bytes (auto-detects `.zip`,
    /// `.mid` SMF, `.syx` raw SysEx, or raw `.bin`).
    ///
    /// # Errors
    /// Returns [`LoadError`] if parsing or validation fails.
    pub fn from_bytes(data: &[u8]) -> Result<Self, LoadError> {
        let source_sha256 = sha256_hex(data);

        // ZIP archive (`PK\x03\x04`)
        if data.len() >= 4 && &data[0..4] == b"PK\x03\x04" {
            let extracted = extract_first_firmware_from_zip(data)?;
            let mut img = Self::from_bytes(&extracted)?;
            img.source_sha256 = source_sha256;
            return Ok(img);
        }

        // Standard MIDI File (`MThd`)
        if data.len() >= 14 && &data[0..4] == b"MThd" {
            let sysex = extract_sunbox_sysex_from_smf(data)?;
            let raw = decode_sunbox_os_sysex(&sysex)?;
            return Self::from_raw_bytes(&raw, source_sha256);
        }

        // Raw SysEx (`F0 31 ...`)
        if data.len() >= 8 && data[0] == 0xF0 && data[1] == 0x31 {
            let raw = decode_sunbox_os_sysex(data)?;
            return Self::from_raw_bytes(&raw, source_sha256);
        }

        // Raw decoded 16-bit LE binary (`65,024` or `65,536` bytes)
        if data.len() == OS_MIN_WORDS * 2 || data.len() == FRAM_WORDS * 2 {
            return Self::from_raw_bytes(data, source_sha256);
        }

        Err(LoadError::UnsupportedFormat(format!(
            "unrecognized container ({} bytes)",
            data.len()
        )))
    }

    fn from_raw_bytes(raw: &[u8], source_sha256: String) -> Result<Self, LoadError> {
        if raw.len() < OS_MIN_WORDS * 2
            || raw.len() > FRAM_WORDS * 2
            || !raw.len().is_multiple_of(2)
        {
            return Err(LoadError::ValidationFailed(format!(
                "expected 65024..=65536 even raw bytes, got {}",
                raw.len()
            )));
        }

        let mut words = crate::boxed_words::<FRAM_WORDS>(0xFFFF);
        for (word, bytes) in words.iter_mut().zip(raw.as_chunks().0) {
            *word = u16::from_le_bytes(*bytes);
        }

        if words[0x0000] != RESET_VECTOR_WORD {
            return Err(LoadError::ValidationFailed(format!(
                "invalid reset vector at 0x0000: expected 0x{RESET_VECTOR_WORD:04X}, got 0x{:04X}",
                words[0x0000]
            )));
        }
        if words[0x0009..=0x000C] != MAGIC_WORDS {
            return Err(LoadError::ValidationFailed(
                "missing 'SunSynOS' signature at 0x0009..=0x000C".to_string(),
            ));
        }
        let fresh_ok = words[0x7EFF] == FRESH_OS_MARKER;
        let checksum_ok = verify_image_checksum(&words);
        if !fresh_ok && !checksum_ok {
            return Err(LoadError::ValidationFailed(format!(
                "neither fresh-OS marker (0x5555) nor valid checksum at 0x7FFE..0x7FFF (0x7EFF=0x{:04X})",
                words[0x7EFF]
            )));
        }

        let header_version = words[0x000D];
        let description = extract_os_version_string(&words)
            .unwrap_or_else(|| format!("Synth OS (hdr 0x{header_version:04X})"));

        Ok(Self {
            words,
            header_version,
            description,
            source_sha256,
        })
    }
}

/// Computes the 32-bit additive checksum used by BIOS `0x0B4F` over words `0x0000..0x7EFE`.
#[must_use]
pub fn compute_bios_checksum(words: &[u16; FRAM_WORDS]) -> u32 {
    let mut sum = 0u32;
    for &w in &words[0x0000..0x7EFE] {
        sum = sum.wrapping_add(u32::from(w));
    }
    sum
}

fn verify_image_checksum(words: &[u16; FRAM_WORDS]) -> bool {
    let expected = compute_bios_checksum(words);
    let stored = (u32::from(words[0x7FFE]) << 16) | u32::from(words[0x7FFF]);
    stored == expected && stored != 0
}

fn extract_os_version_string(words: &[u16; FRAM_WORDS]) -> Option<String> {
    // Scan the LCD string region (0x2500..0x2C80) for "SunSyn V" / "OS" banner if present.
    let mut bytes = Vec::with_capacity((0x2C80 - 0x2500) * 2);
    for &w in &words[0x2500..0x2C80] {
        bytes.push((w >> 8) as u8);
        bytes.push((w & 0xFF) as u8);
    }
    let needle = b"SunSyn";
    for pos in 0..bytes.len().saturating_sub(24) {
        if &bytes[pos..pos + needle.len()] == needle {
            let slice = &bytes[pos..(pos + 24).min(bytes.len())];
            let s: String = slice
                .iter()
                .take_while(|&&b| (0x20..=0x7E).contains(&b))
                .map(|&b| b as char)
                .collect();
            let trimmed = s.trim();
            if trimmed.len() >= 8 {
                return Some(trimmed.to_string());
            }
        }
    }
    None
}

/// Attempts to locate a local synth OS file for testing/development from:
/// 1. `SYNTH_FW_PATH` environment variable
/// 2. `private-os/SUNOS_202.MID` relative to workspace root / current directory
#[must_use]
pub fn discover_local_firmware() -> Option<PathBuf> {
    if let Ok(p) = std::env::var("SYNTH_FW_PATH") {
        let pb = PathBuf::from(p);
        if pb.is_file() {
            return Some(pb);
        }
    }
    [
        "private-os/SUNOS_202.MID",
        "../../private-os/SUNOS_202.MID",
        "../private-os/SUNOS_202.MID",
    ]
    .map(PathBuf::from)
    .into_iter()
    .find(|path| path.is_file())
}

/// Extracts every SysEx message (`F0 ... F7`) from a `.mid` SMF, raw `.syx`, or `.zip` holding
/// one of those. A message cut off by the end of the file is returned without its closing `F7`.
///
/// # Errors
/// Returns [`LoadError`] if the container is malformed or holds no SysEx.
pub fn sysex_messages(data: &[u8]) -> Result<Vec<Vec<u8>>, LoadError> {
    if data.starts_with(b"PK\x03\x04") {
        let inner = extract_first_firmware_from_zip(data)?;
        if inner.starts_with(b"PK\x03\x04") {
            return Err(LoadError::InvalidZip("nested ZIP archive".to_string()));
        }
        return sysex_messages(&inner);
    }
    if data.starts_with(b"MThd") {
        return smf_sysex_messages(data);
    }
    let messages: Vec<Vec<u8>> = data
        .split_inclusive(|&b| b == 0xF7)
        .filter_map(|part| {
            let start = part.iter().position(|&b| b == 0xF0)?;
            Some(part[start..].to_vec())
        })
        .collect();
    if messages.is_empty() {
        return Err(LoadError::InvalidSysEx(
            "no SysEx message found".to_string(),
        ));
    }
    Ok(messages)
}

/// Finds the synth OS SysEx (`F0 31 7F 66 10 ... F7`) in a Standard MIDI File.
fn extract_sunbox_sysex_from_smf(data: &[u8]) -> Result<Vec<u8>, LoadError> {
    let mut os = smf_sysex_messages(data)?
        .into_iter()
        .find(|m| m.len() > 17 && m[1..4] == [0x31, 0x7F, 0x66] && (m[4] & 0x10) != 0)
        .ok_or_else(|| {
            LoadError::InvalidSmf("no synth OS SysEx (F0 31 7F 66 10) found in SMF".to_string())
        })?;
    if os.last() != Some(&0xF7) {
        os.push(0xF7);
    }
    Ok(os)
}

/// Collects all SysEx messages of a Standard MIDI File in track order, joining `F7` continuations.
fn smf_sysex_messages(data: &[u8]) -> Result<Vec<Vec<u8>>, LoadError> {
    if data.len() < 14 || &data[0..4] != b"MThd" {
        return Err(LoadError::InvalidSmf("missing MThd header".to_string()));
    }
    let hdr_len = u32::from_be_bytes([data[4], data[5], data[6], data[7]]) as usize;
    let mut pos = 8usize
        .checked_add(hdr_len)
        .ok_or_else(|| LoadError::InvalidSmf("header length overflow".to_string()))?;
    let mut messages: Vec<Vec<u8>> = Vec::new();

    while pos + 8 <= data.len() {
        let tag = &data[pos..pos + 4];
        let trk_len =
            u32::from_be_bytes([data[pos + 4], data[pos + 5], data[pos + 6], data[pos + 7]])
                as usize;
        pos += 8;
        let end = pos.saturating_add(trk_len).min(data.len());
        if tag == b"MTrk"
            && let Err(e) = collect_track_sysex(data, pos, end, &mut messages)
            && messages.is_empty()
        {
            return Err(e);
        }
        pos = end;
    }

    if messages.is_empty() {
        return Err(LoadError::InvalidSmf(
            "no SysEx message found in SMF".to_string(),
        ));
    }
    Ok(messages)
}

fn collect_track_sysex(
    data: &[u8],
    mut cur: usize,
    end: usize,
    messages: &mut Vec<Vec<u8>>,
) -> Result<(), LoadError> {
    let mut running_status = 0u8;
    while cur < end {
        let _delta_time = read_vlq(data, &mut cur, end)?;
        if cur >= end {
            break;
        }
        let b = data[cur];
        let status = if b & 0x80 != 0 {
            cur += 1;
            if b < 0xF0 {
                running_status = b;
            }
            b
        } else {
            running_status
        };
        match status {
            0xF0 | 0xF7 => {
                let len = read_vlq(data, &mut cur, end)?;
                let body_end = cur.saturating_add(len).min(end);
                let body = &data[cur..body_end];
                cur = body_end;
                if status == 0xF0 {
                    let mut msg = Vec::with_capacity(body.len() + 1);
                    msg.push(0xF0);
                    msg.extend_from_slice(body);
                    messages.push(msg);
                } else if let Some(open) = messages.last_mut().filter(|m| m.last() != Some(&0xF7)) {
                    open.extend_from_slice(body);
                }
            }
            0xFF => {
                cur += 1; // meta type
                let len = read_vlq(data, &mut cur, end)?;
                cur = cur.saturating_add(len).min(end);
            }
            0x80..=0xBF | 0xE0..=0xEF => cur = cur.saturating_add(2).min(end),
            0xC0..=0xDF => cur = cur.saturating_add(1).min(end),
            _ => break,
        }
    }
    Ok(())
}

fn read_vlq(data: &[u8], cur: &mut usize, end: usize) -> Result<usize, LoadError> {
    let mut val = 0usize;
    for _ in 0..5 {
        if *cur >= end {
            return Err(LoadError::InvalidSmf("truncated VLQ".to_string()));
        }
        let b = data[*cur];
        *cur += 1;
        val = (val << 7) | usize::from(b & 0x7F);
        if b & 0x80 == 0 {
            return Ok(val);
        }
    }
    Err(LoadError::InvalidSmf("VLQ exceeds 5 bytes".to_string()))
}

/// Decodes a `F0 31 7F 66 10 <msb,lsb>... F7` SysEx message into raw bytes.
fn decode_sunbox_os_sysex(syx: &[u8]) -> Result<Vec<u8>, LoadError> {
    if syx.len() < 16 || syx[0] != 0xF0 {
        return Err(LoadError::InvalidSysEx("missing F0 start byte".to_string()));
    }
    if syx[1] != 0x31 || syx[2] != 0x7F || syx[3] != 0x66 || (syx[4] & 0x10) == 0 {
        return Err(LoadError::InvalidSysEx(format!(
            "unexpected JoMoX OS header: {:02X} {:02X} {:02X} {:02X}",
            syx[1], syx[2], syx[3], syx[4]
        )));
    }
    let payload_end = syx.iter().position(|&b| b == 0xF7).unwrap_or(syx.len());
    let payload = &syx[5..payload_end];
    if payload.len() < OS_MIN_WORDS * 4 || !payload.len().is_multiple_of(2) {
        return Err(LoadError::InvalidSysEx(format!(
            "unexpected 7-bit payload length: {} bytes",
            payload.len()
        )));
    }
    let mut raw = Vec::with_capacity(payload.len() / 2);
    for pair in payload.chunks_exact(2) {
        let msb = pair[0];
        let lsb = pair[1];
        if msb > 1 || lsb > 0x7F {
            return Err(LoadError::InvalidSysEx(format!(
                "invalid 7-bit nibble pair ({msb:#04X}, {lsb:#04X})"
            )));
        }
        raw.push((msb << 7) | lsb);
    }
    Ok(raw)
}

/// Minimal, zero-bloat ZIP extractor supporting Stored (method 0) and Deflate (method 8).
fn extract_first_firmware_from_zip(data: &[u8]) -> Result<Vec<u8>, LoadError> {
    let mut pos = 0usize;
    while pos + 30 <= data.len() {
        if &data[pos..pos + 4] != b"PK\x03\x04" {
            break;
        }
        let flags = u16::from_le_bytes([data[pos + 6], data[pos + 7]]);
        let method = u16::from_le_bytes([data[pos + 8], data[pos + 9]]);
        let comp_size = u32::from_le_bytes([
            data[pos + 18],
            data[pos + 19],
            data[pos + 20],
            data[pos + 21],
        ]) as usize;
        let name_len = u16::from_le_bytes([data[pos + 26], data[pos + 27]]) as usize;
        let extra_len = u16::from_le_bytes([data[pos + 28], data[pos + 29]]) as usize;
        let name_start = pos + 30;
        let data_start = name_start + name_len + extra_len;
        if data_start > data.len() {
            return Err(LoadError::InvalidZip("truncated local header".to_string()));
        }
        let name = String::from_utf8_lossy(&data[name_start..name_start + name_len]).to_lowercase();

        // If data descriptor bit (bit 3) is set and comp_size == 0, scan for next PK header.
        let entry_end = if (flags & 0x08) != 0 && comp_size == 0 {
            find_next_pk_sig(data, data_start).unwrap_or(data.len())
        } else {
            data_start.saturating_add(comp_size).min(data.len())
        };

        let is_candidate = Path::new(&name)
            .extension()
            .is_some_and(|ext| ["mid", "syx", "bin"].iter().any(|known| ext == *known))
            && !name.starts_with("__macosx/");

        if is_candidate {
            let compressed = &data[data_start..entry_end];
            let content = match method {
                0 => compressed.to_vec(),
                8 => miniz_oxide::inflate::decompress_to_vec(compressed).map_err(|e| {
                    LoadError::InvalidZip(format!("deflate failed for {name}: {e:?}"))
                })?,
                m => {
                    return Err(LoadError::InvalidZip(format!(
                        "unsupported ZIP compression method {m}"
                    )));
                }
            };
            return Ok(content);
        }

        pos = entry_end;
        if (flags & 0x08) != 0 && pos + 12 <= data.len() {
            if &data[pos..pos + 4] == b"PK\x07\x08" {
                pos += 16;
            } else if comp_size != 0 {
                pos += 12;
            }
        }
    }

    Err(LoadError::InvalidZip(
        "no .mid, .syx, or .bin firmware entry found in ZIP".to_string(),
    ))
}

fn find_next_pk_sig(data: &[u8], start: usize) -> Option<usize> {
    if start + 4 > data.len() {
        return None;
    }
    for i in start..=(data.len() - 4) {
        if &data[i..i + 4] == b"PK\x03\x04"
            || &data[i..i + 4] == b"PK\x01\x02"
            || &data[i..i + 4] == b"PK\x07\x08"
        {
            return Some(i);
        }
    }
    None
}

/// Compact pure-Rust SHA-256 hex digest (FIPS 180-4) for firmware fingerprinting.
#[must_use]
pub fn sha256_hex(data: &[u8]) -> String {
    const K: [u32; 64] = [
        0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4,
        0xab1c5ed5, 0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe,
        0x9bdc06a7, 0xc19bf174, 0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f,
        0x4a7484aa, 0x5cb0a9dc, 0x76f988da, 0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7,
        0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967, 0x27b70a85, 0x2e1b2138, 0x4d2c6dfc,
        0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85, 0xa2bfe8a1, 0xa81a664b,
        0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070, 0x19a4c116,
        0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
        0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7,
        0xc67178f2,
    ];
    let mut h: [u32; 8] = [
        0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab,
        0x5be0cd19,
    ];
    let bit_len = (data.len() as u64) * 8;
    let mut msg = data.to_vec();
    msg.push(0x80);
    while (msg.len() % 64) != 56 {
        msg.push(0);
    }
    msg.extend_from_slice(&bit_len.to_be_bytes());

    let mut w = [0u32; 64];
    for block in msg.chunks_exact(64) {
        for i in 0..16 {
            w[i] = u32::from_be_bytes([
                block[i * 4],
                block[i * 4 + 1],
                block[i * 4 + 2],
                block[i * 4 + 3],
            ]);
        }
        for i in 16..64 {
            let s0 = w[i - 15].rotate_right(7) ^ w[i - 15].rotate_right(18) ^ (w[i - 15] >> 3);
            let s1 = w[i - 2].rotate_right(17) ^ w[i - 2].rotate_right(19) ^ (w[i - 2] >> 10);
            w[i] = w[i - 16]
                .wrapping_add(s0)
                .wrapping_add(w[i - 7])
                .wrapping_add(s1);
        }
        let [mut a, mut b, mut c, mut d, mut e, mut f, mut g, mut hh] = h;
        for i in 0..64 {
            let s1 = e.rotate_right(6) ^ e.rotate_right(11) ^ e.rotate_right(25);
            let ch = (e & f) ^ ((!e) & g);
            let t1 = hh
                .wrapping_add(s1)
                .wrapping_add(ch)
                .wrapping_add(K[i])
                .wrapping_add(w[i]);
            let s0 = a.rotate_right(2) ^ a.rotate_right(13) ^ a.rotate_right(22);
            let maj = (a & b) ^ (a & c) ^ (b & c);
            let t2 = s0.wrapping_add(maj);
            hh = g;
            g = f;
            f = e;
            e = d.wrapping_add(t1);
            d = c;
            c = b;
            b = a;
            a = t1.wrapping_add(t2);
        }
        h[0] = h[0].wrapping_add(a);
        h[1] = h[1].wrapping_add(b);
        h[2] = h[2].wrapping_add(c);
        h[3] = h[3].wrapping_add(d);
        h[4] = h[4].wrapping_add(e);
        h[5] = h[5].wrapping_add(f);
        h[6] = h[6].wrapping_add(g);
        h[7] = h[7].wrapping_add(hh);
    }

    let mut out = String::with_capacity(64);
    for word in h {
        use std::fmt::Write as _;
        let _ = write!(&mut out, "{word:08x}");
    }
    out
}

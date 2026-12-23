//! Pure-Rust WAV decoder & Sunbox RCO Wave Flash ROM Builder.
//!
//! Decodes 8/16/24/32-bit PCM, 32/64-bit IEEE float, and `WAVE_FORMAT_EXTENSIBLE` `.wav` files,
//! parses optional RIFF `smpl` loop points, resamples cleanly with windowed-sinc anti-aliasing
//! into 256-sample Q15 hardware wave pages (`sunbox_core::cc0_rom::WAVE_LEN`), and hot-loads
//! them into any of the 8 TMS320C25 Wave Flash banks (`252` pages per bank).

#![allow(
    clippy::cast_possible_truncation,
    clippy::cast_precision_loss,
    clippy::cast_sign_loss,
    clippy::cast_possible_wrap
)]

use std::f64::consts::PI;

use sunbox_core::cc0_rom::{WAVE_LEN, WAVES_PER_BANK};

/// Decoded WAV metadata & mono normalized samples (`[-1.0, 1.0]`).
#[derive(Debug, Clone)]
pub struct DecodedWav {
    pub sample_rate: u32,
    pub channels: u16,
    pub bits_per_sample: u16,
    pub is_float: bool,
    pub samples: Vec<f32>,
    /// Optional `(loop_start, loop_end)` sample frame range from RIFF `smpl` chunk.
    pub loop_points: Option<(usize, usize)>,
}

/// How to slice a decoded `.wav` into Sunbox 256-word RCO Wave Flash pages.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WaveImportMode {
    /// Resample the entire clip (or loop region) into 1 crisp single-cycle 256-sample wave.
    SingleCycle,
    /// Resample to native TMS320C25 rate (`35,381.4 Hz`) and pack sequential 256-sample pages.
    MultiPagePcm,
}

/// Result of converting a `.wav` into hardware Q15 pages ready for `WaveFlash::write_wave_page`.
#[derive(Debug, Clone)]
pub struct BuiltWavePages {
    pub pages: Vec<[i16; WAVE_LEN]>,
    pub summary: String,
    pub loop_start_page: u8,
}

/// Decodes a RIFF WAVE file supporting:
/// - PCM (`format = 1`): 8-bit unsigned, 16-bit signed, 24-bit signed, 32-bit signed
/// - IEEE Float (`format = 3`): 32-bit float, 64-bit float
/// - `WAVE_FORMAT_EXTENSIBLE` (`format = 0xFFFE`): sub-format GUID for PCM or IEEE float
/// - Optional `smpl` chunk loop start/end frame points
///
/// # Errors
/// Returns a descriptive error string if the input is not a valid/supported WAV file.
#[allow(clippy::too_many_lines)]
pub fn decode_wav(bytes: &[u8]) -> Result<DecodedWav, String> {
    if bytes.len() < 12 || &bytes[0..4] != b"RIFF" || &bytes[8..12] != b"WAVE" {
        return Err("not a RIFF WAVE file".to_owned());
    }

    let mut pos = 12usize;
    let mut channels = 0u16;
    let mut sample_rate = 0u32;
    let mut bits_per_sample = 0u16;
    let mut is_float = false;
    let mut got_fmt = false;
    let mut data_slice: Option<&[u8]> = None;
    let mut loop_points: Option<(usize, usize)> = None;

    while pos + 8 <= bytes.len() {
        let id = &bytes[pos..pos + 4];
        let size = u32::from_le_bytes(
            bytes[pos + 4..pos + 8]
                .try_into()
                .map_err(|_| "truncated chunk header".to_owned())?,
        ) as usize;
        pos += 8;
        let end = pos.saturating_add(size).min(bytes.len());
        let chunk = &bytes[pos..end];

        if id == b"fmt " {
            if chunk.len() < 16 {
                return Err("truncated fmt chunk".to_owned());
            }
            let mut format_tag = u16::from_le_bytes([chunk[0], chunk[1]]);
            channels = u16::from_le_bytes([chunk[2], chunk[3]]);
            sample_rate = u32::from_le_bytes([chunk[4], chunk[5], chunk[6], chunk[7]]);
            bits_per_sample = u16::from_le_bytes([chunk[14], chunk[15]]);

            if format_tag == 0xFFFE {
                // WAVE_FORMAT_EXTENSIBLE: sub-format GUID at offset 24..40 (first 2 bytes = tag)
                if chunk.len() < 40 {
                    return Err("truncated WAVE_FORMAT_EXTENSIBLE chunk".to_owned());
                }
                let sub_tag = u16::from_le_bytes([chunk[24], chunk[25]]);
                format_tag = sub_tag;
            }
            is_float = format_tag == 3;
            if format_tag != 1 && format_tag != 3 {
                return Err(format!("unsupported WAV format tag 0x{format_tag:04X}"));
            }
            if channels == 0 || sample_rate == 0 {
                return Err("invalid WAV channels or sample rate".to_owned());
            }
            got_fmt = true;
        } else if id == b"data" {
            data_slice = Some(chunk);
        } else if id == b"smpl" && chunk.len() >= 60 {
            let num_loops = u32::from_le_bytes([chunk[28], chunk[29], chunk[30], chunk[31]]);
            if num_loops > 0 {
                let start =
                    u32::from_le_bytes([chunk[44], chunk[45], chunk[46], chunk[47]]) as usize;
                let end_pt =
                    u32::from_le_bytes([chunk[48], chunk[49], chunk[50], chunk[51]]) as usize;
                if end_pt > start {
                    loop_points = Some((start, end_pt));
                }
            }
        }

        // RIFF chunks are word-aligned (padded to even byte boundary).
        pos = end + (size & 1);
    }

    if !got_fmt {
        return Err("missing fmt chunk in WAV file".to_owned());
    }
    let data = data_slice.ok_or_else(|| "missing data chunk in WAV file".to_owned())?;

    let bytes_per_sample = match (is_float, bits_per_sample) {
        (false, 8) => 1usize,
        (false, 16) => 2,
        (false, 24) => 3,
        (false | true, 32) => 4,
        (true, 64) => 8,
        _ => {
            return Err(format!(
                "unsupported WAV bit depth: {bits_per_sample}-bit {}",
                if is_float { "float" } else { "PCM" }
            ));
        }
    };

    let ch = usize::from(channels);
    let frame_bytes = bytes_per_sample * ch;
    let frame_count = data.len() / frame_bytes;
    if frame_count == 0 {
        return Err("WAV file contains 0 audio frames".to_owned());
    }

    let inv_ch = 1.0 / (ch as f64);
    let mut mono = Vec::with_capacity(frame_count);

    for f in 0..frame_count {
        let mut acc = 0.0f64;
        for c in 0..ch {
            let off = f * frame_bytes + c * bytes_per_sample;
            let s: f64 = match (is_float, bits_per_sample) {
                (false, 8) => (f64::from(data[off]) - 128.0) / 128.0,
                (false, 16) => f64::from(i16::from_le_bytes([data[off], data[off + 1]])) / 32_768.0,
                (false, 24) => {
                    let raw = (i32::from(data[off])
                        | (i32::from(data[off + 1]) << 8)
                        | (i32::from(data[off + 2]) << 16))
                        << 8
                        >> 8;
                    f64::from(raw) / 8_388_608.0
                }
                (false, 32) => {
                    let raw = i32::from_le_bytes([
                        data[off],
                        data[off + 1],
                        data[off + 2],
                        data[off + 3],
                    ]);
                    f64::from(raw) / 2_147_483_648.0
                }
                (true, 32) => f64::from(f32::from_le_bytes([
                    data[off],
                    data[off + 1],
                    data[off + 2],
                    data[off + 3],
                ])),
                (true, 64) => f64::from_le_bytes([
                    data[off],
                    data[off + 1],
                    data[off + 2],
                    data[off + 3],
                    data[off + 4],
                    data[off + 5],
                    data[off + 6],
                    data[off + 7],
                ]),
                _ => 0.0,
            };
            if s.is_finite() {
                acc += s;
            }
        }
        mono.push((acc * inv_ch) as f32);
    }

    let valid_loop = loop_points.filter(|&(s, e)| s < frame_count && e <= frame_count && e > s);

    Ok(DecodedWav {
        sample_rate,
        channels,
        bits_per_sample,
        is_float,
        samples: mono,
        loop_points: valid_loop,
    })
}

/// Converts a [`DecodedWav`] into 1 or more normalized 256-sample Q15 hardware wave pages
/// using windowed-sinc anti-aliased resampling.
#[must_use]
pub fn build_wave_pages(
    wav: &DecodedWav,
    mode: WaveImportMode,
    start_slot: u8,
    use_loop_region: bool,
) -> BuiltWavePages {
    let max_pages = WAVES_PER_BANK
        .saturating_sub(usize::from(start_slot))
        .max(1);

    let (src_slice, loop_page_rel) = match mode {
        WaveImportMode::SingleCycle => {
            if use_loop_region
                && let Some((ls, le)) = wav.loop_points
                && le > ls + 4
            {
                (&wav.samples[ls..le], 0usize)
            } else {
                (&wav.samples[..], 0usize)
            }
        }
        WaveImportMode::MultiPagePcm => {
            let lp = if use_loop_region && let Some((ls, _)) = wav.loop_points {
                let ratio = 35_381.4 / f64::from(wav.sample_rate.max(8_000));
                ((ls as f64 * ratio) / WAVE_LEN as f64).round() as usize
            } else {
                0
            };
            (&wav.samples[..], lp)
        }
    };

    let target_len = match mode {
        WaveImportMode::SingleCycle => WAVE_LEN,
        WaveImportMode::MultiPagePcm => {
            let ratio = 35_381.4 / f64::from(wav.sample_rate.max(8_000));
            let raw = (src_slice.len() as f64 * ratio)
                .round()
                .max(WAVE_LEN as f64) as usize;
            let pages = raw.div_ceil(WAVE_LEN).clamp(1, max_pages.min(64));
            pages * WAVE_LEN
        }
    };

    let mut resampled = resample_windowed_sinc(src_slice, target_len);

    // DC removal + peak normalization to 0.94 full-scale Q15.
    let mean = resampled.iter().map(|&x| f64::from(x)).sum::<f64>() / resampled.len().max(1) as f64;
    let mut peak = 1e-6f64;
    for s in &mut resampled {
        let v = f64::from(*s) - mean;
        peak = peak.max(v.abs());
        *s = v as f32;
    }
    let gain = (0.94 * 32_767.0) / peak;

    let mut pages = Vec::with_capacity(target_len / WAVE_LEN);
    for chunk in resampled.chunks_exact(WAVE_LEN) {
        let mut page = [0i16; WAVE_LEN];
        for (dst, &s) in page.iter_mut().zip(chunk.iter()) {
            *dst = (f64::from(s) * gain).clamp(-32_767.0, 32_767.0).round() as i16;
        }
        pages.push(page);
    }

    let loop_start_page = (usize::from(start_slot) + loop_page_rel).min(WAVES_PER_BANK - 1) as u8;
    let kind_str = if wav.is_float { "FLOAT" } else { "PCM" };
    let loop_str = wav
        .loop_points
        .map_or_else(String::new, |(s, e)| format!(" · SMPL {s}..{e}"));
    let summary = format!(
        "{} HZ · {} CH · {}-BIT {} · {} PAGE(S){loop_str}",
        wav.sample_rate,
        wav.channels,
        wav.bits_per_sample,
        kind_str,
        pages.len()
    );

    BuiltWavePages {
        pages,
        summary,
        loop_start_page,
    }
}

/// Windowed-sinc (Blackman-Harris 8-lobe) anti-aliased resampler from `src.len()` to `dst_len`.
fn resample_windowed_sinc(src: &[f32], dst_len: usize) -> Vec<f32> {
    if src.is_empty() || dst_len == 0 {
        return vec![0.0; dst_len];
    }
    if src.len() == dst_len {
        return src.to_vec();
    }

    let n_src = src.len();
    let ratio = n_src as f64 / dst_len as f64;
    let cutoff = (1.0 / ratio).min(1.0);
    let lobes = 8.0_f64;
    let radius = (lobes / cutoff).ceil() as isize;

    let mut out = Vec::with_capacity(dst_len);
    for i in 0..dst_len {
        let center = (i as f64 + 0.5) * ratio - 0.5;
        let c_idx = center.floor() as isize;
        let mut acc = 0.0f64;
        let mut w_sum = 0.0f64;
        for k in (c_idx - radius)..=(c_idx + radius) {
            let x = center - k as f64;
            let u = x * cutoff;
            if u.abs() >= lobes {
                continue;
            }
            let sinc = if u.abs() < 1e-9 {
                1.0
            } else {
                let pu = PI * u;
                pu.sin() / pu
            };
            // Hann window over [-lobes, +lobes]
            let win = 0.5 * (1.0 + (PI * u / lobes).cos());
            let w = sinc * win;
            let clamped = k.clamp(0, (n_src - 1) as isize) as usize;
            acc += f64::from(src[clamped]) * w;
            w_sum += w;
        }
        out.push(if w_sum.abs() > 1e-9 {
            (acc / w_sum) as f32
        } else {
            0.0
        });
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn make_wav(
        format: u16,
        ch: u16,
        sr: u32,
        bps: u16,
        data: &[u8],
        smpl: Option<(u32, u32)>,
    ) -> Vec<u8> {
        let mut chunks = Vec::new();
        // fmt chunk
        let fmt_size: u32 = if format == 0xFFFE { 40 } else { 16 };
        chunks.extend_from_slice(b"fmt ");
        chunks.extend_from_slice(&fmt_size.to_le_bytes());
        chunks.extend_from_slice(&format.to_le_bytes());
        chunks.extend_from_slice(&ch.to_le_bytes());
        chunks.extend_from_slice(&sr.to_le_bytes());
        let byte_rate = sr * u32::from(ch) * u32::from(bps / 8);
        chunks.extend_from_slice(&byte_rate.to_le_bytes());
        let align = ch * (bps / 8);
        chunks.extend_from_slice(&align.to_le_bytes());
        chunks.extend_from_slice(&bps.to_le_bytes());
        if format == 0xFFFE {
            chunks.extend_from_slice(&22u16.to_le_bytes());
            chunks.extend_from_slice(&bps.to_le_bytes());
            chunks.extend_from_slice(&3u32.to_le_bytes()); // channel mask
            chunks.extend_from_slice(&3u16.to_le_bytes()); // IEEE float sub-format
            chunks.extend_from_slice(&[0u8; 14]);
        }

        if let Some((ls, le)) = smpl {
            chunks.extend_from_slice(b"smpl");
            chunks.extend_from_slice(&60u32.to_le_bytes());
            let mut s = [0u8; 60];
            s[28..32].copy_from_slice(&1u32.to_le_bytes()); // 1 loop
            s[44..48].copy_from_slice(&ls.to_le_bytes());
            s[48..52].copy_from_slice(&le.to_le_bytes());
            chunks.extend_from_slice(&s);
        }

        chunks.extend_from_slice(b"data");
        chunks.extend_from_slice(&(data.len() as u32).to_le_bytes());
        chunks.extend_from_slice(data);
        if data.len() % 2 == 1 {
            chunks.push(0);
        }

        let mut out = Vec::with_capacity(12 + chunks.len());
        out.extend_from_slice(b"RIFF");
        out.extend_from_slice(&((4 + chunks.len()) as u32).to_le_bytes());
        out.extend_from_slice(b"WAVE");
        out.extend_from_slice(&chunks);
        out
    }

    #[test]
    fn decodes_8_16_24_32_pcm_and_32_64_float_and_extensible_with_smpl() {
        // 8-bit unsigned PCM
        let w8 = make_wav(1, 1, 44_100, 8, &[128, 255, 0, 128], None);
        let d8 = decode_wav(&w8).unwrap();
        assert_eq!(d8.samples.len(), 4);
        assert!(d8.samples[1] > 0.9);
        assert!(d8.samples[2] < -0.9);

        // 16-bit stereo PCM + smpl loop
        let mut raw16 = Vec::new();
        for i in 0..64i32 {
            let v = (((f64::from(i) / 64.0) * std::f64::consts::TAU).sin() * 30_000.0) as i16;
            raw16.extend_from_slice(&v.to_le_bytes());
            raw16.extend_from_slice(&v.to_le_bytes());
        }
        let w16 = make_wav(1, 2, 48_000, 16, &raw16, Some((8, 56)));
        let d16 = decode_wav(&w16).unwrap();
        assert_eq!(d16.loop_points, Some((8, 56)));
        let built = build_wave_pages(&d16, WaveImportMode::SingleCycle, 10, true);
        assert_eq!(built.pages.len(), 1);
        let peak = built.pages[0].iter().map(|&s| s.abs()).max().unwrap_or(0);
        assert!(peak > 28_000);

        // 24-bit PCM
        let mut raw24 = Vec::new();
        for &v in &[0i32, 4_194_304, -4_194_304] {
            raw24.push((v & 0xFF) as u8);
            raw24.push(((v >> 8) & 0xFF) as u8);
            raw24.push(((v >> 16) & 0xFF) as u8);
        }
        let d24 = decode_wav(&make_wav(1, 1, 44_100, 24, &raw24, None)).unwrap();
        assert!((d24.samples[1] - 0.5).abs() < 1e-3);
        assert!((d24.samples[2] + 0.5).abs() < 1e-3);

        // 32-bit PCM
        let mut raw32 = Vec::new();
        for &v in &[0i32, 1_073_741_824, -1_073_741_824] {
            raw32.extend_from_slice(&v.to_le_bytes());
        }
        let d32 = decode_wav(&make_wav(1, 1, 44_100, 32, &raw32, None)).unwrap();
        assert!((d32.samples[1] - 0.5).abs() < 1e-3);

        // 32-bit float WAVE_FORMAT_EXTENSIBLE
        let mut raw_f32 = Vec::new();
        for &v in &[0.0f32, 0.75, -0.75] {
            raw_f32.extend_from_slice(&v.to_le_bytes());
        }
        let dec_f32 = decode_wav(&make_wav(0xFFFE, 1, 44_100, 32, &raw_f32, None)).unwrap();
        assert!(dec_f32.is_float);
        assert!((dec_f32.samples[1] - 0.75).abs() < 1e-5);

        // 64-bit float
        let mut raw_f64 = Vec::new();
        for &v in &[0.0f64, -0.5, 0.5] {
            raw_f64.extend_from_slice(&v.to_le_bytes());
        }
        let dec_f64 = decode_wav(&make_wav(3, 1, 44_100, 64, &raw_f64, None)).unwrap();
        assert!((dec_f64.samples[1] + 0.5).abs() < 1e-5);
    }
}

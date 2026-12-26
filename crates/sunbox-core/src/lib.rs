//! Sunbox pure-silicon emulator core.
//!
//! Architecture:
//! - Unmodified synth OS v2.02 + BIOS v1.00 firmware executes on the cycle-accurate
//!   emulated Microchip PIC17C44 (`16.000 MHz` / `4.000 MHz` `F_cyc`), servicing real MIDI/SysEx
//!   USART and timer interrupts, voice allocation, calibration, and hardware CV/latch refresh.
//! - Embedded 759-word Texas Instruments TMS320C25 RCO wavetable/FM DSP executes at its native
//!   `35,381.4 Hz` loop rate reading an 8-bank external Wave Flash (CC0 1.0 default or user-loaded).
//! - Discrete analogue VCO 1 & VCO 2 per voice (16 oscillators total) are built directly on
//!   `cb-spmp` (exact continuous waveforms), and the VCF and VCA behind them on `exco`
//!   (the circuit's differential equations, solved on those waveforms).
//! - 8 discrete analog voice cards emulate the 13-bit 32-ch S&H CV mux, 4-pole morphable X-Pole
//!   LP/HP analog VCF, 2 analog RC envelopes, 4 analog routing elements, VCA, and stereo panning.

#![allow(
    clippy::cast_possible_truncation,
    clippy::cast_possible_wrap,
    clippy::cast_sign_loss,
    clippy::cast_precision_loss,
    clippy::doc_markdown,
    clippy::many_single_char_names,
    clippy::unreadable_literal,
    clippy::too_many_lines,
    clippy::too_many_arguments,
    clippy::struct_excessive_bools,
    clippy::inline_always
)]

pub mod bus;
pub mod cc0_rom;
pub mod engine;
pub mod lfo;
pub mod loader;
pub mod pic17c44;
pub mod tms320c25;
mod vcf;
pub mod vco;
pub mod voice;

pub use engine::{Arpeggiator, BootReport, SingleEdit, SunboxEngine};
pub use loader::{FirmwareImage, LoadError, discover_local_firmware, sysex_messages};

/// Synth display name.
pub const SYNTH_NAME: &str = "Sunbox";

/// Allocates `N` words of memory directly on the heap: these arrays are too big for the stack.
fn boxed_words<const N: usize>(fill: u16) -> Box<[u16; N]> {
    vec![fill; N]
        .into_boxed_slice()
        .try_into()
        .expect("invariant: the vector holds N words")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn engine_compiles_and_renders_silence_without_firmware() {
        let mut eng = SunboxEngine::new(44_100.0);
        assert!(!eng.is_booted());
        let mut l = [1.0f32; 64];
        let mut r = [1.0f32; 64];
        eng.render_stereo(&mut l, &mut r);
        assert!(l.iter().all(|&s| s == 0.0));
        assert!(r.iter().all(|&s| s == 0.0));
    }

    #[test]
    fn cc0_wave_flash_is_non_silent_and_dc_balanced() {
        let flash = cc0_rom::WaveFlash::generate_cc0();
        for bank in 0..8u8 {
            let mut sum = 0i64;
            let mut peak = 0i32;
            for i in 0..256u16 {
                let s = flash.read(bank, 0x0600 + i) as i16;
                sum += i64::from(s);
                peak = peak.max(i32::from(s).abs());
            }
            assert!(peak > 15_000, "bank {bank} wave 2 peak too low: {peak}");
            assert!(
                (sum.abs() / 256) < 200,
                "bank {bank} wave 2 DC offset too high"
            );
        }
    }
}

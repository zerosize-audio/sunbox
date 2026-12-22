//! Sunbox VST3 / CLAP instrument plugin built on `zerosize-ui` and `sunbox-core`.

#![allow(clippy::doc_markdown)]

pub mod analyzer;
pub mod bg3d;
pub mod editor;
pub mod engine;
pub mod os_files;
pub mod params;
pub mod patch_model;
pub mod resampler;
pub mod scale;
pub mod settings;
pub mod value_entry;
pub mod wav_rom;

use std::num::NonZeroU32;
use std::sync::atomic::Ordering;
use std::sync::{Arc, PoisonError};

use nih_plug::prelude::*;
use zerosize_ui::Skin;

use crate::engine::{Control, EngineWorker, RestorePatchPayload, Shared};
use crate::params::{NUM_CC_PARAMS, PARAM_CC, SunboxParams};
use crate::resampler::CubicHermiteResampler;

/// Light-orange colorway for Sunbox:
/// - Warm light-orange faceplate (`#F5C28A`), inspired by the light-orange accents on the hardware
/// - Deep warm charcoal ink (`#16110C`)
/// - Hardware LED vermilion-red accent (`#A82012`)
#[allow(clippy::unreadable_literal)]
pub const SUNBOX_SKIN: Skin = Skin::from_hex(0xF5C28A, 0x16110C, 0xA82012);

pub struct SunboxPlugin {
    params: Arc<SunboxParams>,
    worker: EngineWorker,
    resampler: CubicHermiteResampler,
    last_cc_values: [i32; NUM_CC_PARAMS],
    last_extra_cc: [i32; 5],
    restored_from_daw: bool,
}

impl Default for SunboxPlugin {
    fn default() -> Self {
        let loaded_settings = settings::load();
        let params = Arc::new(SunboxParams::default());
        let worker = EngineWorker::spawn(loaded_settings);
        let last_cc_values = params.snapshot_cc_values();
        let last_extra_cc = params.extra_cc_params().map(|(_, p)| p.value());
        Self {
            params,
            worker,
            resampler: CubicHermiteResampler::new(44_100.0),
            last_cc_values,
            last_extra_cc,
            restored_from_daw: false,
        }
    }
}

impl SunboxPlugin {
    fn shared(&self) -> Arc<Shared> {
        Arc::clone(&self.worker.shared)
    }

    /// Forwards any DAW-automated `IntParam` changes to the PIC17C44 USART via real MIDI CCs
    /// (zero heap allocations in `process()`).
    #[inline]
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    fn sync_host_automation(&mut self) {
        let mut any = false;
        for (i, &cc) in PARAM_CC.iter().enumerate() {
            let v = self.params.cc_slot(i).value().clamp(0, 127);
            if v != self.last_cc_values[i] {
                self.last_cc_values[i] = v;
                self.worker.shared.send_cc_rt(cc, v as u8);
                any = true;
            }
        }
        let extras = self.params.extra_cc_params();
        for (i, &(cc, param)) in extras.iter().enumerate() {
            let v = param.value().clamp(0, 127);
            if v != self.last_extra_cc[i] {
                self.last_extra_cc[i] = v;
                self.worker.shared.send_cc_rt(cc, v as u8);
                any = true;
            }
        }
        if any {
            self.worker.wake_rt();
        }
    }
}

impl Plugin for SunboxPlugin {
    const NAME: &'static str = "Sunbox";
    const VENDOR: &'static str = "Zerosize Audio";
    const URL: &'static str = "https://github.com/zerosize-audio";
    const EMAIL: &'static str = "";
    const VERSION: &'static str = env!("CARGO_PKG_VERSION");

    const AUDIO_IO_LAYOUTS: &'static [AudioIOLayout] = &[AudioIOLayout {
        main_input_channels: None,
        main_output_channels: NonZeroU32::new(2),
        aux_input_ports: &[],
        aux_output_ports: &[],
        names: PortNames::const_default(),
    }];

    const MIDI_INPUT: MidiConfig = MidiConfig::MidiCCs;
    const MIDI_OUTPUT: MidiConfig = MidiConfig::None;
    const SAMPLE_ACCURATE_AUTOMATION: bool = true;

    type SysExMessage = ();
    type BackgroundTask = ();

    fn params(&self) -> Arc<dyn Params> {
        self.params.clone()
    }

    fn editor(&mut self, _async_executor: AsyncExecutor<Self>) -> Option<Box<dyn Editor>> {
        editor::create(self.params.clone(), self.shared())
    }

    fn initialize(
        &mut self,
        _audio_io_layout: &AudioIOLayout,
        buffer_config: &BufferConfig,
        context: &mut impl InitContext<Self>,
    ) -> bool {
        let sr = f64::from(buffer_config.sample_rate);
        self.resampler.set_host_rate(sr);
        self.worker
            .shared
            .analyzer
            .set_sample_rate(buffer_config.sample_rate);
        self.worker
            .shared
            .configure_host_buffer(buffer_config.max_buffer_size, sr);
        context.set_latency_samples(self.resampler.latency_samples());

        // Pre-fill ring buffer briefly if already booted so block 0 has zero underruns.
        if self.worker.shared.status() == crate::engine::EngineStatus::Running {
            let target = self
                .worker
                .shared
                .target_fill_frames
                .load(Ordering::Acquire);
            let deadline = std::time::Instant::now() + std::time::Duration::from_millis(40);
            while self.worker.buffered_frames() < target && std::time::Instant::now() < deadline {
                self.worker.wake_rt();
                std::thread::yield_now();
            }
        }

        // Restore persisted DAW patch state once on project load / initialize.
        if !self.restored_from_daw {
            self.restored_from_daw = true;
            let patch = {
                let mut patch = self
                    .params
                    .persisted_patch
                    .lock()
                    .unwrap_or_else(PoisonError::into_inner);
                patch.upgrade();
                patch.clone()
            };
            let cc_values = self.params.snapshot_cc_values();
            let extra_ccs = self
                .params
                .extra_cc_params()
                .map(|(cc, p)| (cc, p.value()));
            self.last_cc_values = cc_values;
            self.last_extra_cc = extra_ccs.map(|(_, v)| v);
            self.worker
                .shared
                .send(Control::RestorePatch(Box::new(RestorePatchPayload {
                    patch,
                    cc_values,
                    extra_ccs,
                })));
        }
        true
    }

    fn reset(&mut self) {
        self.resampler.reset();
        self.worker.shared.send(Control::Panic);
    }

    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    fn process(
        &mut self,
        buffer: &mut Buffer,
        _aux: &mut AuxiliaryBuffers,
        context: &mut impl ProcessContext<Self>,
    ) -> ProcessStatus {
        self.sync_host_automation();

        let is_offline = context.process_mode() == ProcessMode::Offline;
        let mut next_event = context.next_event();
        let mut had_underrun = false;

        for (sample_idx, mut channel_samples) in buffer.iter_samples().enumerate() {
            while let Some(ev) = next_event {
                if ev.timing() > sample_idx as u32 {
                    break;
                }
                match ev {
                    NoteEvent::NoteOn {
                        channel,
                        note,
                        velocity,
                        ..
                    } => {
                        let vel = (velocity.clamp(0.0, 1.0) * 127.0).round() as u8;
                        self.worker
                            .shared
                            .send_midi_rt([0x90 | (channel & 0x0F), note & 0x7F, vel.max(1)], 3);
                    }
                    NoteEvent::NoteOff {
                        channel,
                        note,
                        velocity,
                        ..
                    } => {
                        let vel = (velocity.clamp(0.0, 1.0) * 127.0).round() as u8;
                        self.worker
                            .shared
                            .send_midi_rt([0x80 | (channel & 0x0F), note & 0x7F, vel], 3);
                    }
                    NoteEvent::MidiCC {
                        channel,
                        cc,
                        value,
                        ..
                    } => {
                        let v = (value.clamp(0.0, 1.0) * 127.0).round() as u8;
                        self.worker
                            .shared
                            .send_midi_rt([0xB0 | (channel & 0x0F), cc & 0x7F, v], 3);
                    }
                    NoteEvent::MidiPitchBend { channel, value, .. } => {
                        let raw = (value.clamp(0.0, 1.0) * 16_383.0).round() as u16;
                        let lo = (raw & 0x7F) as u8;
                        let hi = ((raw >> 7) & 0x7F) as u8;
                        self.worker
                            .shared
                            .send_midi_rt([0xE0 | (channel & 0x0F), lo, hi], 3);
                    }
                    NoteEvent::MidiChannelPressure {
                        channel, pressure, ..
                    } => {
                        let v = (pressure.clamp(0.0, 1.0) * 127.0).round() as u8;
                        self.worker
                            .shared
                            .send_midi_rt([0xD0 | (channel & 0x0F), v, 0], 2);
                    }
                    NoteEvent::MidiProgramChange {
                        channel, program, ..
                    } => {
                        self.worker
                            .shared
                            .send_midi_rt([0xC0 | (channel & 0x0F), program & 0x7F, 0], 2);
                    }
                    _ => {}
                }
                next_event = context.next_event();
            }

            let ((out_l, out_r), underran) = self.resampler.next_frame(|| {
                if let Some(pair) = self.worker.pop_stereo() {
                    return Some(pair);
                }
                if is_offline {
                    for _ in 0..4_000 {
                        self.worker.wake_rt();
                        std::thread::yield_now();
                        if let Some(pair) = self.worker.pop_stereo() {
                            return Some(pair);
                        }
                    }
                }
                None
            });
            if underran {
                had_underrun = true;
            }
            self.worker.shared.analyzer.push(out_l, out_r);

            let mut ch_iter = channel_samples.iter_mut();
            if let Some(l) = ch_iter.next() {
                *l = out_l;
            }
            if let Some(r) = ch_iter.next() {
                *r = out_r;
            }
        }

        if had_underrun {
            self.worker.shared.underruns.fetch_add(1, Ordering::Relaxed);
        }
        // Always wake the silicon worker after consuming a block so the ring refills immediately
        // in parallel with the DAW's audio graph (lock-free, zero-allocation `Thread::unpark`).
        self.worker.wake_rt();

        ProcessStatus::Normal
    }
}

impl ClapPlugin for SunboxPlugin {
    const CLAP_ID: &'static str = "audio.zerosize.sunbox";
    const CLAP_DESCRIPTION: Option<&'static str> =
        Some("Sunbox — 8-voice hybrid analog/wavetable synthesizer emulator");
    const CLAP_MANUAL_URL: Option<&'static str> = None;
    const CLAP_SUPPORT_URL: Option<&'static str> = None;
    const CLAP_FEATURES: &'static [ClapFeature] = &[
        ClapFeature::Instrument,
        ClapFeature::Synthesizer,
        ClapFeature::Stereo,
    ];
}

impl Vst3Plugin for SunboxPlugin {
    const VST3_CLASS_ID: [u8; 16] = *b"ZeroSizeSunbox01";
    const VST3_SUBCATEGORIES: &'static [Vst3SubCategory] = &[
        Vst3SubCategory::Instrument,
        Vst3SubCategory::Synth,
        Vst3SubCategory::Stereo,
    ];
}

nih_export_clap!(SunboxPlugin);
nih_export_vst3!(SunboxPlugin);

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sunbox_skin_passes_wcag_contrast() {
        let c_ink = Skin::contrast(SUNBOX_SKIN.ground, SUNBOX_SKIN.ink);
        let c_ink3 = Skin::contrast(SUNBOX_SKIN.ground, SUNBOX_SKIN.ink_3());
        let c_line = Skin::contrast(SUNBOX_SKIN.ground, SUNBOX_SKIN.line_hi());
        let c_acc = Skin::contrast(SUNBOX_SKIN.ground, SUNBOX_SKIN.accent);

        assert!(c_ink >= 7.0, "ground<->ink contrast {c_ink:.2} < 7.0");
        assert!(c_ink3 >= 4.5, "ground<->ink_3 contrast {c_ink3:.2} < 4.5");
        assert!(c_line >= 3.0, "ground<->line_hi contrast {c_line:.2} < 3.0");
        assert!(c_acc >= 3.0, "ground<->accent contrast {c_acc:.2} < 3.0");
    }
}

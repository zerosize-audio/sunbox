//! Dedicated worker-thread pure-silicon audio engine, lock-free stereo audio ring, and
//! 16,384-frame lock-free `AnalyzerRing` for Sunbox.

use std::iter::repeat;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU8, AtomicU32, AtomicU64, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex, PoisonError};
use std::thread::{self, JoinHandle, Thread};
use std::time::{Duration, Instant};

use crossbeam_queue::ArrayQueue;
use rtrb::{Consumer, Producer, RingBuffer};
use sunbox_core::{FirmwareImage, SingleEdit, SunboxEngine};

use crate::banks::{Id, Place};
use crate::clock::Tick;
use crate::init_patch;
use crate::os_files::{self, PresetBank};
use crate::params::{EXTRA_PARAM_CC, NUM_CC_PARAMS, PARAM_CC, PARAM_DEFAULTS, PersistedPatch};
use crate::patch_model::Arpeggiator;
use crate::resampler::NATIVE_SAMPLE_RATE;
use crate::saturation::SaturationMeters;
use crate::settings::Settings;

/// Power-of-two capacity of the lock-free stereo analyzer ring (`~341 ms` @ 48 kHz).
pub const ANALYZER_RING_LEN: usize = 16_384;
const ANALYZER_RING_MASK: usize = ANALYZER_RING_LEN - 1;

/// Interleaved stereo `f32` audio ring buffer capacity (frames, ~185 ms @ 44.1 kHz).
pub const AUDIO_RING_FRAMES: usize = 8_192;
/// Default target pre-buffered audio lead on the worker thread (frames, ~35 ms @ 44.1 kHz),
/// sized to absorb 512/1024-sample DAW buffers with zero underruns; dynamically increased in
/// `initialize()` for larger host buffer sizes.
pub const TARGET_FILL_FRAMES: usize = 1_536;
/// Worker render chunk size (frames, ~1.45 ms @ 44.1 kHz).
const WORKER_CHUNK_FRAMES: usize = 64;
/// Bounded lock-free control queue capacity (zero heap allocations on the audio thread).
const CONTROL_QUEUE_CAP: usize = 2_048;

/// Lock-free single-producer / multi-reader stereo audio tap fed directly from `process()`.
pub struct AnalyzerRing {
    left: Box<[AtomicU32; ANALYZER_RING_LEN]>,
    right: Box<[AtomicU32; ANALYZER_RING_LEN]>,
    write_pos: AtomicUsize,
    sample_rate_bits: AtomicU32,
}

impl Default for AnalyzerRing {
    fn default() -> Self {
        Self::new(44_100.0)
    }
}

impl AnalyzerRing {
    /// Creates an empty analyzer ring initialized to `sample_rate` Hz.
    #[must_use]
    #[allow(clippy::missing_panics_doc)]
    pub fn new(sample_rate: f32) -> Self {
        let make_buf = || -> Box<[AtomicU32; ANALYZER_RING_LEN]> {
            let v: Vec<AtomicU32> = (0..ANALYZER_RING_LEN).map(|_| AtomicU32::new(0)).collect();
            v.into_boxed_slice()
                .try_into()
                .expect("exact analyzer ring length")
        };
        Self {
            left: make_buf(),
            right: make_buf(),
            write_pos: AtomicUsize::new(0),
            sample_rate_bits: AtomicU32::new(sample_rate.to_bits()),
        }
    }

    pub fn set_sample_rate(&self, sample_rate: f32) {
        self.sample_rate_bits
            .store(sample_rate.max(8_000.0).to_bits(), Ordering::Relaxed);
    }

    #[must_use]
    pub fn sample_rate(&self) -> f32 {
        f32::from_bits(self.sample_rate_bits.load(Ordering::Relaxed)).max(8_000.0)
    }

    /// Pushes one stereo sample frame without locking or allocating (audio thread).
    #[inline]
    pub fn push(&self, l: f32, r: f32) {
        let wp = self.write_pos.load(Ordering::Relaxed);
        let idx = wp & ANALYZER_RING_MASK;
        self.left[idx].store(l.to_bits(), Ordering::Relaxed);
        self.right[idx].store(r.to_bits(), Ordering::Relaxed);
        self.write_pos.store(wp.wrapping_add(1), Ordering::Release);
    }

    /// Copies the latest `out_l.len().min(out_r.len()).min(ANALYZER_RING_LEN)` frames in
    /// chronological order into pre-allocated UI scratch buffers.
    pub fn snapshot_latest(&self, out_l: &mut [f32], out_r: &mut [f32]) {
        let n = out_l.len().min(out_r.len()).min(ANALYZER_RING_LEN);
        let wp = self.write_pos.load(Ordering::Acquire);
        let start = wp.wrapping_sub(n);
        for i in 0..n {
            let idx = start.wrapping_add(i) & ANALYZER_RING_MASK;
            out_l[i] = f32::from_bits(self.left[idx].load(Ordering::Relaxed));
            out_r[i] = f32::from_bits(self.right[idx].load(Ordering::Relaxed));
        }
    }
}

/// Lifecycle state of the emulated Sunbox silicon worker.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum EngineStatus {
    NoFirmware = 0,
    Booting = 1,
    Running = 2,
    Error = 3,
}

impl EngineStatus {
    #[must_use]
    pub const fn from_u8(v: u8) -> Self {
        match v {
            1 => Self::Booting,
            2 => Self::Running,
            3 => Self::Error,
            _ => Self::NoFirmware,
        }
    }

    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::NoFirmware => "NO OS",
            Self::Booting => "BOOTING",
            Self::Running => "RUNNING",
            Self::Error => "ERROR",
        }
    }
}

/// Payload carried by [`Control::RestorePatch`] for DAW project reload or SysEx import.
#[derive(Debug, Clone)]
pub struct RestorePatchPayload {
    pub patch: PersistedPatch,
    pub cc_values: [i32; NUM_CC_PARAMS],
    pub extra_ccs: [(u8, i32); 5],
}

/// Live 256-sample waveform snapshots read directly from the TMS320C25 external Wave Flash
/// so `RCO` and `ROM` views display exact hardware wave data.
#[derive(Debug, Clone)]
pub struct WavePreviewSnapshot {
    pub rco_bank: u8,
    pub rco1_wave: u8,
    pub rco2_wave: u8,
    pub rco1_samples: [f32; 256],
    pub rco2_samples: [f32; 256],
    pub rom_bank: u8,
    pub rom_wave: u8,
    pub rom_samples: [f32; 256],
}

impl Default for WavePreviewSnapshot {
    fn default() -> Self {
        let flash = sunbox_core::cc0_rom::WaveFlash::generate_cc0();
        Self {
            rco_bank: 0,
            rco1_wave: 2,
            rco2_wave: 2,
            rco1_samples: flash.read_wave_samples(0, 2),
            rco2_samples: flash.read_wave_samples(0, 2),
            rom_bank: 0,
            rom_wave: 2,
            rom_samples: flash.read_wave_samples(0, 2),
        }
    }
}

/// Lock-free commands dispatched from the audio callback or UI thread to the silicon worker.
#[derive(Debug, Clone)]
pub enum Control {
    /// Short MIDI channel message `(bytes, len)` forwarded into the PIC17C44 USART RX FIFO.
    Midi([u8; 3], u8),
    /// MIDI clock of the song.
    Clock(Tick),
    /// Set the arpeggiator.
    SetArpeggiator(Arpeggiator),
    /// Raw SysEx message forwarded into the PIC17C44 USART RX FIFO.
    SysEx(Vec<u8>),
    /// Live MIDI CC edit (`cc`, `val`).
    ControlChange { cc: u8, value: u8 },
    /// Change some settings of the current patch, which leaves held notes as they are.
    EditSingle(Box<SingleEdit>),
    /// Program change (`0..=127`).
    ProgramChange(u8),
    /// Select any of the 256 Single presets (`0..=255`, Bank A 0..127 / Bank B 128..255).
    SelectSinglePreset(u8),
    /// Store 64-word Single patch into NVRAM slot `slot` (`0..=255`).
    StoreSinglePreset { slot: u8, words: Box<[u16; 64]> },
    /// Load bank `id` of the library, which holds `presets`, into the NVRAM preset slots. The OS
    /// finds it there again whenever it boots.
    OpenBank { id: Id, presets: Box<PresetBank> },
    /// Switch Single vs 8-Part Multi mode and load Multi preset (`0..=127`) through OS `0x49AE`.
    SetMultiMode {
        enabled: bool,
        multi_idx: u8,
        multi_words: Box<[u16; 34]>,
    },
    /// Hot-load decoded `.wav` Q15 pages into the live TMS320C25 external Wave Flash.
    LoadCustomWavePages {
        bank: u8,
        start_wave: u8,
        pages: Vec<[i16; 256]>,
    },
    /// Request updated 256-sample WaveFlash previews for `RCO` and `ROM` tabs.
    RequestWavePreview {
        rco_bank: u8,
        rco1_wave: u8,
        rco2_wave: u8,
        rom_bank: u8,
        rom_wave: u8,
    },
    /// Export the live 1 MB 8-bank Wave Flash to a `.bin` file.
    ExportWaveRom(PathBuf),
    /// Reset patch to factory `Init Single` via firmware Program Change / CC sync.
    InitPatch,
    /// All Notes Off (`CC 123`).
    Panic,
    /// Audition chord note-on / note-off toggle.
    Audition(bool),
    /// Restore full persisted patch state (DAW project load or SysEx import).
    RestorePatch(Box<RestorePatchPayload>),
    /// Apply machine settings (tuning, MIDI channel, fast modulation).
    ApplySettings(Box<Settings>),
    /// Hot-reload user OS firmware from disk (or `None` to re-resolve).
    ReloadFirmware(Option<PathBuf>),
    /// Hot-reload external RCO Wave ROM (`None` restores CC0 1.0 default).
    ReloadWaveRom(Option<PathBuf>),
    /// Cleanly terminate the background worker thread.
    Shutdown,
}

/// Shared telemetry & control bridge between `SunboxPlugin`, `Editor`, and `EngineWorker`.
pub struct Shared {
    pub controls: ArrayQueue<Control>,
    /// Commands for a later frame of the rendered audio, in order ([`EngineWorker::send_timed`]).
    timed: ArrayQueue<(u64, Control)>,
    worker_thread: Mutex<Option<Thread>>,
    pub target_fill_frames: AtomicUsize,

    pub status: AtomicU8,
    pub active_voices: AtomicU32,
    pub realtime_x_milli: AtomicU32,
    pub underruns: AtomicU64,
    pub midi_rx_count: AtomicU64,
    pub sysex_tx_count: AtomicU64,
    pub program_index: AtomicU8,
    pub wave_rom_custom: AtomicBool,

    pub analyzer: AnalyzerRing,
    pub saturation: SaturationMeters,
    pub lcd_lines: Mutex<[String; 2]>,
    pub os_description: Mutex<String>,
    pub os_path: Mutex<Option<PathBuf>>,
    pub last_error: Mutex<Option<String>>,
    pub patch_name: Mutex<String>,
    pub patch_words: Mutex<[u16; 64]>,
    pub reference_words: Mutex<[u16; 64]>,
    pub loaded_preset_words: Mutex<[u16; 64]>,
    pub preset_revision: AtomicU64,
    /// The bank of the library in NVRAM, or the one to put there when the OS boots.
    pub open_bank: Mutex<Option<Id>>,
    /// Where the library of banks is.
    pub place: Place,
    pub multi_presets: Mutex<Vec<[u16; 34]>>,
    pub wave_preview: Mutex<WavePreviewSnapshot>,
    pub wave_rom_notice: Mutex<Option<(String, bool)>>,
    pub stored_cc: Mutex<[i32; NUM_CC_PARAMS]>,
    pub stored_extra_cc: Mutex<[i32; 5]>,
    pub settings: Mutex<Settings>,
}

impl Shared {
    #[must_use]
    pub fn new(settings: Settings, place: Place) -> Self {
        Self {
            controls: ArrayQueue::new(CONTROL_QUEUE_CAP),
            timed: ArrayQueue::new(CONTROL_QUEUE_CAP),
            worker_thread: Mutex::new(None),
            target_fill_frames: AtomicUsize::new(TARGET_FILL_FRAMES),
            status: AtomicU8::new(EngineStatus::NoFirmware as u8),
            active_voices: AtomicU32::new(0),
            realtime_x_milli: AtomicU32::new(0),
            underruns: AtomicU64::new(0),
            midi_rx_count: AtomicU64::new(0),
            sysex_tx_count: AtomicU64::new(0),
            program_index: AtomicU8::new(0),
            wave_rom_custom: AtomicBool::new(settings.wave_rom_path.is_some()),
            analyzer: AnalyzerRing::new(44_100.0),
            saturation: SaturationMeters::default(),
            lcd_lines: Mutex::new([
                "Synth OS v2.02          ".to_owned(),
                "Load SUNOS_202.MID      ".to_owned(),
            ]),
            os_description: Mutex::new("No OS loaded".to_owned()),
            os_path: Mutex::new(settings.firmware_path.clone()),
            last_error: Mutex::new(None),
            patch_name: Mutex::new("Init Single".to_owned()),
            patch_words: Mutex::new(init_patch::single()),
            reference_words: Mutex::new(init_patch::single()),
            loaded_preset_words: Mutex::new(init_patch::single()),
            preset_revision: AtomicU64::new(0),
            open_bank: Mutex::new(None),
            place,
            multi_presets: Mutex::new(vec![init_patch::multi(); os_files::NUM_MULTIS]),
            wave_preview: Mutex::new(WavePreviewSnapshot::default()),
            wave_rom_notice: Mutex::new(None),
            stored_cc: Mutex::new(PARAM_DEFAULTS),
            stored_extra_cc: Mutex::new([0; 5]),
            settings: Mutex::new(settings),
        }
    }

    /// Enqueues a control message from the UI or non-RT path and wakes the worker thread.
    pub fn send(&self, msg: Control) {
        let _ = self.controls.push(msg);
        self.wake();
    }

    /// Enqueues a CC edit without locking or allocating (safe from audio `process()`).
    #[inline]
    pub fn send_cc_rt(&self, cc: u8, value: u8) {
        let _ = self.controls.push(Control::ControlChange { cc, value });
    }

    /// Configures the target pre-buffered audio lead in native 44.1 kHz frames based on the
    /// DAW host's maximum buffer size and sample rate so host callbacks never starve the ring.
    pub fn configure_host_buffer(&self, max_host_buffer_size: u32, host_sample_rate: f64) {
        let ratio = NATIVE_SAMPLE_RATE / host_sample_rate.max(8_000.0);
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        let host_block_native = (f64::from(max_host_buffer_size) * ratio).ceil() as usize;
        // Keep at least one full host block + 512 frames of safety headroom (min 1536 frames).
        let target = (host_block_native + 512).clamp(TARGET_FILL_FRAMES, AUDIO_RING_FRAMES - 256);
        self.target_fill_frames.store(target, Ordering::Release);
        self.wake();
    }

    /// Wakes the worker thread (sticky permit via `Thread::unpark`, never lost).
    pub fn wake(&self) {
        if let Ok(guard) = self.worker_thread.try_lock()
            && let Some(t) = guard.as_ref()
        {
            t.unpark();
        }
    }

    #[must_use]
    pub fn status(&self) -> EngineStatus {
        EngineStatus::from_u8(self.status.load(Ordering::Relaxed))
    }

    #[must_use]
    pub fn realtime_x(&self) -> f32 {
        #[allow(clippy::cast_precision_loss)]
        {
            self.realtime_x_milli.load(Ordering::Relaxed) as f32 / 1000.0
        }
    }
}

/// Owns the background silicon worker thread and the consumer half of the audio ring buffer.
pub struct EngineWorker {
    pub shared: Arc<Shared>,
    pub consumer: Consumer<[f32; 2]>,
    /// Frames taken from `consumer` so far.
    played: u64,
    worker_thread: Thread,
    shutdown: Arc<AtomicBool>,
    join: Option<JoinHandle<()>>,
}

impl EngineWorker {
    /// Spawns the dedicated background silicon emulation thread and kicks off initial BYO OS
    /// discovery if a user-supplied synth OS image is already configured.
    #[must_use]
    #[allow(clippy::missing_panics_doc)]
    pub fn spawn(settings: Settings, place: Place) -> Self {
        let shared = Arc::new(Shared::new(settings.clone(), place));
        let (producer, consumer) = RingBuffer::<[f32; 2]>::new(AUDIO_RING_FRAMES);
        let shutdown = Arc::new(AtomicBool::new(false));

        let worker_shared = Arc::clone(&shared);
        let worker_shutdown = Arc::clone(&shutdown);
        let join = thread::Builder::new()
            .name("sunbox-silicon".to_owned())
            .spawn(move || {
                worker_loop(&worker_shared, producer, &worker_shutdown, settings);
            })
            .expect("spawn sunbox-silicon worker thread");
        let worker_thread = join.thread().clone();
        *shared
            .worker_thread
            .lock()
            .unwrap_or_else(PoisonError::into_inner) = Some(worker_thread.clone());

        Self {
            shared,
            consumer,
            played: 0,
            worker_thread,
            shutdown,
            join: Some(join),
        }
    }

    /// Lock-free, allocation-free, race-free worker wakeup safe to call every audio `process()`.
    #[inline]
    pub fn wake_rt(&self) {
        self.worker_thread.unpark();
    }

    /// Number of native stereo frames currently buffered and ready to pop.
    #[inline]
    #[must_use]
    pub fn buffered_frames(&self) -> usize {
        self.consumer.slots()
    }

    /// Pops one atomic native `44,100 Hz` stereo frame from the lock-free audio ring (audio thread).
    #[inline]
    pub fn pop_stereo(&mut self) -> Option<(f32, f32)> {
        let [l, r] = self.consumer.pop().ok()?;
        self.played += 1;
        Some((l, r))
    }

    /// Frames from [`Self::send_timed`] until the command can be heard. The worker never renders
    /// further ahead than this.
    #[must_use]
    pub fn lead_frames(&self) -> usize {
        self.shared.target_fill_frames.load(Ordering::Relaxed) + WORKER_CHUNK_FRAMES
    }

    /// Enqueues a command that takes effect [`Self::lead_frames`] after the frame popped last, no
    /// matter when the worker thread gets to it. Neither locks nor allocates (audio thread).
    pub fn send_timed(&self, command: Control) {
        let frame = self.played + self.lead_frames() as u64;
        let _ = self.shared.timed.push((frame, command));
    }
}

impl Drop for EngineWorker {
    fn drop(&mut self) {
        self.shutdown.store(true, Ordering::Release);
        let _ = self.shared.controls.push(Control::Shutdown);
        self.worker_thread.unpark();
        if let Some(handle) = self.join.take() {
            let _ = handle.join();
        }
    }
}

#[allow(clippy::too_many_lines)]
fn worker_loop(
    shared: &Arc<Shared>,
    mut producer: Producer<[f32; 2]>,
    shutdown: &AtomicBool,
    mut settings: Settings,
) {
    let mut engine = SunboxEngine::new(NATIVE_SAMPLE_RATE);
    engine.set_master_tuning_hz(f64::from(settings.tuning_hz));
    engine.set_fast_modulation(settings.fast_modulation);

    // Optional external Wave ROM (defaults to CC0 1.0 generated in SunboxEngine::new).
    if let Some(ref rom_path) = settings.wave_rom_path {
        if let Ok(bytes) = std::fs::read(rom_path)
            && engine.load_wave_rom_bytes(&bytes).is_ok()
        {
            shared.wave_rom_custom.store(true, Ordering::Relaxed);
        } else {
            shared.wave_rom_custom.store(false, Ordering::Relaxed);
        }
    }

    shared.place.adopt_old_bank();

    // Attempt initial BYO OS boot if an OS path is already available.
    if let Some(fw_path) = os_files::resolve_firmware_path(&settings) {
        boot_firmware_from_path(&mut engine, shared, &fw_path);
    } else {
        shared
            .status
            .store(EngineStatus::NoFirmware as u8, Ordering::Release);
    }

    let mut left = [0.0f32; WORKER_CHUNK_FRAMES];
    let mut right = [0.0f32; WORKER_CHUNK_FRAMES];
    let mut audition_active = false;
    let mut loaded_cc = LoadedCcs::default();
    let mut telemetry_counter = 0u32;
    let mut rt_acc_wall = 0.0f64;
    let mut rt_acc_audio = 0.0f64;

    let mut rendered = 0u64;
    let mut upcoming = None;

    while !shutdown.load(Ordering::Acquire) {
        // 1. Drain all queued control messages, and those that are due by the middle of the chunk.
        let due = rendered + WORKER_CHUNK_FRAMES as u64 / 2;
        while let Some(cmd) = shared
            .controls
            .pop()
            .or_else(|| next_timed(shared, &mut upcoming, due))
        {
            match cmd {
                Control::Shutdown => return,
                Control::Midi(bytes, len) => {
                    let n = usize::from(len).min(3);
                    if n > 0 {
                        let status = bytes[0];
                        // Channel voice message filtering & remapping to Sunbox RxCh 0 (Ch 1).
                        if (0x80..0xF0).contains(&status) {
                            let ch_1based = (status & 0x0F) + 1;
                            if settings.midi_channel == 0 || settings.midi_channel == ch_1based {
                                let remapped = [status & 0xF0, bytes[1], bytes[2]];
                                match remapped[0] {
                                    0xB0 => loaded_cc.forget(bytes[1]),
                                    0xC0 => {
                                        loaded_cc = LoadedCcs::default();
                                        engine.restore_preset0();
                                    }
                                    _ => {}
                                }
                                engine.send_midi(&remapped[..n]);
                                shared.midi_rx_count.fetch_add(1, Ordering::Relaxed);
                            }
                        } else {
                            engine.send_midi(&bytes[..n]);
                            shared.midi_rx_count.fetch_add(1, Ordering::Relaxed);
                        }
                    }
                }
                Control::Clock(tick) => engine.midi_clock(tick.index, tick.starts),
                Control::SetArpeggiator(arpeggiator) => engine.set_arpeggiator(arpeggiator.into()),
                Control::SysEx(msg) => {
                    if !msg.is_empty() {
                        engine.send_midi(&msg);
                        shared.sysex_tx_count.fetch_add(1, Ordering::Relaxed);
                    }
                }
                Control::ControlChange { cc, value } => {
                    if loaded_cc.is_echo(cc, value) {
                        continue;
                    }
                    engine.control_change(0, cc, value);
                    shared.midi_rx_count.fetch_add(1, Ordering::Relaxed);
                }
                Control::EditSingle(edit) => {
                    if engine.is_booted() {
                        if engine.edit_single(&edit) {
                            loaded_cc.track_waves(&edit);
                        } else {
                            loaded_cc.track(edit.words());
                            engine.send_sysex_single_patch_live(0, edit.words());
                            shared.sysex_tx_count.fetch_add(1, Ordering::Relaxed);
                        }
                        *shared
                            .patch_words
                            .lock()
                            .unwrap_or_else(PoisonError::into_inner) = *edit.words();
                    }
                }
                Control::ProgramChange(prog) => {
                    let p = prog & 0x7F;
                    loaded_cc.track(&select_single_preset(&mut engine, shared, p));
                }
                Control::SelectSinglePreset(slot) => {
                    loaded_cc.track(&select_single_preset(&mut engine, shared, slot));
                }
                Control::OpenBank { id, presets } => {
                    *shared
                        .open_bank
                        .lock()
                        .unwrap_or_else(PoisonError::into_inner) = Some(id);
                    // Without an OS there is no NVRAM yet; booting loads the bank.
                    if engine.is_booted() {
                        load_preset_bank(&mut engine, shared, &presets);
                    }
                }
                Control::StoreSinglePreset { slot, words } => {
                    loaded_cc.track(&words);
                    engine.store_single_preset_words(slot, &words);
                    shared.program_index.store(slot, Ordering::Relaxed);
                    *shared
                        .reference_words
                        .lock()
                        .unwrap_or_else(PoisonError::into_inner) = *words;
                    let (ref_cc, ref_extra) = extract_ccs_from_words(&words);
                    *shared
                        .stored_cc
                        .lock()
                        .unwrap_or_else(PoisonError::into_inner) = ref_cc;
                    *shared
                        .stored_extra_cc
                        .lock()
                        .unwrap_or_else(PoisonError::into_inner) = ref_extra;
                    if engine.is_booted() {
                        engine.send_sysex_single_patch_live(0, &words);
                        shared.sysex_tx_count.fetch_add(1, Ordering::Relaxed);
                    }
                }
                Control::SetMultiMode {
                    enabled,
                    multi_idx,
                    multi_words,
                } => {
                    remember_multi(shared, multi_idx, &multi_words);
                    if engine.is_booted() {
                        engine.apply_multi_mode(0, enabled, multi_idx, &multi_words);
                        shared.midi_rx_count.fetch_add(1, Ordering::Relaxed);
                    }
                }
                Control::LoadCustomWavePages {
                    bank,
                    start_wave,
                    pages,
                } => {
                    for (i, page) in pages.iter().enumerate() {
                        let slot = usize::from(start_wave) + i;
                        if slot >= sunbox_core::cc0_rom::WAVES_PER_BANK {
                            break;
                        }
                        #[allow(clippy::cast_possible_truncation)]
                        engine.write_wave_page(bank, slot as u8, page);
                    }
                    shared.wave_rom_custom.store(true, Ordering::Relaxed);
                    refresh_wave_preview(&engine, shared, None);
                }
                Control::RequestWavePreview {
                    rco_bank,
                    rco1_wave,
                    rco2_wave,
                    rom_bank,
                    rom_wave,
                } => {
                    refresh_wave_preview(
                        &engine,
                        shared,
                        Some((rco_bank, rco1_wave, rco2_wave, rom_bank, rom_wave)),
                    );
                }
                Control::ExportWaveRom(dest) => {
                    let bytes = engine.export_wave_rom_bytes();
                    let res = std::fs::write(&dest, bytes);
                    let notice = match res {
                        Ok(()) => (
                            format!(
                                "EXPORTED 1 MB WAVE ROM TO {}",
                                crate::settings::shown_path(&dest)
                            ),
                            false,
                        ),
                        Err(e) => (format!("WAVE ROM EXPORT FAILED: {e}"), true),
                    };
                    *shared
                        .wave_rom_notice
                        .lock()
                        .unwrap_or_else(PoisonError::into_inner) = Some(notice);
                }
                Control::InitPatch => {
                    let init_w = init_patch::single();
                    loaded_cc.track(&init_w);
                    if engine.is_booted() {
                        engine.send_sysex_single_patch_live(0, &init_w);
                        shared.sysex_tx_count.fetch_add(1, Ordering::Relaxed);
                    }
                    shared.program_index.store(0, Ordering::Relaxed);
                    *shared
                        .stored_cc
                        .lock()
                        .unwrap_or_else(PoisonError::into_inner) = PARAM_DEFAULTS;
                    *shared
                        .stored_extra_cc
                        .lock()
                        .unwrap_or_else(PoisonError::into_inner) = [0; 5];
                    *shared
                        .reference_words
                        .lock()
                        .unwrap_or_else(PoisonError::into_inner) = init_w;
                    *shared
                        .patch_name
                        .lock()
                        .unwrap_or_else(PoisonError::into_inner) = String::from("Init Single");
                }
                Control::Panic => {
                    engine.control_change(0, 123, 0);
                    audition_active = false;
                }
                Control::Audition(on) => {
                    if on && !audition_active {
                        for &note in &[48u8, 55, 60, 64] {
                            engine.note_on(0, note, 108);
                        }
                        audition_active = true;
                    } else if !on && audition_active {
                        for &note in &[48u8, 55, 60, 64] {
                            engine.note_off(0, note, 0);
                        }
                        audition_active = false;
                    }
                }
                Control::RestorePatch(boxed) => {
                    let RestorePatchPayload {
                        patch,
                        cc_values,
                        extra_ccs,
                    } = *boxed;
                    if let Some(id) = patch.bank {
                        restore_bank(&mut engine, shared, id);
                    }
                    if engine.is_booted() {
                        let words = apply_persisted_patch(
                            &mut engine,
                            shared,
                            &patch,
                            &cc_values,
                            &extra_ccs,
                        );
                        loaded_cc.track(&words);
                    }
                }
                Control::ApplySettings(new_settings) => {
                    settings = *new_settings;
                    engine.set_master_tuning_hz(f64::from(settings.tuning_hz));
                    engine.set_fast_modulation(settings.fast_modulation);
                    *shared
                        .settings
                        .lock()
                        .unwrap_or_else(PoisonError::into_inner) = settings.clone();
                }
                Control::ReloadFirmware(path_opt) => {
                    if let Some(p) = path_opt {
                        settings.firmware_path = Some(p.clone());
                        loaded_cc = LoadedCcs::default();
                        boot_firmware_from_path(&mut engine, shared, &p);
                    } else if let Some(p) = os_files::resolve_firmware_path(&settings) {
                        loaded_cc = LoadedCcs::default();
                        boot_firmware_from_path(&mut engine, shared, &p);
                    } else {
                        shared
                            .status
                            .store(EngineStatus::NoFirmware as u8, Ordering::Release);
                    }
                }
                Control::ReloadWaveRom(path_opt) => {
                    if let Some(p) = path_opt {
                        match std::fs::read(&p)
                            .map_err(|e| e.to_string())
                            .and_then(|b| engine.load_wave_rom_bytes(&b))
                        {
                            Ok(()) => {
                                settings.wave_rom_path = Some(p);
                                shared.wave_rom_custom.store(true, Ordering::Relaxed);
                                refresh_wave_preview(&engine, shared, None);
                                *shared
                                    .last_error
                                    .lock()
                                    .unwrap_or_else(PoisonError::into_inner) = None;
                            }
                            Err(e) => {
                                *shared
                                    .last_error
                                    .lock()
                                    .unwrap_or_else(PoisonError::into_inner) = Some(e);
                            }
                        }
                    } else {
                        engine.reset_cc0_wave_rom();
                        settings.wave_rom_path = None;
                        shared.wave_rom_custom.store(false, Ordering::Relaxed);
                        refresh_wave_preview(&engine, shared, None);
                    }
                }
            }
        }

        // 2. Render audio while ring fill is below target lead (atomic stereo-chunk publish).
        let target_fill = shared.target_fill_frames.load(Ordering::Acquire);
        let free_slots = producer.slots();
        let buffered_frames = AUDIO_RING_FRAMES.saturating_sub(free_slots);
        if buffered_frames < target_fill && free_slots >= WORKER_CHUNK_FRAMES {
            let t0 = Instant::now();
            engine.render_stereo(&mut left, &mut right);
            let elapsed = t0.elapsed().as_secs_f64();

            if let Ok(mut chunk) = producer.write_chunk_uninit(WORKER_CHUNK_FRAMES) {
                let (first, second) = chunk.as_mut_slices();
                let n1 = first.len();
                for (i, slot) in first.iter_mut().enumerate() {
                    slot.write([left[i], right[i]]);
                }
                for (j, slot) in second.iter_mut().enumerate() {
                    let i = n1 + j;
                    slot.write([left[i], right[i]]);
                }
                // SAFETY: Every slot across both slices (`n1 + second.len() == WORKER_CHUNK_FRAMES`)
                // was initialized above.
                unsafe {
                    chunk.commit_all();
                }
                rendered += WORKER_CHUNK_FRAMES as u64;
            }

            if engine.is_booted() {
                rt_acc_wall += elapsed;
                #[allow(clippy::cast_precision_loss)]
                {
                    rt_acc_audio += WORKER_CHUNK_FRAMES as f64 / NATIVE_SAMPLE_RATE;
                }
            }

            telemetry_counter = telemetry_counter.wrapping_add(1);
            if telemetry_counter.is_multiple_of(16) {
                #[allow(clippy::cast_possible_truncation)]
                shared
                    .active_voices
                    .store(engine.active_voices() as u32, Ordering::Relaxed);
                if rt_acc_wall > 1e-6 && rt_acc_audio > 0.05 {
                    let x_rt = (rt_acc_audio / rt_acc_wall).clamp(0.0, 999.0);
                    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
                    shared
                        .realtime_x_milli
                        .store((x_rt * 1000.0).round() as u32, Ordering::Relaxed);
                    rt_acc_wall = 0.0;
                    rt_acc_audio = 0.0;
                }
            }
            if telemetry_counter.is_multiple_of(64) && engine.is_booted() {
                *shared
                    .lcd_lines
                    .lock()
                    .unwrap_or_else(PoisonError::into_inner) = engine.bus.lcd.lines();
                *shared
                    .patch_words
                    .lock()
                    .unwrap_or_else(PoisonError::into_inner) = engine.edit_buffer_words();
                *shared
                    .patch_name
                    .lock()
                    .unwrap_or_else(PoisonError::into_inner) = engine.edit_patch_name();
            }
        } else {
            // Park until audio thread consumes (`wake_rt()`) or UI sends a command (`wake()`).
            // `std::thread::park_timeout` uses a sticky permit, so wakeups are never lost.
            thread::park_timeout(Duration::from_millis(2));
        }
    }
}

/// Takes the next timed command, if it is for frame `due` or before.
fn next_timed(shared: &Shared, upcoming: &mut Option<(u64, Control)>, due: u64) -> Option<Control> {
    if upcoming.is_none() {
        *upcoming = shared.timed.pop();
    }
    let (_, command) = upcoming.take_if(|(frame, _)| *frame <= due)?;
    Some(command)
}

/// CC values of the most recently loaded patch, indexed by CC number.
///
/// After a load the host parameters follow the new patch and come back as CCs. Those carry only
/// 7 bits, so forwarding them would degrade the patch that the firmware just loaded.
struct LoadedCcs([Option<u8>; 128]);

impl Default for LoadedCcs {
    fn default() -> Self {
        Self([None; 128])
    }
}

impl LoadedCcs {
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    fn track(&mut self, words: &[u16; 64]) {
        let (cc, extra) = extract_ccs_from_words(words);
        let primary = PARAM_CC.into_iter().zip(cc);
        for (num, value) in primary.chain(EXTRA_PARAM_CC.into_iter().zip(extra)) {
            // Master volume (7) and external input level (13) are not part of a patch.
            if num != 7 && num != 13 {
                self.0[usize::from(num)] = Some(value.clamp(0, 127) as u8);
            }
        }
    }

    /// Remembers the RCO waves of an edit: their CCs follow it, and end at wave 127.
    fn track_waves(&mut self, edit: &SingleEdit) {
        for (cc, word) in [(102, 0x27), (103, 0x28)] {
            if edit.changed(word) & 0x00FF != 0 {
                let [wave, _] = edit.words()[word].to_le_bytes();
                self.0[cc] = Some(wave.min(127));
            }
        }
    }

    /// Returns whether `value` only repeats what is already loaded, and remembers it otherwise.
    fn is_echo(&mut self, cc: u8, value: u8) -> bool {
        self.0[usize::from(cc & 0x7F)]
            .as_mut()
            .is_some_and(|known| std::mem::replace(known, value) == value)
    }

    /// Stops tracking `cc` after an external controller moved it.
    fn forget(&mut self, cc: u8) {
        self.0[usize::from(cc & 0x7F)] = None;
    }
}

/// Opens the bank a project was saved with, if it is another one and still in the library.
fn restore_bank(engine: &mut SunboxEngine, shared: &Shared, id: Id) {
    let mut open = shared
        .open_bank
        .lock()
        .unwrap_or_else(PoisonError::into_inner);
    if *open == Some(id) {
        return;
    }
    if !engine.is_booted() {
        *open = Some(id);
    } else if let Some(bank) = shared.place.load().banks.iter().find(|b| b.id == id) {
        *open = Some(id);
        load_preset_bank(engine, shared, &bank.presets);
    }
}

/// Fills the emulated NVRAM slots with `bank`; slots it does not have get initial presets.
fn load_preset_bank(engine: &mut SunboxEngine, shared: &Shared, bank: &PresetBank) {
    let singles = bank.singles.iter().copied();
    for (slot, words) in (0u8..=255).zip(singles.chain(repeat(init_patch::single()))) {
        engine.store_single_preset_words(slot, &words);
    }
    let multis = bank.multis.iter().copied();
    for (slot, words) in (0u8..128).zip(multis.chain(repeat(init_patch::multi()))) {
        engine.store_multi_preset_words(slot, &words);
    }
    refresh_multi_directory(engine, shared);
}

fn refresh_multi_directory(engine: &SunboxEngine, shared: &Shared) {
    *shared
        .multi_presets
        .lock()
        .unwrap_or_else(PoisonError::into_inner) =
        (0u8..128).map(|m| engine.multi_preset_words(m)).collect();
}

fn boot_firmware_from_path(engine: &mut SunboxEngine, shared: &Arc<Shared>, path: &PathBuf) {
    shared
        .status
        .store(EngineStatus::Booting as u8, Ordering::Release);
    *shared
        .os_path
        .lock()
        .unwrap_or_else(PoisonError::into_inner) = Some(path.clone());

    let image = match FirmwareImage::from_file(path) {
        Ok(img) => img,
        Err(e) => {
            *shared
                .last_error
                .lock()
                .unwrap_or_else(PoisonError::into_inner) = Some(e.to_string());
            shared
                .status
                .store(EngineStatus::Error as u8, Ordering::Release);
            return;
        }
    };

    let desc = image.description.clone();
    match engine.load_firmware(&image) {
        Ok(report) => {
            init_patch::remember(&image);
            *shared
                .os_description
                .lock()
                .unwrap_or_else(PoisonError::into_inner) = desc;
            *shared
                .lcd_lines
                .lock()
                .unwrap_or_else(PoisonError::into_inner) = report.lcd_lines;
            *shared
                .last_error
                .lock()
                .unwrap_or_else(PoisonError::into_inner) = None;
            *shared
                .patch_words
                .lock()
                .unwrap_or_else(PoisonError::into_inner) = engine.edit_buffer_words();
            *shared
                .reference_words
                .lock()
                .unwrap_or_else(PoisonError::into_inner) = engine.edit_buffer_words();
            *shared
                .patch_name
                .lock()
                .unwrap_or_else(PoisonError::into_inner) = engine.edit_patch_name();
            {
                let library = shared.place.load();
                let mut open = shared
                    .open_bank
                    .lock()
                    .unwrap_or_else(PoisonError::into_inner);
                if let Some(bank) = library.bank_or_first(*open) {
                    *open = Some(bank.id);
                    load_preset_bank(engine, shared, &bank.presets);
                } else {
                    refresh_multi_directory(engine, shared);
                }
            }
            refresh_wave_preview(engine, shared, None);
            shared
                .status
                .store(EngineStatus::Running as u8, Ordering::Release);
        }
        Err(e) => {
            *shared
                .last_error
                .lock()
                .unwrap_or_else(PoisonError::into_inner) = Some(e);
            shared
                .status
                .store(EngineStatus::Error as u8, Ordering::Release);
        }
    }
}

/// Extracts the 36 primary CCs and 5 extra CCs from a 64-word Single Patch buffer so
/// `stored_cc` and `stored_extra_cc` always match loaded preset reference values.
#[must_use]
#[allow(clippy::cast_possible_truncation)]
pub fn extract_ccs_from_words(words: &[u16; 64]) -> ([i32; NUM_CC_PARAMS], [i32; 5]) {
    let mut cc = PARAM_DEFAULTS;
    let lo7 = |idx: usize| -> i32 { i32::from((words[idx] & 0xFF) >> 1) };
    cc[0] = lo7(0x13); // Cutoff
    cc[1] = lo7(0x19); // Resonance
    cc[2] = lo7(0x25); // Morph
    cc[3] = lo7(0x18); // Filter Env 1 Amt
    cc[4] = lo7(0x0B); // Env 1 Attack
    cc[5] = lo7(0x0C); // Env 1 Decay
    cc[6] = lo7(0x12); // Env 2 Release
    cc[8] = lo7(0x06); // VCO 1 Level
    cc[9] = lo7(0x07); // VCO 2 Level
    cc[10] = lo7(0x09); // RCO 1 Level
    cc[11] = lo7(0x0A); // RCO 2 Level
    cc[12] = lo7(0x08); // Noise Level
    cc[14] = lo7(0x04); // VCO 1 PW
    cc[15] = lo7(0x05); // VCO 2 PW
    cc[16] = (i32::from((words[0x26] >> 8) & 0x0F) << 3).min(127); // VCO 2 Tune
    cc[17] = lo7(0x26); // VCO 2 Detune
    cc[18] = i32::from((words[0x25] >> 8) & 0x7F); // Glide Intensity
    cc[19] = i32::from((words[0x27] & 0xFF).min(127)); // RCO 1 Wave (CC 102 subset)
    cc[20] = i32::from((words[0x28] & 0xFF).min(127)); // RCO 2 Wave (CC 103 subset)
    cc[21] = lo7(0x14); // Pole 1
    cc[22] = lo7(0x15); // Pole 2
    cc[23] = lo7(0x16); // Pole 3
    cc[24] = lo7(0x17); // Pole 4
    cc[25] = lo7(0x1E); // Keytrack
    cc[26] = lo7(0x0D); // Env 1 Sustain
    cc[27] = lo7(0x0E); // Env 1 Release
    cc[28] = lo7(0x0F); // Env 2 Attack
    cc[29] = lo7(0x10); // Env 2 Decay
    cc[30] = lo7(0x11); // Env 2 Sustain
    cc[31] = lo7(0x1A); // VCA Env 2 Amt
    // LFO 1/2 speed (words 0x2B..0x2C) inverted from `0x51C5..0x51D2` firmware law
    let speed_to_cc = |raw: u16, fast: bool| -> i32 {
        if !fast {
            return i32::from(raw.saturating_sub(1).min(127));
        }
        let target = u32::from(raw);
        (0..=127u8)
            .min_by_key(|&v| {
                let v = u32::from(v);
                (((v >> 3) + 1) * (v * 2)).max(1).abs_diff(target)
            })
            .map_or(0, i32::from)
    };
    let lfo1_fast = (words[0x29] & 0x0010) == 0;
    let lfo2_fast = (words[0x29] & 0x1000) == 0;
    cc[32] = speed_to_cc(words[0x2B], lfo1_fast);
    cc[34] = speed_to_cc(words[0x2C], lfo2_fast);
    // LFO 1/2 depth is inverted in word 0x2A
    let d1 = (!((words[0x2A] & 0xFF) as u8)) >> 1;
    let d2 = (!((words[0x2A] >> 8) as u8)) >> 1;
    cc[33] = i32::from(d1);
    cc[35] = i32::from(d2);

    let extra = [lo7(0x1B), lo7(0x1C), lo7(0x1D), lo7(0x1F), 0];
    (cc, extra)
}

fn remember_multi(shared: &Shared, slot: u8, words: &[u16; 34]) {
    shared
        .multi_presets
        .lock()
        .unwrap_or_else(PoisonError::into_inner)[usize::from(slot & 0x7F)] = *words;
}

fn select_single_preset(engine: &mut SunboxEngine, shared: &Arc<Shared>, slot: u8) -> [u16; 64] {
    let words = engine.preset_words(slot);
    if engine.is_booted() {
        engine.select_single_preset_live(0, slot);
        shared.midi_rx_count.fetch_add(1, Ordering::Relaxed);
    }
    shared.program_index.store(slot, Ordering::Relaxed);
    let (ref_cc, ref_extra) = extract_ccs_from_words(&words);
    *shared
        .stored_cc
        .lock()
        .unwrap_or_else(PoisonError::into_inner) = ref_cc;
    *shared
        .stored_extra_cc
        .lock()
        .unwrap_or_else(PoisonError::into_inner) = ref_extra;
    *shared
        .reference_words
        .lock()
        .unwrap_or_else(PoisonError::into_inner) = words;
    *shared
        .loaded_preset_words
        .lock()
        .unwrap_or_else(PoisonError::into_inner) = words;
    *shared
        .patch_words
        .lock()
        .unwrap_or_else(PoisonError::into_inner) = words;
    let nm = crate::patch_model::decode_ascii_name(&words[0x3A..0x40]);
    *shared
        .patch_name
        .lock()
        .unwrap_or_else(PoisonError::into_inner) = if nm.is_empty() {
        "Init Single".to_owned()
    } else {
        nm
    };
    shared.preset_revision.fetch_add(1, Ordering::Release);
    words
}

fn refresh_wave_preview(
    engine: &SunboxEngine,
    shared: &Arc<Shared>,
    req: Option<(u8, u8, u8, u8, u8)>,
) {
    let mut guard = shared
        .wave_preview
        .lock()
        .unwrap_or_else(PoisonError::into_inner);
    if let Some((rco_bank, rco1_wave, rco2_wave, rom_bank, rom_wave)) = req {
        guard.rco_bank = rco_bank & 7;
        guard.rco1_wave = rco1_wave.min(251);
        guard.rco2_wave = rco2_wave.min(251);
        guard.rom_bank = rom_bank & 7;
        guard.rom_wave = rom_wave.min(251);
    }
    guard.rco1_samples = engine.read_wave_samples(guard.rco_bank, guard.rco1_wave);
    guard.rco2_samples = engine.read_wave_samples(guard.rco_bank, guard.rco2_wave);
    guard.rom_samples = engine.read_wave_samples(guard.rom_bank, guard.rom_wave);
}

fn apply_persisted_patch(
    engine: &mut SunboxEngine,
    shared: &Arc<Shared>,
    patch: &PersistedPatch,
    cc_values: &[i32; NUM_CC_PARAMS],
    extra_ccs: &[(u8, i32); 5],
) -> [u16; 64] {
    // 1. Load all 64 packed Single patch words through the firmware's real `Load Single` (`0x48E5`)
    //    via NVRAM + MIDI Program Change 0 (`0xC0 0x00`), updating every CV, latch, RCO, LFO,
    //    routing slot, and deep parameter cleanly in one atomic pass.
    let mut packed_patch = patch.clone();
    let extra_vals = extra_ccs.map(|(_, v)| v);
    let words = packed_patch.pack_words(cc_values, &extra_vals);
    engine.send_sysex_single_patch_live(0, &words);
    shared.sysex_tx_count.fetch_add(1, Ordering::Relaxed);

    // 2. Sync the 2 global (non-patch) CCs: Master Volume (CC 7) and External Input Level (CC 13).
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    {
        engine.control_change(0, 7, cc_values[7].clamp(0, 127) as u8);
        engine.control_change(0, 13, cc_values[13].clamp(0, 127) as u8);
    }

    if patch.multi_mode {
        let mw = patch.multi.to_words();
        remember_multi(shared, patch.multi.index, &mw);
        engine.apply_multi_mode(0, true, patch.multi.index, &mw);
    }

    shared.program_index.store(patch.program, Ordering::Relaxed);
    *shared
        .stored_cc
        .lock()
        .unwrap_or_else(PoisonError::into_inner) = *cc_values;
    *shared
        .stored_extra_cc
        .lock()
        .unwrap_or_else(PoisonError::into_inner) = extra_vals;
    *shared
        .reference_words
        .lock()
        .unwrap_or_else(PoisonError::into_inner) = words;
    shared
        .patch_name
        .lock()
        .unwrap_or_else(PoisonError::into_inner)
        .clone_from(&patch.name);
    words
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A library without banks, apart from the user's own.
    fn no_library() -> Place {
        Place {
            data: std::env::temp_dir().join("sunbox-no-library"),
            old_bank: None,
        }
    }

    #[test]
    fn analyzer_ring_pushes_and_snapshots_chronologically() {
        let ring = AnalyzerRing::new(48_000.0);
        assert!((ring.sample_rate() - 48_000.0).abs() < 1e-3);
        for i in 0..20_000usize {
            #[allow(clippy::cast_precision_loss)]
            ring.push(i as f32, -(i as f32));
        }
        let mut l = vec![0.0f32; 16];
        let mut r = vec![0.0f32; 16];
        ring.snapshot_latest(&mut l, &mut r);
        for i in 0..16 {
            #[allow(clippy::cast_precision_loss)]
            let expected = (20_000 - 16 + i) as f32;
            assert!((l[i] - expected).abs() < 1e-3);
            assert!((r[i] + expected).abs() < 1e-3);
        }
    }

    #[test]
    fn a_wave_above_127_is_not_undone_by_the_cc_of_its_host_parameter() {
        let mut loaded = LoadedCcs::default();
        let old = [0; 64];
        let mut new = old;
        new[0x28] = 200;
        loaded.track_waves(&SingleEdit::between(&old, &new));
        assert!(loaded.is_echo(103, 127), "the parameter follows the knob");
        assert!(!loaded.is_echo(102, 0), "the other wave was not edited");
        assert!(!loaded.is_echo(103, 90), "the host automates the wave");
    }

    #[test]
    fn worker_boots_byo_os_produces_audio_and_restores_state() {
        let Some(fw_path) = sunbox_core::discover_local_firmware() else {
            eprintln!("skipping silicon worker test: no local SUNOS_202.MID");
            return;
        };

        let settings = Settings {
            firmware_path: Some(fw_path),
            ..Settings::default()
        };
        let mut worker = EngineWorker::spawn(settings, no_library());

        // Wait up to 4 seconds for genuine BIOS -> OS v2.02 boot.
        let deadline = Instant::now() + Duration::from_secs(4);
        while worker.shared.status() != EngineStatus::Running {
            assert!(
                Instant::now() < deadline,
                "worker failed to boot: status={:?}, err={:?}",
                worker.shared.status(),
                worker.shared.last_error.lock().unwrap()
            );
            thread::sleep(Duration::from_millis(10));
        }

        // Send Note On + Cutoff CC edit + RestorePatch through the real USART path.
        let patch = PersistedPatch {
            name: "DAW Restore".to_owned(),
            ..PersistedPatch::default()
        };
        let mut ccs = PARAM_DEFAULTS;
        ccs[0] = 110; // bright filter cutoff
        worker
            .shared
            .send(Control::RestorePatch(Box::new(RestorePatchPayload {
                patch,
                cc_values: ccs,
                extra_ccs: [(40, 0), (41, 0), (42, 0), (43, 0), (10, 0)],
            })));
        worker
            .shared
            .send(Control::ControlChange { cc: 14, value: 115 });
        worker.shared.send(Control::Midi([0x90, 60, 110], 3));

        // Drain ~0.25s of stereo audio from the lock-free ring and confirm non-silent output.
        let mut peak = 0.0f32;
        let mut frames = 0usize;
        let render_deadline = Instant::now() + Duration::from_secs(3);
        while frames < 11_025 && Instant::now() < render_deadline {
            if let Some((l, r)) = worker.pop_stereo() {
                peak = peak.max(l.abs()).max(r.abs());
                frames += 1;
            } else {
                worker.shared.wake();
                thread::sleep(Duration::from_millis(1));
            }
        }

        assert!(frames >= 8_000, "insufficient frames rendered: {frames}");
        assert!(peak > 0.01, "expected audible silicon output, peak={peak}");
        assert!(worker.shared.sysex_tx_count.load(Ordering::Relaxed) >= 1);
    }

    #[test]
    #[allow(clippy::too_many_lines)]
    fn phase6_deep_params_multi_mode_and_wav_rom_mutate_silicon() {
        let Some(fw_path) = sunbox_core::discover_local_firmware() else {
            eprintln!("skipping phase6 silicon test: no local SUNOS_202.MID");
            return;
        };

        let settings = Settings {
            firmware_path: Some(fw_path),
            ..Settings::default()
        };
        let mut worker = EngineWorker::spawn(settings, no_library());
        let deadline = Instant::now() + Duration::from_secs(4);
        while worker.shared.status() != EngineStatus::Running {
            assert!(Instant::now() < deadline, "worker failed to boot");
            thread::sleep(Duration::from_millis(10));
        }

        // 1. Edit deep Single parameters (RCO Bank 4, Wave #181, whole-bank loop, FM=200, Name)
        let mut patch = PersistedPatch {
            name: "Phase6 Test".to_owned(),
            rco_bank: 4,
            ..PersistedPatch::default()
        };
        patch.deep.rco1_wave_full = 180;
        patch.deep.rco1_loop_range = 0xFF;
        patch.deep.rco_fm = 200;
        patch.deep.rco_loop_start = 10;
        patch.deep.rco_sample_start = 6;
        patch.deep.key_mode = 2;
        patch.deep.vel_matrix[0] = crate::patch_model::VelModSlot {
            amount: 80,
            curve: 1,
            dest: 19,
        };
        patch.deep.ctrl_matrix[0] = crate::patch_model::CtrlModSlot {
            source: 128,
            amount: 64,
            curve: 2,
            dest: 25,
        };
        let old = PersistedPatch::default().pack_words(&PARAM_DEFAULTS, &[0; 5]);
        let new = patch.pack_words(&PARAM_DEFAULTS, &[0; 5]);
        let edit = SingleEdit::between(&old, &new);
        worker.shared.send(Control::EditSingle(Box::new(edit)));

        // 2. Hot-load a custom 256-sample Q15 square wave into Bank 4 Slot 180
        let mut custom_page = [0i16; 256];
        for (i, s) in custom_page.iter_mut().enumerate() {
            *s = if i < 128 { 28_000 } else { -28_000 };
        }
        worker.shared.send(Control::LoadCustomWavePages {
            bank: 4,
            start_wave: 180,
            pages: vec![custom_page],
        });
        worker.shared.send(Control::RequestWavePreview {
            rco_bank: 4,
            rco1_wave: 180,
            rco2_wave: 2,
            rom_bank: 4,
            rom_wave: 180,
        });

        // Drain ~120 ms so PIC17C44 takes the edit over and telemetry updates
        let mut frames = 0usize;
        let t_end = Instant::now() + Duration::from_secs(3);
        while frames < 6_000 && Instant::now() < t_end {
            if worker.pop_stereo().is_some() {
                frames += 1;
            } else {
                worker.shared.wake();
                thread::sleep(Duration::from_millis(1));
            }
        }

        let live_words = *worker.shared.patch_words.lock().unwrap();
        let live_name = worker.shared.patch_name.lock().unwrap().clone();
        assert_eq!(
            live_name, "Phase6 Test",
            "firmware did not load deep patch name"
        );
        assert_eq!(
            (live_words[0x02] >> 8) as u8,
            4,
            "firmware did not load RCO Wave Bank 4"
        );
        assert_eq!(
            (live_words[0x27] & 0xFF) as u8,
            180,
            "firmware did not load RCO 1 Wave #181"
        );
        assert_eq!(
            (live_words[0x0A] >> 8) as u8,
            200,
            "firmware did not load RCO 1->2 FM depth"
        );

        let snap = worker.shared.wave_preview.lock().unwrap().clone();
        assert!(
            snap.rco1_samples[10] > 0.7 && snap.rco1_samples[200] < -0.7,
            "custom WAV page did not hot-load into live TMS320C25 Wave Flash"
        );
        assert!(worker.shared.wave_rom_custom.load(Ordering::Relaxed));

        // 3. Switch to 8-Part Multi Mode and confirm firmware runs cleanly with audio
        let multi = crate::patch_model::MultiPatch::default();
        worker.shared.send(Control::SetMultiMode {
            enabled: true,
            multi_idx: 0,
            multi_words: Box::new(multi.to_words()),
        });
        worker.shared.send(Control::Midi([0x90, 60, 108], 3));
        let mut multi_peak = 0.0f32;
        let mut m_frames = 0usize;
        let m_end = Instant::now() + Duration::from_secs(3);
        while m_frames < 8_000 && Instant::now() < m_end {
            if let Some((l, r)) = worker.pop_stereo() {
                multi_peak = multi_peak.max(l.abs()).max(r.abs());
                m_frames += 1;
            } else {
                worker.shared.wake();
                thread::sleep(Duration::from_millis(1));
            }
        }
        assert!(
            multi_peak > 0.005,
            "expected audible silicon output in 8-Part Multi Mode, peak={multi_peak}"
        );
    }

    #[test]
    fn daw_512_and_1024_block_streaming_at_48khz_has_zero_underruns() {
        let Some(fw_path) = sunbox_core::discover_local_firmware() else {
            return;
        };
        let mut worker = EngineWorker::spawn(
            Settings {
                firmware_path: Some(fw_path),
                ..Settings::default()
            },
            no_library(),
        );
        let deadline = Instant::now() + Duration::from_secs(5);
        while worker.shared.status() != EngineStatus::Running && Instant::now() < deadline {
            thread::sleep(Duration::from_millis(5));
        }
        assert_eq!(worker.shared.status(), EngineStatus::Running);

        for &block_size in &[512u32, 1024u32] {
            worker.shared.configure_host_buffer(block_size, 48_000.0);
            let mut rs = crate::resampler::CubicHermiteResampler::new(48_000.0);

            // Let worker pre-fill to target lead (as happens before DAW playback starts).
            let target = worker.shared.target_fill_frames.load(Ordering::Acquire);
            let fill_end = Instant::now() + Duration::from_millis(200);
            while worker.buffered_frames() < target && Instant::now() < fill_end {
                worker.wake_rt();
                thread::sleep(Duration::from_millis(1));
            }

            // Trigger 4-voice chord and stream 0.4s at realtime cadence (block_size / 48 kHz).
            for &n in &[48u8, 55, 60, 64] {
                worker.send_timed(Control::Midi([0x90, n, 108], 3));
            }
            worker.wake_rt();

            let blocks = (19_200 / block_size).max(10);
            let block_dur = Duration::from_secs_f64(f64::from(block_size) / 48_000.0);
            let mut underruns = 0usize;
            let mut peak = 0.0f32;
            let start = Instant::now();
            for block in 1..=blocks {
                for _ in 0..block_size {
                    let ((l, r), u) = rs.next_frame(|| worker.pop_stereo());
                    if u {
                        underruns += 1;
                    }
                    peak = peak.max(l.abs()).max(r.abs());
                }
                worker.wake_rt();
                let next_tick = start + block_dur * block;
                if let Some(rem) = next_tick.checked_duration_since(Instant::now()) {
                    thread::sleep(rem);
                }
            }
            for &n in &[48u8, 55, 60, 64] {
                worker.send_timed(Control::Midi([0x80, n, 0], 3));
            }
            worker.wake_rt();

            assert_eq!(
                underruns, 0,
                "DAW {block_size}-sample block @ 48 kHz had {underruns} underruns!"
            );
            assert!(
                peak > 0.02,
                "expected audible chord at {block_size}-sample blocks"
            );
        }
    }

    #[test]
    fn notes_sound_at_their_place_in_the_buffer() {
        let Some(mut worker) = boot_worker(Settings::default(), no_library()) else {
            return;
        };
        run_and_measure_peak(&mut worker);
        // Frames from a note to its sound, if the host takes the audio in buffers of `buffer`.
        let mut delay = |buffer: usize, place: usize| {
            let mut since = None;
            for frame in 0..60_000 {
                if frame % buffer == 0 {
                    worker.wake_rt();
                    thread::sleep(Duration::from_millis(if frame % 3 == 0 { 4 } else { 1 }));
                }
                if frame == 4 * buffer + place {
                    worker.send_timed(Control::Midi([0x90, 60, 127], 3));
                    since = Some(frame);
                }
                let (l, _) = loop {
                    if let Some(pair) = worker.pop_stereo() {
                        break pair;
                    }
                    worker.wake_rt();
                    thread::yield_now();
                };
                if let Some(sent) = since
                    && l.abs() > 0.01
                {
                    worker.send_timed(Control::Midi([0x80, 60, 0], 3));
                    run_and_measure_peak(&mut worker);
                    return frame - sent;
                }
            }
            panic!("no sound");
        };
        let delays = [(64, 0), (512, 0), (512, 300), (1_024, 1_000), (1_500, 777)]
            .map(|(buffer, place)| delay(buffer, place));
        let (min, max) = (delays.iter().min().unwrap(), delays.iter().max().unwrap());
        let lead = worker.lead_frames();
        assert!(max - min < 150, "{delays:?}");
        assert!(
            (lead - 32..lead + 400).contains(min),
            "{delays:?}, lead {lead}"
        );
    }

    fn boot_worker(settings: Settings, place: Place) -> Option<EngineWorker> {
        let settings = Settings {
            firmware_path: Some(sunbox_core::discover_local_firmware()?),
            ..settings
        };
        let worker = EngineWorker::spawn(settings, place);
        let deadline = Instant::now() + Duration::from_secs(8);
        while worker.shared.status() != EngineStatus::Running {
            assert!(Instant::now() < deadline, "worker failed to boot");
            thread::sleep(Duration::from_millis(5));
        }
        Some(worker)
    }

    /// Consumes audio so the firmware runs, then returns its live edit buffer.
    fn run_and_read_patch(worker: &mut EngineWorker) -> [u16; 64] {
        run_and_measure_peak(worker);
        *worker.shared.patch_words.lock().unwrap()
    }

    /// Consumes 14,000 frames of audio and returns their peak level.
    fn run_and_measure_peak(worker: &mut EngineWorker) -> f32 {
        let mut peak = 0.0f32;
        let mut frames = 0;
        let deadline = Instant::now() + Duration::from_secs(5);
        while frames < 14_000 && Instant::now() < deadline {
            if let Some((l, r)) = worker.pop_stereo() {
                peak = peak.max(l.abs()).max(r.abs());
                frames += 1;
            } else {
                worker.shared.wake();
                thread::sleep(Duration::from_millis(1));
            }
        }
        assert_eq!(frames, 14_000, "worker stalled");
        peak
    }

    /// Sends the CCs that the host parameters produce after the editor follows a preset load.
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    fn echo_params(worker: &mut EngineWorker, words: &[u16; 64]) {
        // The editor reacts at least a frame later. Bytes that arrive within the first ~1 ms can
        // disturb the OS while it copies the patch (`0x490D`), as on the hardware.
        run_and_read_patch(worker);
        let (cc, _) = extract_ccs_from_words(words);
        for (num, value) in PARAM_CC.into_iter().zip(cc) {
            worker.shared.send_cc_rt(num, value.clamp(0, 127) as u8);
        }
    }

    #[test]
    #[allow(clippy::cast_possible_truncation)]
    fn imported_bank_loads_exactly_and_live_edits_leave_preset_1_alone() {
        let library = Place {
            data: std::env::temp_dir().join(format!("sunbox-open-{}", std::process::id())),
            old_bank: None,
        };
        let Some(mut worker) = boot_worker(Settings::default(), library.clone()) else {
            eprintln!("skipping preset bank test: no local SUNOS_202.MID");
            return;
        };
        let mut bank = PresetBank {
            singles: vec![init_patch::single(); 256],
            multis: vec![init_patch::multi(); 128],
        };
        for (i, words) in bank.singles.iter_mut().enumerate() {
            words[0x13] = (i as u16) | 1; // odd cutoff: not reachable with a 7-bit CC
            words[0x27] = 200; // RCO wave beyond CC 102
            crate::patch_model::encode_ascii_name(&format!("Bank {i}"), &mut words[0x3A..]);
        }
        bank.multis[5][0] = 0x1234;
        let file = library.data.join("Set.syx");
        bank.save_to(&file).unwrap();
        assert!(!library.import(&[file]).failed());
        let id = library.load().banks[0].id;
        worker.shared.send(Control::OpenBank {
            id,
            presets: Box::new(bank.clone()),
        });

        worker.shared.send(Control::SelectSinglePreset(200));
        echo_params(&mut worker, &bank.singles[200]);
        assert_eq!(run_and_read_patch(&mut worker), bank.singles[200]);
        assert_eq!(worker.shared.multi_presets.lock().unwrap()[5][0], 0x1234);

        // An edit of a level loads the patch through NVRAM slot 0, which holds preset 1.
        let mut edited = bank.singles[200];
        edited[0x19] = 0x0055;
        let edit = SingleEdit::between(&bank.singles[200], &edited);
        worker.shared.send(Control::EditSingle(Box::new(edit)));
        assert_eq!(run_and_read_patch(&mut worker), edited);
        worker.shared.send(Control::SelectSinglePreset(0));
        assert_eq!(run_and_read_patch(&mut worker), bank.singles[0]);

        // A real knob move after the load still gets through.
        worker.shared.send_cc_rt(14, 100);
        assert_eq!(run_and_read_patch(&mut worker)[0x13] & 0xFF, 200);

        // A bank with fewer presets leaves none of the last one behind.
        let short = PresetBank {
            singles: vec![bank.singles[7]],
            multis: Vec::new(),
        };
        let other = library.keep_single(&short.singles[0]).show.unwrap().0;
        worker.shared.send(Control::OpenBank {
            id: other,
            presets: Box::new(short),
        });
        worker.shared.send(Control::SelectSinglePreset(200));
        assert_eq!(run_and_read_patch(&mut worker), init_patch::single());
        assert_eq!(
            worker.shared.multi_presets.lock().unwrap()[5],
            init_patch::multi()
        );

        // A project opens the bank it was saved with, also after a restart.
        let patch = PersistedPatch {
            bank: Some(id),
            ..PersistedPatch::default()
        };
        let payload = RestorePatchPayload {
            patch,
            cc_values: PARAM_DEFAULTS,
            extra_ccs: EXTRA_PARAM_CC.map(|cc| (cc, 0)),
        };
        worker
            .shared
            .send(Control::RestorePatch(Box::new(payload.clone())));
        run_and_read_patch(&mut worker);
        assert_eq!(*worker.shared.open_bank.lock().unwrap(), Some(id));
        worker.shared.send(Control::SelectSinglePreset(200));
        assert_eq!(run_and_read_patch(&mut worker), bank.singles[200]);
        drop(worker);
        library.shift(other, true).unwrap();
        let mut worker = boot_worker(Settings::default(), library.clone()).unwrap();
        assert_eq!(*worker.shared.open_bank.lock().unwrap(), Some(other));
        worker.shared.send(Control::RestorePatch(Box::new(payload)));
        run_and_read_patch(&mut worker);
        assert_eq!(*worker.shared.open_bank.lock().unwrap(), Some(id));
        worker.shared.send(Control::SelectSinglePreset(200));
        assert_eq!(run_and_read_patch(&mut worker), bank.singles[200]);
        drop(worker);
        std::fs::remove_dir_all(library.data).unwrap();
    }

    #[test]
    fn factory_presets_and_waveset_load_at_boot_and_play() {
        let presets = PathBuf::from("../../private-os/presets/Sun20FactPresets.mid");
        let waveset = PathBuf::from("../../private-os/waves/SunSyn20WaveSet.mid");
        if !presets.is_file() || !waveset.is_file() {
            eprintln!("skipping: no local JoMoX factory files");
            return;
        }
        let dir = std::env::temp_dir().join(format!("sunbox-factory-{}", std::process::id()));
        let (rom, summary) = os_files::import_wave_rom(&waveset, &dir, None).unwrap();
        assert_eq!(summary, "WAVESET INTO BANK 1, 2, 3, 4, 5, 6, 7");
        let bank = PresetBank::load(&presets).unwrap();
        let settings = Settings {
            wave_rom_path: Some(rom),
            ..Settings::default()
        };
        // The presets an older version kept are there from the start.
        let place = Place {
            data: dir.clone(),
            old_bank: Some(presets),
        };
        let Some(mut worker) = boot_worker(settings, place) else {
            return;
        };
        let _ = std::fs::remove_dir_all(&dir);

        // Wave 1 of the factory bank 1 is a sine starting at zero.
        worker.shared.send(Control::RequestWavePreview {
            rco_bank: 0,
            rco1_wave: 0,
            rco2_wave: 0,
            rom_bank: 0,
            rom_wave: 0,
        });
        let mut audible = 0;
        for slot in (0u8..=255).step_by(32) {
            let words = &bank.singles[usize::from(slot)];
            worker.shared.send(Control::SelectSinglePreset(slot));
            echo_params(&mut worker, words);
            // The OS keeps its live envelope gates in latch 0x44<7:6>, not the stored bits.
            let live = run_and_read_patch(&mut worker);
            for (i, (&got, &want)) in live.iter().zip(words).enumerate() {
                let gates = if i == 0x21 { 0x00C0 } else { 0 };
                assert_eq!(got & !gates, want & !gates, "preset {slot} word {i:#x}");
            }
            worker.shared.send(Control::Midi([0x90, 48, 110], 3));
            let peak = (0..3).fold(0.0, |p: f32, _| p.max(run_and_measure_peak(&mut worker)));
            audible += usize::from(peak > 0.01);
            worker.shared.send(Control::Midi([0x80, 48, 0], 3));
        }
        assert!(audible >= 6, "only {audible} of 8 factory presets sounded");

        let snap = worker.shared.wave_preview.lock().unwrap().clone();
        for (i, s) in snap.rom_samples.iter().enumerate() {
            #[allow(clippy::cast_precision_loss)]
            let sine = (i as f32 / 256.0 * std::f32::consts::TAU).sin();
            assert!((s - sine).abs() < 0.01, "sample {i}: {s} vs {sine}");
        }
    }
}

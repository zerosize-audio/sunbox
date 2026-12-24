//! Sunbox plugin editor built directly on **`zerosize-ui`** (`1280 × 960` fixed logical
//! canvas scaled uniformly via `scale.rs`, with Sculta OpenGL 3.2 Core architectural hidden-line
//! background `bg3d.rs`).

#![allow(
    clippy::cast_possible_truncation,
    clippy::cast_precision_loss,
    clippy::cast_sign_loss,
    clippy::cast_possible_wrap,
    clippy::too_many_lines,
    clippy::too_many_arguments
)]

mod pages_env_lfo;
mod pages_filter;
mod pages_patches;
mod pages_rco;
mod pages_rom;
mod pages_routing;
mod pages_vco;
pub mod snapshot;
mod widgets;

use std::future::Future;
use std::path::{Path, PathBuf};
use std::pin::Pin;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, PoisonError};
use std::task::{Context, Poll, Waker};
use std::time::{Duration, Instant};

use nih_plug::prelude::{Editor, IntParam, ParamSetter};
use nih_plug_egui::create_egui_editor;
use nih_plug_egui::egui::{self, CornerRadius, Pos2, Rect, Stroke, StrokeKind, Ui, pos2, vec2};
use zerosize_ui::{
    AmountSlider, Button, Capsule, Field, Header, Icon, Knob, KnobSize, Label, Node, NodeLayout,
    NodeState, Readout, Segment, Skin, Step, Switch, TabBar, Type, body, entry, faceplate, metrics,
    patch_stepper, rule, signal_chain,
};

use crate::analyzer::AnalyzerState;
use crate::bg3d::{Bg3d, BgParams, BgView};
use crate::editor::widgets::{at, draw_typed_pill};
use crate::engine::{Control, EngineStatus, RestorePatchPayload, Shared, extract_ccs_from_words};
use crate::os_files::{self, PresetBank, PresetFile};
use crate::params::{
    HOME_ENCODERS, NUM_CC_PARAMS, PARAM_CC, PARAM_DEFAULTS, PersistedPatch, SunboxParams,
};
use crate::scale;
use crate::settings::{self, Settings};
use crate::value_entry;
use crate::wav_rom::{self, WaveImportMode};

/// All 10 Sunbox pages in canonical tab-bar order (matches `BgView::ALL`).
pub const TAB_NAMES: [&str; 10] = [
    "HOME", "VCO", "RCO", "FILTER", "ENV/LFO", "ROUTING", "PATCHES", "ROM", "ANALYZER", "SETUP",
];

const RAND_SCOPES: [&str; 6] = ["ALL", "VCO", "RCO", "FILTER", "ENV/LFO", "ROUTING"];
const SCALE_PRESETS: [(&str, f32); 5] = [
    ("50%", 0.5),
    ("62.5%", 0.625),
    ("75%", 0.75),
    ("100%", 1.0),
    ("125%", 1.25),
];
const SCALE_LABELS: [&str; 5] = ["50%", "62.5%", "75%", "100%", "125%"];
pub(super) const OCTAVE_LABELS: [&str; 5] = ["32'", "16'", "8'", "4'", "2'"];
pub(super) const LFO_WAVE_LABELS: [&str; 5] = ["SAW DN", "SAW UP", "TRI", "SQR", "S&H"];
/// Routing choices in the front panel's order; entry `n` is hardware index `n - 1`.
pub(super) const ROUTING_SRC1_LABELS: [&str; 9] = [
    "OFF", "VCO1 SAW", "VCO1 PLS", "RCO1", "ENV1", "VCO1 KEY", "VCO1 PV", "NOISE", "LFO1",
];
pub(super) const ROUTING_SRC2_LABELS: [&str; 9] = [
    "OFF", "VCO2 SAW", "VCO2 PLS", "RCO2", "ENV2", "VCO2 KEY", "VCO2 PV", "EXT IN", "LFO2",
];
pub(super) const ROUTING_MOD_LABELS: [&str; 9] = [
    "OFF", "CONST", "VCO1 SAW", "VCO2 PLS", "ENV1", "ENV2", "RCO1", "LFO1", "LFO2",
];
pub(super) const ROUTING_DEST_LABELS: [&str; 9] = [
    "OFF", "VCO1 FM", "VCO2 FM", "VCO1 PW", "VCO2 PW", "CUTOFF", "RESO", "VCF IN", "VCA AM",
];

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(super) enum DialogKind {
    PickOs,
    PickWaveRom,
    ImportWav,
    ExportWaveRom,
    ImportPatch,
    ExportPatch,
}

type DialogFuture = Pin<Box<dyn Future<Output = Option<rfd::FileHandle>> + Send>>;

struct PendingDialog {
    kind: DialogKind,
    future: DialogFuture,
}

/// Simple deterministic xorshift PRNG for patch randomization.
struct XorShift(u64);

impl XorShift {
    fn new() -> Self {
        let seed = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map_or(0x9E37_79B9_7F4A_7C15, |d| d.as_nanos() as u64);
        Self(seed | 1)
    }

    fn next(&mut self) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0
    }

    fn unit_signed(&mut self) -> f32 {
        let u = (self.next() >> 40) as f32 / (1u64 << 24) as f32;
        u * 2.0 - 1.0
    }
}

pub(super) struct EditorUi {
    pub(super) params: Arc<SunboxParams>,
    pub(super) shared: Arc<Shared>,
    bg3d: Bg3d,
    analyzer: AnalyzerState,
    pub(super) page: usize,
    audition: bool,
    rand_amount: f32,
    rand_scope: usize,
    undo_stack: Vec<[i32; NUM_CC_PARAMS]>,
    rng: XorShift,
    pub(super) settings: Settings,
    status_line: String,
    last_status_update: Instant,
    pub(super) notice: Option<(String, bool)>,
    dialog: Arc<Mutex<Option<PendingDialog>>>,
    dialog_in_flight: Arc<AtomicBool>,
    pub(super) routing_slot: usize,
    pub(super) routing_subview: usize,
    pub(super) patch_name_buf: String,
    pub(super) patch_search: String,
    pub(super) patch_bank_b: bool,
    pub(super) patch_block: usize,
    pub(super) rom_bank: u8,
    pub(super) rom_wave: u8,
    pub(super) rom_import_mode: WaveImportMode,
    pub(super) rom_use_smpl_loop: bool,
    pub(super) rom_last_import: Option<String>,
    last_preset_revision: u64,
    last_wave_preview_key: (u8, u8, u8, u8, u8),
}

impl EditorUi {
    fn new(params: Arc<SunboxParams>, shared: Arc<Shared>) -> Self {
        let settings = shared
            .settings
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .clone();
        let patch_name_buf = shared
            .patch_name
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .clone();
        let last_preset_revision = shared.preset_revision.load(Ordering::Acquire);
        let bg3d = Bg3d::new(settings.bg3d_enabled);
        Self {
            params,
            shared,
            bg3d,
            analyzer: AnalyzerState::new(),
            page: 0,
            audition: false,
            rand_amount: 0.25,
            rand_scope: 0,
            undo_stack: Vec::new(),
            rng: XorShift::new(),
            settings,
            status_line: "INITIALIZING".to_owned(),
            last_status_update: Instant::now()
                .checked_sub(Duration::from_secs(2))
                .unwrap_or_else(Instant::now),
            notice: None,
            dialog: Arc::new(Mutex::new(None)),
            dialog_in_flight: Arc::new(AtomicBool::new(false)),
            routing_slot: 0,
            routing_subview: 0,
            patch_name_buf,
            patch_search: String::new(),
            patch_bank_b: false,
            patch_block: 0,
            rom_bank: 0,
            rom_wave: 2,
            rom_import_mode: WaveImportMode::SingleCycle,
            rom_use_smpl_loop: true,
            rom_last_import: None,
            last_preset_revision,
            last_wave_preview_key: (0xFF, 0xFF, 0xFF, 0xFF, 0xFF),
        }
    }

    fn refresh_status_line(&mut self) {
        if self.last_status_update.elapsed() < Duration::from_millis(500) {
            return;
        }
        self.last_status_update = Instant::now();
        let status = self.shared.status();
        self.status_line = match status {
            EngineStatus::Running => {
                let x = self.shared.realtime_x();
                if x > 0.05 {
                    format!("RUNNING · {x:.1}× RT")
                } else {
                    "RUNNING".to_owned()
                }
            }
            EngineStatus::Booting => "BOOTING OS...".to_owned(),
            EngineStatus::NoFirmware => "OS REQUIRED".to_owned(),
            EngineStatus::Error => "OS ERROR".to_owned(),
        };
    }

    pub(super) fn persist_settings(&mut self) {
        if let Err(e) = settings::save(&self.settings) {
            self.notice = Some((e, true));
        }
        self.shared
            .send(Control::ApplySettings(Box::new(self.settings.clone())));
    }

    /// Re-packs `patch.words` from current DAW CC parameters + `patch` fields and stores into
    /// `params.persisted_patch` so DAW project save/reload always captures every edit.
    pub(super) fn pack_current_single_words(&self, patch: &mut PersistedPatch) -> [u16; 64] {
        let cc = self.params.snapshot_cc_values();
        let extra = self.params.extra_cc_params().map(|(_, p)| p.value());
        patch.pack_words(&cc, &extra)
    }

    /// Persists `patch` into DAW `#[persist]` state (when fast live CC already updated silicon).
    pub(super) fn persist_patch_only(&self, mut patch: PersistedPatch) {
        let _ = self.pack_current_single_words(&mut patch);
        *self
            .params
            .persisted_patch
            .lock()
            .unwrap_or_else(PoisonError::into_inner) = patch;
    }

    /// Persists `patch` into DAW `#[persist]` state AND transmits all 64 words through the
    /// running PIC17C44 firmware's real SysEx Bulk Dump + Program Change 0 (`0x48E5`).
    pub(super) fn commit_persisted_patch(&self, mut patch: PersistedPatch) {
        let words = self.pack_current_single_words(&mut patch);
        *self
            .params
            .persisted_patch
            .lock()
            .unwrap_or_else(PoisonError::into_inner) = patch;
        self.shared
            .send(Control::CommitSingleWords(Box::new(words)));
    }

    /// Refreshes the WaveFlash preview snapshot in the worker whenever any inspected bank/wave
    /// index changes.
    pub(super) fn request_wave_preview_if_needed(
        &mut self,
        rco_bank: u8,
        rco1_wave: u8,
        rco2_wave: u8,
    ) {
        let key = (
            rco_bank & 7,
            rco1_wave,
            rco2_wave,
            self.rom_bank & 7,
            self.rom_wave,
        );
        if key != self.last_wave_preview_key {
            self.last_wave_preview_key = key;
            self.shared.send(Control::RequestWavePreview {
                rco_bank: key.0,
                rco1_wave: key.1,
                rco2_wave: key.2,
                rom_bank: key.3,
                rom_wave: key.4,
            });
        }
    }

    /// Synchronizes UI knobs and `PersistedPatch` whenever a preset load completes on the worker.
    fn sync_loaded_preset(&mut self, setter: &ParamSetter) {
        if let Some(msg) = self
            .shared
            .wave_rom_notice
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .take()
        {
            self.notice = Some(msg);
        }

        // The first OS has just been loaded into a new project.
        if self
            .params
            .persisted_patch
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .adopt_init_patch()
        {
            self.patch_name_buf = PersistedPatch::default().name;
        }

        let rev = self.shared.preset_revision.load(Ordering::Acquire);
        if rev == self.last_preset_revision {
            return;
        }
        self.last_preset_revision = rev;
        let words = *self
            .shared
            .loaded_preset_words
            .lock()
            .unwrap_or_else(PoisonError::into_inner);
        let prog = self.shared.program_index.load(Ordering::Relaxed);
        let (cc_vals, extra_vals) = extract_ccs_from_words(&words);

        for (slot, &val) in cc_vals.iter().enumerate() {
            let p = self.params.cc_slot(slot);
            setter.begin_set_parameter(p);
            setter.set_parameter(p, val.clamp(0, 127));
            setter.end_set_parameter(p);
        }
        let extras = self.params.extra_cc_params();
        for (i, (_, p)) in extras.iter().enumerate() {
            setter.begin_set_parameter(*p);
            setter.set_parameter(*p, extra_vals[i].clamp(0, 127));
            setter.end_set_parameter(*p);
        }

        let mut patch = self
            .params
            .persisted_patch
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .clone();
        patch.program = prog;
        patch.unpack_from_words(&words);
        self.patch_name_buf.clone_from(&patch.name);
        self.patch_bank_b = prog >= 128;
        self.patch_block = usize::from(prog & 0x7F) / 32;
        *self
            .params
            .persisted_patch
            .lock()
            .unwrap_or_else(PoisonError::into_inner) = patch;
    }

    pub(super) fn open_file_dialog(&self, kind: DialogKind) {
        // Prevent queuing a second AppKit sheet while one is already queued or open.
        if self
            .dialog_in_flight
            .compare_exchange(false, true, Ordering::AcqRel, Ordering::Acquire)
            .is_err()
        {
            return;
        }

        let slot = Arc::clone(&self.dialog);
        // IMPORTANT: Do NOT wrap `.pick_file()` / `.save_file()` in an `async { ... }` block!
        // `rfd::AsyncFileDialog::{pick_file,save_file}` creates and presents the macOS panel
        // eagerly when called. Wrapping it in a lazy `async` block would defer panel creation
        // into `poll_dialogs()` inside baseview's draw callback, crashing the DAW on macOS.
        let make = move || -> DialogFuture {
            match kind {
                DialogKind::PickOs => Box::pin(
                    rfd::AsyncFileDialog::new()
                        .set_title("Choose the OS file (SUNOS_202.MID / .syx / .bin / .zip)")
                        .add_filter("OS file", &["mid", "syx", "bin", "zip"])
                        .pick_file(),
                ),
                DialogKind::PickWaveRom => Box::pin(
                    rfd::AsyncFileDialog::new()
                        .set_title("Choose Sunbox Waveset or Wave ROM (.mid / .syx / .zip / .bin)")
                        .add_filter("Sunbox Waves", &["mid", "syx", "zip", "bin", "rom"])
                        .pick_file(),
                ),
                DialogKind::ImportWav => Box::pin(
                    rfd::AsyncFileDialog::new()
                        .set_title("Import .WAV into Sunbox RCO Wave Flash")
                        .add_filter("WAV Audio", &["wav"])
                        .pick_file(),
                ),
                DialogKind::ExportWaveRom => Box::pin(
                    rfd::AsyncFileDialog::new()
                        .set_title("Export Custom 8-Bank Sunbox RCO Wave ROM (.bin)")
                        .set_file_name("sunbox_custom_wave_rom.bin")
                        .add_filter("Wave ROM", &["bin"])
                        .save_file(),
                ),
                DialogKind::ImportPatch => Box::pin(
                    rfd::AsyncFileDialog::new()
                        .set_title("Import Sunbox Presets (.mid / .syx / .zip)")
                        .add_filter("Sunbox Presets", &["mid", "syx", "zip", "bin"])
                        .pick_file(),
                ),
                DialogKind::ExportPatch => Box::pin(
                    rfd::AsyncFileDialog::new()
                        .set_title("Export Sunbox Single Patch (.syx)")
                        .set_file_name("sunbox_patch.syx")
                        .add_filter("SysEx", &["syx"])
                        .save_file(),
                ),
            }
        };

        #[cfg(target_os = "macos")]
        {
            dispatch2::DispatchQueue::main().exec_async(move || {
                let future = make();
                *slot.lock().unwrap_or_else(PoisonError::into_inner) =
                    Some(PendingDialog { kind, future });
            });
        }
        #[cfg(not(target_os = "macos"))]
        {
            *slot.lock().unwrap_or_else(PoisonError::into_inner) = Some(PendingDialog {
                kind,
                future: make(),
            });
        }
    }

    fn poll_dialogs(&mut self, ctx: &egui::Context, setter: &ParamSetter) {
        if !self.dialog_in_flight.load(Ordering::Acquire) {
            return;
        }

        let done: Option<(DialogKind, Option<PathBuf>)> = {
            let mut guard = self.dialog.lock().unwrap_or_else(PoisonError::into_inner);
            let Some(pending) = guard.as_mut() else {
                // Dispatched to the main queue; keep repainting until the future arrives.
                ctx.request_repaint_after(Duration::from_millis(100));
                return;
            };
            let mut cx = Context::from_waker(Waker::noop());
            match pending.future.as_mut().poll(&mut cx) {
                Poll::Ready(handle) => {
                    let kind = pending.kind;
                    *guard = None;
                    self.dialog_in_flight.store(false, Ordering::Release);
                    Some((kind, handle.map(|h| h.path().to_path_buf())))
                }
                Poll::Pending => {
                    ctx.request_repaint_after(Duration::from_millis(100));
                    None
                }
            }
        };

        let Some((kind, Some(path))) = done else {
            return;
        };

        let data_dir = settings::data_dir();
        match kind {
            DialogKind::PickOs => match os_files::import_os_file(&path, &data_dir) {
                Ok(res) => {
                    self.settings.firmware_path = Some(res.dest_path.clone());
                    self.persist_settings();
                    self.shared
                        .send(Control::ReloadFirmware(Some(res.dest_path)));
                    self.notice = Some((
                        format!("LOADED {} ({})", res.description, &res.sha256[..12]),
                        false,
                    ));
                }
                Err(e) => self.notice = Some((e, true)),
            },
            DialogKind::PickWaveRom => match os_files::import_wave_rom(
                &path,
                &data_dir,
                self.settings.wave_rom_path.as_deref(),
            ) {
                Ok((dest, summary)) => {
                    self.settings.wave_rom_path = Some(dest.clone());
                    self.persist_settings();
                    self.shared.send(Control::ReloadWaveRom(Some(dest)));
                    self.notice = Some((format!("LOADED {summary}"), false));
                }
                Err(e) => self.notice = Some((e, true)),
            },
            DialogKind::ImportWav => match std::fs::read(&path)
                .map_err(|e| e.to_string())
                .and_then(|b| wav_rom::decode_wav(&b))
            {
                Ok(decoded) => {
                    let built = wav_rom::build_wave_pages(
                        &decoded,
                        self.rom_import_mode,
                        self.rom_wave,
                        self.rom_use_smpl_loop,
                    );
                    let n_pages = built.pages.len();
                    self.rom_last_import = Some(built.summary.clone());
                    self.shared.send(Control::LoadCustomWavePages {
                        bank: self.rom_bank & 7,
                        start_wave: self.rom_wave.min(251),
                        pages: built.pages,
                    });
                    self.last_wave_preview_key = (0xFF, 0xFF, 0xFF, 0xFF, 0xFF);
                    self.notice = Some((
                        format!(
                            "IMPORTED {n_pages} PAGE(S) INTO B{} #{:03}",
                            self.rom_bank + 1,
                            self.rom_wave + 1
                        ),
                        false,
                    ));
                }
                Err(e) => self.notice = Some((format!("WAV IMPORT FAILED: {e}"), true)),
            },
            DialogKind::ExportWaveRom => {
                self.shared.send(Control::ExportWaveRom(path));
            }
            DialogKind::ImportPatch => match os_files::read_import_file(&path)
                .and_then(|b| os_files::decode_preset_file(&b))
            {
                Ok(PresetFile::Bank(bank)) => self.import_preset_bank(bank, &data_dir),
                Ok(PresetFile::Single(words)) => {
                    self.apply_imported_patch_words(&words, setter);
                    self.notice = Some((
                        format!(
                            "IMPORTED PATCH FROM {}",
                            path.file_name().unwrap_or_default().to_string_lossy()
                        ),
                        false,
                    ));
                }
                Err(e) => self.notice = Some((e, true)),
            },
            DialogKind::ExportPatch => {
                let mut cur_patch = self
                    .params
                    .persisted_patch
                    .lock()
                    .unwrap_or_else(PoisonError::into_inner)
                    .clone();
                let words = self.pack_current_single_words(&mut cur_patch);
                let syx = os_files::encode_single_patch_sysex(&words);
                match std::fs::write(&path, syx) {
                    Ok(()) => {
                        self.notice = Some((
                            format!("EXPORTED PATCH TO {}", settings::shown_path(&path)),
                            false,
                        ));
                    }
                    Err(e) => self.notice = Some((format!("EXPORT FAILED: {e}"), true)),
                }
            }
        }
    }

    /// Loads `bank` into the preset slots and keeps a copy on disk for later sessions. The patch
    /// being edited stays as it is.
    fn import_preset_bank(&mut self, bank: PresetBank, data_dir: &Path) {
        let stored = match &self.settings.preset_bank_path {
            Some(path) => PresetBank::load(path).unwrap_or_default(),
            None => PresetBank::default(),
        };
        match stored.overlaid_with(&bank).save_to(data_dir) {
            Ok(dest) => {
                let (singles, multis) = (bank.singles.len(), bank.multis.len());
                self.notice = Some((
                    format!(
                        "IMPORTED {singles} SINGLES, {multis} MULTIS · PICK ONE ON THE PATCHES PAGE"
                    ),
                    false,
                ));
                self.settings.preset_bank_path = Some(dest.clone());
                self.persist_settings();
                self.shared.send(Control::ImportPresetBank {
                    bank: Box::new(bank),
                    stored: dest,
                });
            }
            Err(e) => self.notice = Some((format!("PRESET IMPORT FAILED: {e}"), true)),
        }
    }

    pub(super) fn apply_imported_patch_words(&mut self, words: &[u16; 64], setter: &ParamSetter) {
        let (cc_values, extra_vals) = extract_ccs_from_words(words);
        for (slot, &val) in cc_values.iter().enumerate() {
            let p = self.params.cc_slot(slot);
            setter.begin_set_parameter(p);
            setter.set_parameter(p, val.clamp(0, 127));
            setter.end_set_parameter(p);
        }
        let extras = self.params.extra_cc_params();
        for (i, (_, p)) in extras.iter().enumerate() {
            setter.begin_set_parameter(*p);
            setter.set_parameter(*p, extra_vals[i].clamp(0, 127));
            setter.end_set_parameter(*p);
        }

        let mut patch = self
            .params
            .persisted_patch
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .clone();
        patch.unpack_from_words(words);
        self.patch_name_buf.clone_from(&patch.name);

        let extra_ccs = self.params.extra_cc_params().map(|(cc, p)| (cc, p.value()));
        *self
            .params
            .persisted_patch
            .lock()
            .unwrap_or_else(PoisonError::into_inner) = patch.clone();
        self.shared
            .send(Control::RestorePatch(Box::new(RestorePatchPayload {
                patch,
                cc_values,
                extra_ccs,
            })));
    }

    pub(super) fn set_param_knob(
        &self,
        ui: &mut Ui,
        setter: &ParamSetter,
        param: &IntParam,
        cc: u8,
        label: &str,
        slot: &str,
        stored: i32,
        size: KnobSize,
    ) {
        self.set_param_knob_fmt(
            ui, setter, param, cc, label, slot, stored, size, false, None,
        );
    }

    pub(super) fn set_param_knob_fmt(
        &self,
        ui: &mut Ui,
        setter: &ParamSetter,
        param: &IntParam,
        cc: u8,
        label: &str,
        slot: &str,
        stored: i32,
        size: KnobSize,
        signed: bool,
        format: Option<&dyn Fn(i32) -> String>,
    ) {
        let mut v = param.value();
        let mut knob = Knob::new(&mut v, 0..=127)
            .label(label)
            .size(size)
            .stored(stored)
            .signed(signed)
            .id_salt((label, cc, slot));
        if !slot.is_empty() {
            knob = knob.slot(slot);
        }
        if let Some(f) = format {
            knob = knob.format(f);
        }
        let resp = ui.add(knob);
        if resp.drag_started() {
            setter.begin_set_parameter(param);
        }
        if resp.changed() {
            if !resp.dragged() {
                setter.begin_set_parameter(param);
            }
            setter.set_parameter(param, v);
            if !resp.dragged() {
                setter.end_set_parameter(param);
            }
            self.shared.send(Control::ControlChange {
                cc,
                value: v.clamp(0, 127) as u8,
            });
            // Keep persisted_patch.words synchronized on every edit for DAW state reload!
            let patch = self
                .params
                .persisted_patch
                .lock()
                .unwrap_or_else(PoisonError::into_inner)
                .clone();
            self.persist_patch_only(patch);
        }
        if resp.drag_stopped() {
            setter.end_set_parameter(param);
        }
    }

    pub(super) fn init_patch(&mut self, setter: &ParamSetter) {
        self.undo_stack.push(self.params.snapshot_cc_values());
        for (i, &def) in PARAM_DEFAULTS.iter().enumerate() {
            let p = self.params.cc_slot(i);
            setter.begin_set_parameter(p);
            setter.set_parameter(p, def);
            setter.end_set_parameter(p);
        }
        for (_, p) in self.params.extra_cc_params() {
            setter.begin_set_parameter(p);
            setter.set_parameter(p, 0);
            setter.end_set_parameter(p);
        }
        let def_patch = PersistedPatch::default();
        self.patch_name_buf.clone_from(&def_patch.name);
        *self
            .params
            .persisted_patch
            .lock()
            .unwrap_or_else(PoisonError::into_inner) = def_patch;
        self.shared.send(Control::InitPatch);
    }

    fn randomize(&mut self, setter: &ParamSetter) {
        let current = self.params.snapshot_cc_values();
        self.undo_stack.push(current);
        if self.undo_stack.len() > 32 {
            self.undo_stack.remove(0);
        }

        let indices: &[usize] = match self.rand_scope {
            1 => &[8, 9, 12, 14, 15, 16, 17, 18],                    // VCO
            2 => &[10, 11, 19, 20],                                  // RCO
            3 => &[0, 1, 2, 3, 21, 22, 23, 24, 25],                  // FILTER
            4 => &[4, 5, 6, 26, 27, 28, 29, 30, 31, 32, 33, 34, 35], // ENV/LFO
            5 => &[],                                                // ROUTING
            _ => &[
                0, 1, 2, 3, 4, 5, 6, 8, 9, 10, 11, 12, 14, 15, 16, 17, 19, 20, 21, 22, 23, 24, 25,
                26, 27, 28, 29, 30, 32, 33, 34, 35,
            ],
        };

        let span = (self.rand_amount.clamp(0.0, 1.0) * 127.0).max(1.0);
        for &idx in indices {
            let base = current[idx] as f32;
            let delta = self.rng.unit_signed() * span;
            let next = (base + delta).round().clamp(0.0, 127.0) as i32;
            let p = self.params.cc_slot(idx);
            setter.begin_set_parameter(p);
            setter.set_parameter(p, next);
            setter.end_set_parameter(p);
            self.shared.send(Control::ControlChange {
                cc: PARAM_CC[idx],
                value: next as u8,
            });
        }

        if self.rand_scope == 0 || self.rand_scope == 5 {
            for (cc, p) in self.params.extra_cc_params() {
                let base = p.value() as f32;
                let next = (base + self.rng.unit_signed() * span)
                    .round()
                    .clamp(0.0, 127.0) as i32;
                setter.begin_set_parameter(p);
                setter.set_parameter(p, next);
                setter.end_set_parameter(p);
                self.shared.send(Control::ControlChange {
                    cc,
                    value: next as u8,
                });
            }
        }

        let mut patch = self
            .params
            .persisted_patch
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .clone();
        patch.deep.rco1_wave_full = self.params.rco1_wave.value().clamp(0, 127) as u8;
        patch.deep.rco2_wave_full = self.params.rco2_wave.value().clamp(0, 127) as u8;
        self.persist_patch_only(patch);
    }

    fn undo_randomize(&mut self, setter: &ParamSetter) {
        let Some(prev) = self.undo_stack.pop() else {
            return;
        };
        for (i, &val) in prev.iter().enumerate() {
            let p = self.params.cc_slot(i);
            setter.begin_set_parameter(p);
            setter.set_parameter(p, val);
            setter.end_set_parameter(p);
            self.shared.send(Control::ControlChange {
                cc: PARAM_CC[i],
                value: val.clamp(0, 127) as u8,
            });
        }
        let patch = self
            .params
            .persisted_patch
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .clone();
        self.persist_patch_only(patch);
    }

    fn step_program(&mut self, dir: Step) {
        let cur = self.shared.program_index.load(Ordering::Relaxed);
        let next = match dir {
            Step::Prev => cur.wrapping_sub(1),
            Step::Next => cur.wrapping_add(1),
        };
        self.shared.send(Control::SelectSinglePreset(next));
    }

    fn is_patch_modified(&self) -> bool {
        let stored = *self
            .shared
            .stored_cc
            .lock()
            .unwrap_or_else(PoisonError::into_inner);
        let cur = self.params.snapshot_cc_values();
        if cur != stored {
            return true;
        }
        let ref_w = *self
            .shared
            .reference_words
            .lock()
            .unwrap_or_else(PoisonError::into_inner);
        let patch = self
            .params
            .persisted_patch
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .clone();
        patch.words_array() != ref_w
    }

    fn draw(&mut self, ctx: &egui::Context, setter: &ParamSetter) {
        scale::apply_zoom(ctx, &self.params.editor_state);
        self.poll_dialogs(ctx, setter);
        self.sync_loaded_preset(setter);
        self.refresh_status_line();

        // Update 3D background camera & live sound-reactive telemetry.
        self.bg3d.set_enabled(self.settings.bg3d_enabled);
        self.bg3d.set_view(BgView::from_page(self.page));
        let voices = self.shared.active_voices.load(Ordering::Relaxed);
        self.bg3d.set_params(BgParams {
            cutoff: self.params.cutoff.value() as f32 / 127.0,
            resonance: self.params.resonance.value() as f32 / 127.0,
            morph: self.params.morph.value() as f32 / 127.0,
            energy: (0.25 + (voices as f32 / 8.0) * 0.75).clamp(0.0, 1.0),
            speed: 0.65,
            bpm: 120.0,
            pointer_parallax: true,
        });

        egui::CentralPanel::default()
            .frame(egui::Frame::NONE)
            .show(ctx, |ui| {
                // 1. Faceplate ground fill & 1 px architectural border
                let plate = faceplate(ui);

                // 2. Sculta 3D CAD OpenGL 3.2 Core architectural hidden-line background
                self.bg3d.paint_into_faceplate(ui, plate);

                // 3. Top Header bar (60 px)
                self.draw_header(ui, setter);

                // 4. Active page body (or BYO OS onboarding screen when OS is missing on synth tabs)
                let status = self.shared.status();
                let show_onboarding = status == EngineStatus::NoFirmware && self.page <= 6;

                if show_onboarding {
                    self.draw_onboarding(ui, plate);
                } else {
                    match self.page {
                        0 => self.draw_home(ui, plate, setter),
                        1 => self.draw_vco(ui, plate, setter),
                        2 => self.draw_rco(ui, plate, setter),
                        3 => self.draw_filter(ui, plate, setter),
                        4 => self.draw_env_lfo(ui, plate, setter),
                        5 => self.draw_routing(ui, plate, setter),
                        6 => self.draw_patches(ui, plate, setter),
                        7 => self.draw_rom(ui, plate, setter),
                        8 => {
                            self.analyzer.show(ui, plate, &self.shared.analyzer);
                            if !self.analyzer.frozen {
                                ctx.request_repaint_after(Duration::from_millis(16));
                            }
                        }
                        _ => self.draw_setup(ui, plate),
                    }
                }

                // 5. Bottom TabBar (80 px)
                at(
                    ui,
                    Rect::from_min_max(
                        Pos2::new(plate.left(), plate.bottom() - metrics::TABBAR_H),
                        plate.right_bottom(),
                    ),
                    |ui| {
                        ui.add(TabBar::new(&mut self.page, &TAB_NAMES));
                    },
                );

                // 6. Aspect-locked bottom-right resize grip
                scale::grip(ui, &self.params.editor_state);
            });

        if self.dialog_in_flight.load(Ordering::Acquire) {
            ctx.request_repaint_after(Duration::from_millis(100));
        }
    }

    fn draw_header(&mut self, ui: &mut Ui, setter: &ParamSetter) {
        let prog = self.shared.program_index.load(Ordering::Relaxed);
        let bank_ch = if prog >= 128 { 'B' } else { 'A' };
        let prog_str = format!("{bank_ch}·{:03}", (prog % 128) + 1);
        let voices = self.shared.active_voices.load(Ordering::Relaxed);
        let voices_str = format!("{voices}/8");
        let modified = self.is_patch_modified();
        let status_line = self.status_line.clone();

        let mut panic_clicked = false;
        let mut init_clicked = false;
        let mut audition_toggled = false;
        let mut audition_val = self.audition;

        at(
            ui,
            Rect::from_min_size(Pos2::ZERO, vec2(metrics::CANVAS_W, metrics::HEADER_H)),
            |ui| {
                Header::new("SUNBOX").status(&status_line).show(
                    ui,
                    |ui| {
                        ui.add(Readout::new("PROG", &prog_str).accent(modified));
                        ui.add(Readout::new("VOICES", &voices_str).accent(voices > 0));
                    },
                    |ui| {
                        if ui.add(Button::new("PANIC")).clicked() {
                            panic_clicked = true;
                        }
                        if ui
                            .add(Capsule::new(&mut audition_val, "AUDITION"))
                            .changed()
                        {
                            audition_toggled = true;
                        }
                        if ui.add(Button::new("INIT")).clicked() {
                            init_clicked = true;
                        }
                    },
                );
            },
        );

        if panic_clicked {
            self.audition = false;
            self.shared.send(Control::Panic);
        }
        if audition_toggled {
            self.audition = audition_val;
            self.shared.send(Control::Audition(self.audition));
        }
        if init_clicked {
            self.init_patch(setter);
        }
    }

    fn draw_onboarding(&mut self, ui: &mut Ui, plate: Rect) {
        let skin = Skin::current(ui.ctx());
        let card = Rect::from_center_size(
            pos2(plate.center().x, plate.center().y - 24.0),
            vec2(760.0, 440.0),
        );
        let p = ui.painter();
        p.rect_filled(card, CornerRadius::same(metrics::RADIUS_MD), skin.ground);
        p.rect_stroke(
            card,
            CornerRadius::same(metrics::RADIUS_MD),
            Stroke::new(1.0_f32, skin.line_hi()),
            StrokeKind::Inside,
        );

        let data_dir_str = settings::shown_path(&settings::data_dir());
        let mut choose_clicked = false;
        let mut setup_clicked = false;

        at(ui, card.shrink(40.0), |ui| {
            ui.spacing_mut().item_spacing.y = 16.0;
            ui.add(Label::caption("BRING-YOUR-OWN OS · PURE SILICON EMULATION"));
            ui.add(Label::title("Load the synth OS").style(Type::TITLE.sized(42.0)));
            body(
                ui,
                "Sunbox executes the synth's unmodified OS v2.02 firmware on cycle-accurate \
                 Microchip PIC17C44 and TI TMS320C25 silicon driving 8 discrete CB-SPMP \
                 voice cards. No copyrighted vendor OS or ROM files are bundled with this plugin.",
            );
            body(
                ui,
                "Choose your SUNOS_202.MID update file (or .syx / .bin / .zip archive). An open \
                 CC0 1.0 8-bank RCO Wave ROM is built in so the synthesizer plays immediately once \
                 your OS is loaded.",
            );
            ui.add(Label::caption("DATA FOLDER"));
            ui.add(Field::new(&data_dir_str).width(680.0));

            if let Some((msg, is_err)) = &self.notice {
                let mut lbl = Label::sub(msg);
                if *is_err {
                    lbl = lbl.color(skin.danger);
                }
                ui.add(lbl);
            }

            ui.add_space(6.0);
            ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = 16.0;
                if ui
                    .add(
                        Button::new("CHOOSE SUNOS_202.MID / .ZIP")
                            .strong(true)
                            .width(300.0),
                    )
                    .clicked()
                {
                    choose_clicked = true;
                }
                if ui.add(Button::new("OPEN SETUP").width(160.0)).clicked() {
                    setup_clicked = true;
                }
                if ui
                    .add(Button::new("OPEN DATA FOLDER").width(188.0))
                    .clicked()
                {
                    os_files::open_folder_in_os(&settings::data_dir());
                }
            });
        });

        if choose_clicked {
            self.open_file_dialog(DialogKind::PickOs);
        }
        if setup_clicked {
            self.page = 9; // SETUP tab
        }
    }

    fn draw_home(&mut self, ui: &mut Ui, plate: Rect, setter: &ParamSetter) {
        let x0 = plate.left() + metrics::SPACE_10;
        let prog = self.shared.program_index.load(Ordering::Relaxed);
        let bank_label = if prog >= 128 {
            "SINGLE MODE · BANK B"
        } else {
            "SINGLE MODE · BANK A"
        };
        let prog_num = format!("{:03}", (prog % 128) + 1);
        let patch_name = self
            .shared
            .patch_name
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .clone();
        let lcd = self
            .shared
            .lcd_lines
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .clone();
        let modified_tag = if self.is_patch_modified() {
            "MODIFIED"
        } else {
            "UNCHANGED"
        };
        let sub_line = format!("SINGLE · {modified_tag} · {}", lcd[1].trim());

        // Patch Bank Caption & Hero Patch Stepper (left)
        at(
            ui,
            Rect::from_min_size(Pos2::new(x0 + 140.0, 96.0), vec2(320.0, 20.0)),
            |ui| {
                ui.add(Label::caption(bank_label));
            },
        );
        let mut stepped = None;
        at(
            ui,
            Rect::from_min_size(Pos2::new(x0 - 20.0, 118.0), vec2(500.0, 118.0)),
            |ui| {
                stepped = patch_stepper(ui, &prog_num, 110.0);
            },
        );
        if let Some(dir) = stepped {
            self.step_program(dir);
        }

        // Patch Title + Scoped Randomizer (right)
        let mut do_random = false;
        let mut do_undo = false;
        let can_undo = !self.undo_stack.is_empty();

        at(
            ui,
            Rect::from_min_size(Pos2::new(600.0, 104.0), vec2(640.0, 236.0)),
            |ui| {
                ui.spacing_mut().item_spacing.y = 16.0;
                ui.add(Label::title(&patch_name));
                ui.add(Label::sub(&sub_line).style(Type::SUBLABEL));

                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 22.0;

                    let prev_pct = (self.rand_amount * 100.0).round() as i32;
                    let alt_held = ui.input(|i| i.modifiers.alt);
                    let resp = ui.add(AmountSlider::new(&mut self.rand_amount));
                    let pre = value_entry::before_press(ui, &resp, prev_pct);
                    if alt_held && resp.clicked() {
                        self.rand_amount = 0.25;
                    }
                    let key = resp.id.with("amount-typed");
                    if resp.double_clicked() && !alt_held {
                        let restored = pre.unwrap_or(prev_pct);
                        self.rand_amount = (restored as f32 / 100.0).clamp(0.0, 1.0);
                        entry::open(ui.ctx(), key, format!("{restored}%"));
                    }
                    let val_rect = Rect::from_min_size(
                        pos2(resp.rect.right() - 10.0, resp.rect.center().y - 14.0),
                        vec2(78.0, 28.0),
                    );
                    if let Some(pct) = entry::show(ui, key, val_rect, &|t| {
                        value_entry::read_with_units(t, 0, 100, &|v| format!("{v}%"))
                    }) {
                        self.rand_amount = (pct as f32 / 100.0).clamp(0.0, 1.0);
                    }

                    if ui
                        .add(
                            Button::new("RANDOM")
                                .strong(true)
                                .icon(Icon::Dice)
                                .width(146.0),
                        )
                        .clicked()
                    {
                        do_random = true;
                    }
                    if ui
                        .add_enabled(can_undo, Button::new("UNDO").width(96.0))
                        .clicked()
                    {
                        do_undo = true;
                    }
                });

                ui.add(Segment::new(&mut self.rand_scope, &RAND_SCOPES).caption("SCOPE"));
            },
        );

        if do_random {
            self.randomize(setter);
        }
        if do_undo {
            self.undo_randomize(setter);
        }

        // Interactive Signal Flow: VCO1/VCO2 + RCO1/RCO2 -> MIX -> 4-POLE MORPH -> VCA -> OUT
        let persisted = self
            .params
            .persisted_patch
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .clone();

        let vco1_lv = self.params.vco1_level.value();
        let vco2_lv = self.params.vco2_level.value();
        let rco1_lv = self.params.rco1_level.value();
        let rco2_lv = self.params.rco2_level.value();
        let vco1_det = format!(
            "{} · LV {}",
            OCTAVE_LABELS[usize::from(persisted.vco1_octave.min(4))],
            vco1_lv
        );
        let vco2_det = format!(
            "{} · LV {}",
            OCTAVE_LABELS[usize::from(persisted.vco2_octave.min(4))],
            vco2_lv
        );
        let rco1_det = format!(
            "B{} #{:03} · LV {}",
            persisted.rco_bank + 1,
            persisted.deep.rco1_wave_full + 1,
            rco1_lv
        );
        let rco2_det = format!(
            "B{} #{:03} · LV {}",
            persisted.rco_bank + 1,
            persisted.deep.rco2_wave_full + 1,
            rco2_lv
        );

        let sources = [
            (
                "VCO 1",
                vco1_det.as_str(),
                if vco1_lv > 0 {
                    NodeState::On
                } else {
                    NodeState::Off
                },
                1usize,
            ),
            (
                "VCO 2",
                vco2_det.as_str(),
                if vco2_lv > 0 {
                    NodeState::On
                } else {
                    NodeState::Off
                },
                1usize,
            ),
            (
                "RCO 1",
                rco1_det.as_str(),
                if rco1_lv > 0 {
                    NodeState::On
                } else {
                    NodeState::Off
                },
                2usize,
            ),
            (
                "RCO 2",
                rco2_det.as_str(),
                if rco2_lv > 0 {
                    NodeState::On
                } else {
                    NodeState::Off
                },
                2usize,
            ),
        ];

        for (i, (name, det, st, target_page)) in sources.into_iter().enumerate() {
            let p = Pos2::new(
                x0 + 16.0 + 266.0 * (i % 2) as f32,
                386.0 + 94.0 * (i / 2) as f32,
            );
            at(ui, Rect::from_min_size(p, vec2(250.0, 62.0)), |ui| {
                if ui.add(Node::new(name).detail(det).state(st)).clicked() {
                    self.page = target_page;
                }
            });
        }

        let mix_det = format!("NOISE {}", self.params.noise_level.value());
        let flt_det = format!(
            "CUT {} · M {}",
            self.params.cutoff.value(),
            self.params.morph.value()
        );
        let vca_det = format!("ENV {}", self.params.vca_env_amt.value());
        let out_det = format!("VOL {}", self.params.master_vol.value());

        let mut chain_clicked = None;
        at(
            ui,
            Rect::from_min_max(
                Pos2::new(610.0, 412.0),
                Pos2::new(plate.right() - 44.0, 540.0),
            ),
            |ui| {
                let chain = [
                    Node::new("MIX")
                        .detail(&mix_det)
                        .state(NodeState::On)
                        .layout(NodeLayout::Column),
                    Node::new("4-POLE MORPH")
                        .detail(&flt_det)
                        .state(NodeState::On)
                        .layout(NodeLayout::Column),
                    Node::new("VCA")
                        .detail(&vca_det)
                        .state(NodeState::On)
                        .layout(NodeLayout::Column),
                    Node::new("OUT")
                        .detail(&out_det)
                        .state(NodeState::On)
                        .layout(NodeLayout::Column),
                ];
                chain_clicked = signal_chain(ui, &chain);
            },
        );
        if let Some(idx) = chain_clicked {
            self.page = match idx {
                0 => 1, // MIX -> VCO
                1 => 3, // 4-POLE MORPH -> FILTER
                2 => 4, // VCA -> ENV/LFO
                _ => 8, // OUT -> ANALYZER
            };
        }

        // Divider rule above Master Encoders
        at(
            ui,
            Rect::from_min_max(
                Pos2::new(x0, 594.0),
                Pos2::new(plate.right() - metrics::SPACE_10, 596.0),
            ),
            rule,
        );

        // 8 Large Master Performance Encoders (E1..E8)
        let stored_cc = *self
            .shared
            .stored_cc
            .lock()
            .unwrap_or_else(PoisonError::into_inner);
        let span = plate.width() - 2.0 * metrics::SPACE_10;
        for (i, (slot_lbl, name, param_idx)) in HOME_ENCODERS.into_iter().enumerate() {
            let cx = x0 + span * (i as f32 + 0.5) / 8.0;
            at(
                ui,
                Rect::from_center_size(Pos2::new(cx, 728.0), vec2(150.0, 206.0)),
                |ui| {
                    ui.vertical_centered(|ui| {
                        let p = self.params.cc_slot(param_idx);
                        self.set_param_knob(
                            ui,
                            setter,
                            p,
                            PARAM_CC[param_idx],
                            name,
                            slot_lbl,
                            stored_cc[param_idx],
                            KnobSize::Large,
                        );
                    });
                },
            );
        }
    }

    fn draw_setup(&mut self, ui: &mut Ui, plate: Rect) {
        let skin = Skin::current(ui.ctx());
        let x0 = plate.left() + metrics::SPACE_10;
        let x1 = plate.right() - metrics::SPACE_10;
        let span = x1 - x0;
        let col_w = (span - 48.0) * 0.5;
        let right_x = x0 + col_w + 48.0;

        at(
            ui,
            Rect::from_min_size(pos2(x0, 88.0), vec2(600.0, 56.0)),
            |ui| {
                ui.add(Label::title("SETUP & SILICON").style(Type::TITLE.sized(36.0)));
            },
        );

        let os_desc = self
            .shared
            .os_description
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .clone();
        let os_path_str = self
            .shared
            .os_path
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .as_ref()
            .map_or_else(
                || "Not configured — select SUNOS_202.MID".to_owned(),
                |p| settings::shown_path(p),
            );
        let last_err = self
            .shared
            .last_error
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .clone();
        let rom_path_str = self.settings.wave_rom_path.as_ref().map_or_else(
            || "Built-in CC0 1.0 Public Domain 8-Bank Wave Flash".to_owned(),
            |p| settings::shown_path(p),
        );

        let mut pick_os = false;
        let mut reload_os = false;
        let mut pick_rom = false;
        let mut reset_cc0 = false;
        let mut import_syx = false;
        let mut export_syx = false;
        let mut open_folder = false;

        // Left Column: BYO OS, Wave ROM, Patch SysEx
        at(
            ui,
            Rect::from_min_size(pos2(x0, 158.0), vec2(col_w, 690.0)),
            |ui| {
                ui.spacing_mut().item_spacing.y = 12.0;

                ui.add(Label::section(
                    "OPERATING SYSTEM (BYO · PIC17C44 + TMS320C25)",
                ));
                ui.add(Label::sub(&format!(
                    "STATUS: {} · {}",
                    self.shared.status().label(),
                    os_desc.to_uppercase()
                )));
                ui.add(Field::new(&os_path_str).width(col_w));
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 12.0;
                    if ui
                        .add(Button::new("CHOOSE SUNOS_202.MID / .ZIP").strong(true))
                        .clicked()
                    {
                        pick_os = true;
                    }
                    if ui.add(Button::new("RELOAD")).clicked() {
                        reload_os = true;
                    }
                });
                if let Some(err) = &last_err {
                    ui.add(Label::sub(err).color(skin.danger));
                }
                if let Some((msg, is_err)) = &self.notice {
                    let mut l = Label::sub(msg);
                    if *is_err {
                        l = l.color(skin.danger);
                    }
                    ui.add(l);
                }

                ui.add_space(6.0);
                rule(ui);
                ui.add_space(6.0);

                ui.add(Label::section("RCO WAVE ROM (CC0 1.0 DEFAULT)"));
                ui.add(Field::new(&rom_path_str).width(col_w));
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 12.0;
                    if ui.add(Button::new("LOAD WAVESET (.MID / .BIN)")).clicked() {
                        pick_rom = true;
                    }
                    if ui.add(Button::new("USE CC0 DEFAULT")).clicked() {
                        reset_cc0 = true;
                    }
                });

                ui.add_space(6.0);
                rule(ui);
                ui.add_space(6.0);

                ui.add(Label::section("PRESETS & DATA FOLDER"));
                let data_shown = settings::shown_path(&settings::data_dir());
                ui.add(Field::new(&data_shown).width(col_w));
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 12.0;
                    if ui.add(Button::new("IMPORT")).clicked() {
                        import_syx = true;
                    }
                    if ui.add(Button::new("EXPORT .SYX")).clicked() {
                        export_syx = true;
                    }
                    if ui.add(Button::new("OPEN DATA FOLDER")).clicked() {
                        open_folder = true;
                    }
                });
            },
        );

        // Right Column: Telemetry, MIDI Channel, Tuning, Display
        let lcd = self
            .shared
            .lcd_lines
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .clone();
        let active_v = self.shared.active_voices.load(Ordering::Relaxed);
        let x_rt = self.shared.realtime_x();
        let underruns = self.shared.underruns.load(Ordering::Relaxed);
        let midi_rx = self.shared.midi_rx_count.load(Ordering::Relaxed);
        let sysex_tx = self.shared.sysex_tx_count.load(Ordering::Relaxed);

        let mut settings_dirty = false;
        let mut requested_scale: Option<f32> = None;

        at(
            ui,
            Rect::from_min_size(pos2(right_x, 158.0), vec2(col_w, 690.0)),
            |ui| {
                ui.spacing_mut().item_spacing.y = 12.0;

                ui.add(Label::section("SILICON TELEMETRY"));
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 28.0;
                    ui.add(Readout::new("STATE", self.shared.status().label()));
                    ui.add(Readout::new("VOICES", &format!("{active_v}/8")));
                    ui.add(Readout::new("SPEED", &format!("{x_rt:.1}× RT")));
                });
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 28.0;
                    ui.add(Readout::new("UNDERRUNS", &underruns.to_string()).accent(underruns > 0));
                    ui.add(Readout::new("MIDI RX", &midi_rx.to_string()));
                    ui.add(Readout::new("SYSEX TX", &sysex_tx.to_string()));
                });
                ui.add(Label::caption("HD44780 2×24 LIVE LCD"));
                ui.add(
                    Field::new(&format!("{}  |  {}", lcd[0].trim(), lcd[1].trim())).width(col_w),
                );

                ui.add_space(6.0);
                rule(ui);
                ui.add_space(6.0);

                ui.add(Label::section("AUDIO & MIDI"));
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 28.0;
                    let mut ch = i32::from(self.settings.midi_channel);
                    if draw_typed_pill(
                        ui,
                        "MIDI CH",
                        &mut ch,
                        0,
                        16,
                        0,
                        104.0,
                        &|v| {
                            if v == 0 {
                                "OMNI".to_owned()
                            } else {
                                format!("CH {v}")
                            }
                        },
                        "setup-midi-ch",
                    ) {
                        self.settings.midi_channel = ch.clamp(0, 16) as u8;
                        settings_dirty = true;
                    }

                    let mut tune = self.settings.tuning_hz.round() as i32;
                    if draw_typed_pill(
                        ui,
                        "A4 TUNING",
                        &mut tune,
                        415,
                        466,
                        440,
                        104.0,
                        &|v| format!("{v} HZ"),
                        "setup-a4-tune",
                    ) {
                        self.settings.tuning_hz = tune.clamp(415, 466) as f32;
                        settings_dirty = true;
                    }
                });

                ui.add_space(6.0);
                rule(ui);
                ui.add_space(6.0);

                ui.add(Label::section("DISPLAY & SCALING"));
                if ui
                    .add(Capsule::new(
                        &mut self.settings.bg3d_enabled,
                        "3D CAD BACKGROUND",
                    ))
                    .changed()
                {
                    settings_dirty = true;
                }
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 12.0;
                    ui.add(Label::caption("UI SCALE"));
                    let cur_zoom = scale::fit(self.params.editor_state.size());
                    let mut scale_idx = SCALE_PRESETS
                        .iter()
                        .enumerate()
                        .min_by(|a, b| {
                            (a.1.1 - cur_zoom)
                                .abs()
                                .total_cmp(&(b.1.1 - cur_zoom).abs())
                        })
                        .map_or(1, |(i, _)| i);
                    if ui
                        .add(Switch::new(&mut scale_idx, &SCALE_LABELS).size(340.0, 30.0))
                        .changed()
                    {
                        let next = SCALE_PRESETS[scale_idx].1;
                        self.settings.ui_scale = next;
                        requested_scale = Some(next);
                        settings_dirty = true;
                    }
                });
            },
        );

        if let Some(s) = requested_scale {
            self.params
                .editor_state
                .set_requested_size(scale::size_for(s));
        }
        if settings_dirty {
            self.persist_settings();
        }
        if pick_os {
            self.open_file_dialog(DialogKind::PickOs);
        }
        if reload_os {
            self.shared
                .send(Control::ReloadFirmware(self.settings.firmware_path.clone()));
            self.notice = Some(("RELOADING OS FIRMWARE...".to_owned(), false));
        }
        if pick_rom {
            self.open_file_dialog(DialogKind::PickWaveRom);
        }
        if reset_cc0 {
            self.settings.wave_rom_path = None;
            self.persist_settings();
            self.shared.send(Control::ReloadWaveRom(None));
            self.notice = Some(("RESTORED CC0 1.0 DEFAULT WAVE ROM".to_owned(), false));
        }
        if import_syx {
            self.open_file_dialog(DialogKind::ImportPatch);
        }
        if export_syx {
            self.open_file_dialog(DialogKind::ExportPatch);
        }
        if open_folder {
            os_files::open_folder_in_os(&settings::data_dir());
        }
    }
}

/// Builds the `nih_plug_egui` editor wired directly to `zerosize-ui` and `SUNBOX_SKIN`.
pub fn create(params: Arc<SunboxParams>, shared: Arc<Shared>) -> Option<Box<dyn Editor>> {
    let editor_state = params.editor_state.clone();
    let ui_state = EditorUi::new(params, shared);

    create_egui_editor(
        editor_state,
        ui_state,
        |ctx, state| {
            zerosize_ui::install(ctx, crate::SUNBOX_SKIN);
            scale::configure(ctx);
            state.bg3d.reset_gl_context();
        },
        |ctx, setter, state| {
            state.draw(ctx, setter);
        },
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use nih_plug::prelude::GuiContext;
    use nih_plug_egui::next_repaint;

    struct DummyGuiContext;
    impl GuiContext for DummyGuiContext {
        fn plugin_api(&self) -> nih_plug::prelude::PluginApi {
            nih_plug::prelude::PluginApi::Clap
        }
        fn request_resize(&self) -> bool {
            false
        }
        unsafe fn raw_begin_set_parameter(&self, _param: nih_plug::prelude::ParamPtr) {}
        unsafe fn raw_set_parameter_normalized(
            &self,
            _param: nih_plug::prelude::ParamPtr,
            _normalized: f32,
        ) {
        }
        unsafe fn raw_end_set_parameter(&self, _param: nih_plug::prelude::ParamPtr) {}
        fn get_state(&self) -> nih_plug::prelude::PluginState {
            nih_plug::prelude::PluginState {
                version: "1".to_owned(),
                params: std::collections::BTreeMap::new(),
                fields: std::collections::BTreeMap::new(),
            }
        }
        fn set_state(&self, _state: nih_plug::prelude::PluginState) {}
    }

    #[test]
    fn idle_background_keeps_painting_on_fast_displays() {
        // Each frame runs a pass that asks for a repaint in 33 ms, however short the frame is.
        for frame_ms in [4, 7, 15, 16] {
            let start = Instant::now();
            let (mut due, mut painted) = (Some(start), 0);
            for ms in (0..2000).step_by(frame_ms) {
                let now = start + Duration::from_millis(ms);
                let paint = due.is_some_and(|t| now >= t);
                painted += i32::from(paint);
                due = next_repaint(due, paint, now, Duration::from_millis(33));
            }
            assert!(
                (40..=61).contains(&painted),
                "{painted} in 2 s at {frame_ms} ms"
            );
        }
    }

    #[test]
    fn headless_all_10_pages_and_submodes_render_cleanly_with_sunbox_skin() {
        let ctx = egui::Context::default();
        zerosize_ui::install(&ctx, crate::SUNBOX_SKIN);
        scale::configure(&ctx);
        assert_eq!(Skin::current(&ctx), crate::SUNBOX_SKIN);

        let params = Arc::new(SunboxParams::default());
        let shared = Arc::new(Shared::new(Settings {
            bg3d_enabled: false,
            ..Settings::default()
        }));
        shared
            .status
            .store(EngineStatus::Running as u8, Ordering::Release);
        let mut ui_state = EditorUi::new(params, shared);
        let dummy = DummyGuiContext;
        let setter = ParamSetter::new(&dummy);

        // Render all 10 tabs + Routing sub-views (1, 2) + Patches Multi mode + Onboarding
        for (page, &tab_name) in TAB_NAMES.iter().enumerate() {
            ui_state.page = page;
            let raw = egui::RawInput {
                screen_rect: Some(Rect::from_min_size(
                    Pos2::ZERO,
                    vec2(metrics::CANVAS_W, metrics::CANVAS_H),
                )),
                time: Some(page as f64 * 0.1),
                ..egui::RawInput::default()
            };
            let out = ctx.run(raw, |c| ui_state.draw(c, &setter));
            assert!(
                !out.shapes.is_empty(),
                "page {page} ({tab_name}) emitted no shapes",
            );
        }

        // Routing sub-views 1 (Controllers) and 2 (Velocity Matrix)
        ui_state.page = 5;
        for sub in [1usize, 2] {
            ui_state.routing_subview = sub;
            let raw = egui::RawInput {
                screen_rect: Some(Rect::from_min_size(
                    Pos2::ZERO,
                    vec2(metrics::CANVAS_W, metrics::CANVAS_H),
                )),
                time: Some(2.0 + sub as f64 * 0.1),
                ..egui::RawInput::default()
            };
            let out = ctx.run(raw, |c| ui_state.draw(c, &setter));
            assert!(
                !out.shapes.is_empty(),
                "routing subview {sub} emitted no shapes"
            );
        }

        // Patches Multi mode
        ui_state.page = 6;
        ui_state.params.persisted_patch.lock().unwrap().multi_mode = true;
        let raw = egui::RawInput {
            screen_rect: Some(Rect::from_min_size(
                Pos2::ZERO,
                vec2(metrics::CANVAS_W, metrics::CANVAS_H),
            )),
            time: Some(3.0),
            ..egui::RawInput::default()
        };
        let out = ctx.run(raw, |c| ui_state.draw(c, &setter));
        assert!(
            !out.shapes.is_empty(),
            "patches multi mode emitted no shapes"
        );
    }
}

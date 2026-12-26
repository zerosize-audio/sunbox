//! Global machine-level plugin settings persisted in the OS application-support folder
//! (`~/Library/Application Support/Zerosize Audio/Sunbox/settings.json` on macOS).

use std::fs;
use std::path::{Path, PathBuf};

use serde::{Deserialize, Serialize};

/// Persistent machine-wide settings shared across all Sunbox plugin instances.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Settings {
    /// Path to user-supplied synth OS file (`SUNOS_202.MID`, `.syx`, `.bin`, or `.zip`).
    pub firmware_path: Option<PathBuf>,
    /// Optional path to user-supplied external RCO Wave ROM (when `None`, uses built-in CC0 1.0 ROM).
    pub wave_rom_path: Option<PathBuf>,
    /// The one preset bank that versions up to 0.1.3 kept; see [`crate::banks`].
    pub preset_bank_path: Option<PathBuf>,
    /// Incoming DAW MIDI channel filter (`0` = Omni, `1..=16` = Ch 1..16).
    pub midi_channel: u8,
    /// Master A4 reference tuning in Hz (`415.0..=466.0`, default `440.0`).
    pub tuning_hz: f32,
    /// Compute oscillator and noise modulation four times per sample, for up to twice the CPU time.
    pub fast_modulation: bool,
    /// Render the Sculta 3D architectural CAD background behind the faceplate.
    pub bg3d_enabled: bool,
    /// Preferred UI zoom scale factor (`0.5..=1.6`, default `0.625` = `800 x 600`).
    pub ui_scale: f32,
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            firmware_path: None,
            wave_rom_path: None,
            preset_bank_path: None,
            midi_channel: 0,
            tuning_hz: 440.0,
            fast_modulation: false,
            bg3d_enabled: true,
            ui_scale: crate::scale::DEFAULT_SCALE,
        }
    }
}

/// Returns the platform-specific persistent data folder for Sunbox:
/// - macOS: `~/Library/Application Support/Zerosize Audio/Sunbox`
/// - Linux: `$XDG_DATA_HOME/Zerosize Audio/Sunbox` or `~/.local/share/Zerosize Audio/Sunbox`
/// - Windows: `%APPDATA%\Zerosize Audio\Sunbox`
#[must_use]
pub fn data_dir() -> PathBuf {
    data_dir_named("Sunbox")
}

fn data_dir_named(app_name: &str) -> PathBuf {
    #[cfg(target_os = "macos")]
    {
        let home = std::env::var_os("HOME").map_or_else(std::env::temp_dir, PathBuf::from);
        home.join("Library")
            .join("Application Support")
            .join("Zerosize Audio")
            .join(app_name)
    }
    #[cfg(target_os = "windows")]
    {
        let base = std::env::var_os("APPDATA")
            .or_else(|| std::env::var_os("USERPROFILE"))
            .map(PathBuf::from)
            .unwrap_or_else(std::env::temp_dir);
        base.join("Zerosize Audio").join(app_name)
    }
    #[cfg(all(not(target_os = "macos"), not(target_os = "windows")))]
    {
        if let Some(xdg) = std::env::var_os("XDG_DATA_HOME") {
            return PathBuf::from(xdg).join("Zerosize Audio").join(app_name);
        }
        let home = std::env::var_os("HOME").map_or_else(std::env::temp_dir, PathBuf::from);
        home.join(".local")
            .join("share")
            .join("Zerosize Audio")
            .join(app_name)
    }
}

/// Returns the canonical `settings.json` path inside [`data_dir`].
#[must_use]
pub fn settings_path() -> PathBuf {
    data_dir().join("settings.json")
}

/// Loads `settings.json` from `dir`, falling back cleanly to [`Settings::default`] if absent.
#[must_use]
pub fn load_from(dir: &Path) -> Settings {
    let path = dir.join("settings.json");
    let Ok(text) = fs::read_to_string(path) else {
        return Settings::default();
    };
    serde_json::from_str(&text).unwrap_or_default()
}

/// Loads `settings.json` from [`data_dir`].
#[must_use]
pub fn load() -> Settings {
    load_from(&data_dir())
}

/// Saves `settings` atomically into `dir/settings.json`.
///
/// # Errors
/// Returns an I/O or serialization error string if writing fails.
pub fn save_to(dir: &Path, settings: &Settings) -> Result<(), String> {
    fs::create_dir_all(dir).map_err(|e| format!("cannot create {}: {e}", dir.display()))?;
    let json = serde_json::to_string_pretty(settings)
        .map_err(|e| format!("cannot serialize settings: {e}"))?;
    let path = dir.join("settings.json");
    let tmp = dir.join("settings.json.tmp");
    fs::write(&tmp, json).map_err(|e| format!("cannot write {}: {e}", tmp.display()))?;
    fs::rename(&tmp, &path).map_err(|e| format!("cannot commit {}: {e}", path.display()))
}

/// Saves what differs between `old` and `new` into `dir/settings.json`, and leaves the rest as
/// another plugin instance may have saved it since.
///
/// # Errors
/// Returns an I/O or serialization error string if writing fails.
pub fn save_changes_to(dir: &Path, old: &Settings, new: &Settings) -> Result<(), String> {
    let json = |s: &Settings| {
        serde_json::to_value(s).map_err(|e| format!("cannot serialize settings: {e}"))
    };
    let (old, new, mut saved) = (json(old)?, json(new)?, json(&load_from(dir))?);
    for (key, value) in new.as_object().into_iter().flatten() {
        if old[key] != *value {
            saved[key] = value.clone();
        }
    }
    let saved = serde_json::from_value(saved).map_err(|e| format!("cannot merge settings: {e}"))?;
    save_to(dir, &saved)
}

/// Saves what differs between `old` and `new` to [`data_dir`], see [`save_changes_to`].
///
/// # Errors
/// Returns an error string if writing fails.
pub fn save_changes(old: &Settings, new: &Settings) -> Result<(), String> {
    save_changes_to(&data_dir(), old, new)
}

/// Formats a filesystem path with the user's home directory shortened to `~`.
#[must_use]
pub fn shown_path(path: &Path) -> String {
    std::env::var_os("HOME")
        .or_else(|| std::env::var_os("USERPROFILE"))
        .map(PathBuf::from)
        .and_then(|home| {
            path.strip_prefix(&home)
                .ok()
                .map(|rel| format!("~/{}", rel.display()))
        })
        .unwrap_or_else(|| path.display().to_string())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn settings_roundtrip_and_defaults() {
        let dir = std::env::temp_dir().join(format!("sunbox-settings-test-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);

        let def = load_from(&dir);
        assert_eq!(def.midi_channel, 0);
        assert!((def.tuning_hz - 440.0).abs() < 1e-4);
        assert!(def.bg3d_enabled);
        assert!(!def.fast_modulation);

        let custom = Settings {
            firmware_path: Some(PathBuf::from("/tmp/SUNOS_202.MID")),
            wave_rom_path: None,
            preset_bank_path: Some(PathBuf::from("/tmp/presets.syx")),
            midi_channel: 3,
            tuning_hz: 442.0,
            fast_modulation: true,
            bg3d_enabled: false,
            ui_scale: 0.75,
        };
        save_to(&dir, &custom).expect("save settings");
        let loaded = load_from(&dir);
        assert_eq!(loaded, custom);

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn an_instance_keeps_what_another_one_saved() {
        let dir = std::env::temp_dir().join(format!("sunbox-two-instances-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        let opened = Settings::default();
        let fast = Settings {
            fast_modulation: true,
            ..opened.clone()
        };
        save_changes_to(&dir, &opened, &fast).unwrap();
        let tuned = Settings {
            tuning_hz: 442.0,
            ..opened.clone()
        };
        save_changes_to(&dir, &opened, &tuned).unwrap();
        let expected = Settings {
            tuning_hz: 442.0,
            ..fast
        };
        assert_eq!(load_from(&dir), expected);
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn settings_saved_with_the_removed_emp_quality_keys_still_load() {
        let old = r#"{"midi_channel":3,"emp_quality":"Reference","offline_emp_reference":true}"#;
        let loaded: Settings = serde_json::from_str(old).expect("old settings.json");
        assert_eq!(loaded.midi_channel, 3);
    }
}
